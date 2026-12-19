"""
The acceleration command and stop-and-go bits openpilot puts in CRZ_INFO, shaped like the stock radar's.

Stopping: the stop bits (STOPPING, STOPPING_2) hold the car until the body takes over the hold a few seconds in
(EPB.HOLD_STATE or GEAR.BRAKE_HOLD). Stock then drops the stop bits and relaxes ACCEL_CMD to raw -1, and the only
thing that releases a body-held stop is a short RESUME_UNLATCHING pulse. Stock never sets the stop bits and the
pulse together, and pulses once per release.

Runs every control frame (100 Hz); CRZ_INFO carries the latest output at 50 Hz.
"""
from dataclasses import dataclass

import numpy as np

from opendbc.car import DT_CTRL

ACCEL_RAW = 1 / 1024  # m/s^2 per ACCEL_CMD bit
ACCEL_MIN = -3.5
ACCEL_MAX = 2.0

BODY_HOLD_ACCEL = -1 * ACCEL_RAW         # stock's relaxed command while the body holds
NEVER_HELD_RELEASE_ACCEL = -260 * ACCEL_RAW  # a release ramp after a stop the body never held starts here
PULSE_ACCEL_MAX = 250 * ACCEL_RAW        # the command's ceiling while RESUME_UNLATCHING plays

PULSE_FRAMES = 18             # 0.18 s, 9 CRZ_INFO msgs
REPULSE_FRAMES = 100          # the body still holds 1 s after a pulse: one more pulse, never a third
# keep_stop_bits: the body still holds 0.3 s after the stop bits were dropped at it: the pulse after all. HEURISTIC:
# twice the 0.14 s a hold the body hadn't latched took to go once the bits dropped (route 5f), and the body answers a
# pulse in 0.02 to 0.03 s. One event, nothing says how long a latched body would take, if it lets go at all
BITS_ONLY_FRAMES = 30
LAUNCH_INTENT_COUNT = 20     # the plan must ask to go for 0.2 s
RELEASE_FAST_ACCEL = 0.3     # a plan over this counts RELEASE_FAST_WEIGHT per frame toward LAUNCH_INTENT_COUNT,
RELEASE_FAST_WEIGHT = 4      # though only 1 while a RESUME_UNLATCHING pulse is playing
# for the first 1 s at a stop that was held, the plan must exceed this to release: as the car settles the plan
# creeps positive, as far as about +0.11
RELEASE_EARLY_ACCEL = 0.25
RELEASE_EARLY_FRAMES = 100

RAMP_RATE = 25 * ACCEL_RAW / 2 / DT_CTRL  # +25 raw per CRZ_INFO msg, 1.22 m/s^3
BREAKAWAY_RATE = 2.5                      # m/s^3, past the plan while still stopped, after the first 0.2 s
BREAKAWAY_SLOW_FRAMES = 20
MAX_STILL_CLIMB_FRAMES = 300              # climb past the plan for at most 3 s while still stopped
BREAKAWAY_MAX = 1.45
BREAKAWAY_MARGIN = 0.75                   # over the plan, so a gentle plan doesn't become a hard launch

# plan following, from stock's command statistics
JERK_UP = 4.0
JERK_DOWN = 10.0
LIFT_JERK = 2.0  # backing off a positive command while the plan isn't braking
POSITIVE_CEILING_BP = [11., 14., 18., 25.]  # vEgo, m/s
POSITIVE_CEILING_V = [2.0, 0.95, 0.85, 0.65]
POSITIVE_RATE_BP = [12., 16., 20.]
POSITIVE_RATE_V = [3.0, 0.8, 0.6]


@dataclass
class LongCommand:
  accel: float = 0.
  stopping: bool = False           # STOPPING and STOPPING_2
  resume_unlatching: bool = False  # RESUME_UNLATCHING
  body_holding: bool = False       # the body has taken over the standstill hold


class LongControl:
  def __init__(self):
    # frames the plan must ask to go before a stop is let go. Developer only (radar_race.py): 1 there, as upstream's
    # long control leaves its stopping state on the planner's first frame without shouldStop
    self.launch_intent_count = LAUNCH_INTENT_COUNT
    # developer only (radar_race.py, STOP_BITS_KEPT): the stop bits and the stopping command stay on a stop the body
    # has latched, until the release. Dropping them is then tried as the release, with the ramp of a stop the body
    # never held. Only if the body still holds BITS_ONLY_FRAMES later it is the body-held release after all: the
    # pulse, the command back at raw -1 until the body lets go. Stock never held them past the latch: untested on
    # the car
    self.keep_stop_bits = False
    self.reset()

  def reset(self):
    self.last_accel = 0.
    self.holding = False
    self.released = False
    self.release_debounce = 0
    self.stopped_frames = 0
    self.held_at_stop = False
    self.stopping_prev = False
    self.standstill_prev = False
    self.body_hold_prev = False

    self.pulse_frames = 0  # left to play
    self.pulses = 0        # sent for this release
    self.repulse_frames = 0
    self.bits_only = False  # keep_stop_bits: this release dropped the stop bits at a latched body, no pulse yet

    self.ramp: float | None = None
    self.ramp_frames = 0
    self.ramp_body_held = False

  def _follow_plan(self, plan: float, v_ego: float) -> float:
    target = float(np.clip(plan, ACCEL_MIN, ACCEL_MAX))
    up = self.last_accel + JERK_UP * DT_CTRL
    if target > 0:
      target = min(target, float(np.interp(v_ego, POSITIVE_CEILING_BP, POSITIVE_CEILING_V)))
      up = min(up, max(self.last_accel, 0.) + float(np.interp(v_ego, POSITIVE_RATE_BP, POSITIVE_RATE_V)) * DT_CTRL)
    down = self.last_accel - JERK_DOWN * DT_CTRL
    if self.last_accel > 0 and plan >= 0:
      down = max(down, self.last_accel - LIFT_JERK * DT_CTRL)
    return float(np.clip(target, down, up))

  def _update_ramp(self, plan: float, standstill: bool, body_hold: bool) -> None:
    self.ramp_frames += 1
    if self.ramp_body_held and body_hold:
      return  # pinned until the body lets go

    still = standstill and self.ramp_frames <= MAX_STILL_CLIMB_FRAMES
    # up to the plan at the stock rate, past it faster once the stock release pulses are over
    past_plan = self.ramp >= plan
    rate = BREAKAWAY_RATE if (still and past_plan and self.ramp_frames > BREAKAWAY_SLOW_FRAMES) else RAMP_RATE
    self.ramp += rate * DT_CTRL

    if still and plan > 0:
      # nothing on the Mazda side builds the command up over time, so getting a stopped car rolling can take more than
      # the plan asks for
      self.ramp = min(self.ramp, max(plan, min(BREAKAWAY_MAX, plan + BREAKAWAY_MARGIN)))
    elif self.ramp >= plan:
      self.ramp = None  # the plan takes over

  def update(self, engaged: bool, long_active: bool, plan: float, stopping: bool, standstill: bool,
             gas_pressed: bool, body_hold: bool, v_ego: float) -> LongCommand:
    """plan: the requested accel. stopping: the planner is in its stopping state. body_hold: EPB or Auto Hold
    holds the car"""
    if not engaged:
      self.reset()
      return LongCommand()

    # judged from the previous frame, like stock reacts to the body's hold
    body_has_hold = self.holding and self.standstill_prev and self.body_hold_prev

    if not (stopping or standstill) or (stopping and not self.stopping_prev):
      # moving again, or a new stop requested
      self.released = False
      self.release_debounce = 0
    if not standstill:
      self.stopped_frames = 0
      self.bits_only = False
    else:
      if not self.stopped_frames:
        self.held_at_stop = self.holding  # whether this stop was being held as the car came to rest
      self.stopped_frames += 1

    # release triggers
    release_by_gas = False
    if (stopping or standstill) and not self.released:
      if gas_pressed:
        self.released = True
        release_by_gas = True
      else:
        early = self.held_at_stop and self.stopped_frames <= RELEASE_EARLY_FRAMES
        threshold = RELEASE_EARLY_ACCEL if early else 0.
        if plan > threshold:
          fast = plan > RELEASE_FAST_ACCEL and self.pulse_frames == 0
          self.release_debounce += RELEASE_FAST_WEIGHT if fast else 1
        else:
          self.release_debounce = 0
        self.released = self.release_debounce >= self.launch_intent_count

    holding = (stopping or standstill) and not self.released
    if holding and not self.holding:
      self.pulses = 0
      self.ramp = None
      self.bits_only = False

    if self.holding and not holding and standstill and not release_by_gas:
      # release from a standstill: a body-held stop is let go only by a pulse
      if body_has_hold and self.pulse_frames == 0 and self.pulses == 0:
        self.repulse_frames = 0
        if self.keep_stop_bits:
          self.bits_only = True
        else:
          self.pulse_frames = PULSE_FRAMES
          self.pulses = 1
      self.ramp_body_held = body_has_hold and not self.bits_only
      self.ramp = BODY_HOLD_ACCEL if self.ramp_body_held else NEVER_HELD_RELEASE_ACCEL
      self.ramp_frames = 0
    elif self.ramp is not None:
      self._update_ramp(plan, standstill, body_hold)

    # the body still holds a second after the pulse: once more. keep_stop_bits: or BITS_ONLY_FRAMES after the stop
    # bits were dropped at it: the first pulse
    if (self.pulses == 1 or self.bits_only) and standstill and not holding and not gas_pressed and body_hold:
      self.repulse_frames += 1
      if self.repulse_frames >= (BITS_ONLY_FRAMES if self.bits_only else REPULSE_FRAMES) and self.pulse_frames == 0:
        self.pulse_frames = PULSE_FRAMES
        self.pulses += 1
        self.repulse_frames = 0
        if self.bits_only:
          self.bits_only = False
          self.ramp, self.ramp_frames, self.ramp_body_held = BODY_HOLD_ACCEL, 0, True
    else:
      self.repulse_frames = 0

    latched = body_has_hold and not self.keep_stop_bits  # the stop is the body's: stock's relaxed frame
    stop_bits = holding and not latched and self.pulse_frames == 0

    shaped = self._follow_plan(plan, v_ego)
    if not long_active:
      accel = 0.  # driver override: stay engaged on the wire with a neutral command
      self.ramp = None
    elif latched:
      accel = BODY_HOLD_ACCEL
    elif stop_bits:
      # never rise while stopping
      accel = min(shaped, 0.) if plan <= 0 else min(self.last_accel, 0.)
    elif self.ramp is not None:
      accel = self.ramp
    else:
      accel = shaped

    unlatch = self.pulse_frames > 0
    if unlatch:
      accel = float(np.clip(accel, BODY_HOLD_ACCEL, PULSE_ACCEL_MAX))
      self.pulse_frames -= 1
    accel = float(np.clip(accel, ACCEL_MIN, ACCEL_MAX))

    self.last_accel = accel
    self.holding = holding
    self.stopping_prev = stopping
    self.standstill_prev = standstill
    self.body_hold_prev = body_hold
    return LongCommand(accel=accel, stopping=stop_bits, resume_unlatching=unlatch, body_holding=body_has_hold)

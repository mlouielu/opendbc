"""Developer only (MazdaRaceTest): openpilot's own cruise frame behind each of the live radar's, engaged or not.

stock+OP (radar_shadow.py) copies the radar's engaged frame and changes its command. That needs the radar's own MRCC
engaged, and at a stop the radar didn't plan its frames keep the body from taking the hold (route 8f: a CRZ_INFO
without STOPPING between openpilot's own, same counter, and HOLD_STATE flickers 2 and 5: what decides the hold reads
every frame, the PCM only those whose counter differs from the last it took). Tests of a way round that:

RACE (1)  Behind each radar frame goes openpilot's own frame, as it sends with the radar silenced (longcontrol.py:
  ACC_ACTIVE, its command, stop bits and unlatch pulse), with the counter one further. The radar's frame is then a
  repeat to the PCM whether its MRCC is engaged or in standby. Its standby frames carry no command to copy: ACCEL_CMD
  is raw 8190 in 360,498 of 360,498 cruise-off frames (routes 32 to 95).
  The driver's SET and RES reach the radar on bus 0 as they do the PCM, openpilot can't keep a press from it, so the
  radar's MRCC engages too. Whether the PCM stays with openpilot's frames over a radar in standby shows after
  HOLD_SILENCE's return, or when the radar ends its cruise on its own.
HOLD_SILENCE (2)  RACE, and at a stop openpilot holds that the radar didn't make, the radar is silenced with cruise
  left engaged (radar_takeover.py, allow_engaged), so the body takes the hold as in openpilot-only mode (3.3 to
  4.2 s, routes 32 to 62). When the plan asks to go the radar is released first, cruise still engaged, and the launch
  follows once openpilot's frames run behind the restarted radar's. Moving, once the radar's standby frame says
  ACC_SET_ALLOWED, RES is pressed for the driver so the radar's MRCC joins (AutoResume). Not at a standstill: RES
  lets go of a stop hold itself (workshop manual, stop hold control).
RADAR_FIRST (3)  HOLD_SILENCE with upstream's launch decision and less waiting. The stop is let go on the plan's
  first frame asking to go, not after LAUNCH_INTENT_COUNT of them: upstream's long control leaves its stopping state
  on the planner's first frame without shouldStop (long_control_state_trans, no count), and the chatter that count
  was for is kept out at its source, the planner's flag (StopFlagHysteresis). The release's first session request
  goes out 50 ms after the last tester present, not up to 0.5 s after (radar_takeover.py, fast_release). The order
  stays: the radar back, then the launch.
LAUNCH_FIRST (4)  RADAR_FIRST, but the launch doesn't wait for the radar. Still silent, openpilot lets the stop go as
  openpilot-only mode does (the unlatch pulse, then its command), and the radar is released once the car rolls. A
  launch called off before that is a hold again with the radar still silent.
STOP_BITS_KEPT (5)  LAUNCH_FIRST, and openpilot's frames don't change when the body latches the hold: the stop bits
  and the stopping command stay until the release (longcontrol.py, keep_stop_bits), where stock drops them and
  relaxes its command within a frame or two of the latch. No route has more than 2 frames of both, so what the body
  does under them isn't known: whether it keeps the hold, whether the bits dropped let it go as they do a hold it
  hasn't latched (0.14 s, route 5f), and whether it still takes the pulse after. The release tries them in that
  order: the bits dropped with the ramp of a never-held stop, and the pulse 0.3 s later if the body still holds.
  The launch is first, as LAUNCH_FIRST, so that openpilot's are the only frames on the bus while this is tried: a
  returning radar's have no stop bits. For the same reason only at the stop the radar is silenced for.
STOP_BITS_RADAR_ON (6)  RACE with the stop bits kept and upstream's launch decision, the radar never silenced. RACE
  already holds its stops on the stop bits: the radar's frames, without them, keep the body from latching (22 s of
  stop bits on route 9a, the hold that clicked, and one that slid). This adds that the bits and the stopping command
  stay if the body latches all the same, at any stop openpilot holds, with STOP_BITS_KEPT's release, and that the
  stop is let go on the plan's first frame asking to go.
OWN_CRUISE (7)  LAUNCH_FIRST, and the cruise over a radar in standby is openpilot's on the cluster and at the next
  SET as well. The restarted radar stays in standby while the PCM's cruise goes on under openpilot's frames, and
  says so: its CRZ_CTRL has CRZ_ACTIVE clear from its return until that cruise ends (route a2: the cluster's
  indicator white, 4.07 s). And for the first 11.85 to 17.95 s after its return (13 returns, routes 9a to a2) its
  standby CRZ_INFO has no ACC_SET_ALLOWED: with it clear RES did nothing in 8 of 8 presses, with it set it engaged
  in 10 of 10 (routes 9d, a2). Two frames more behind the radar's, on bus 0:
  - engaged, with the radar's frames in standby: the orange steering wheel on the cluster, from CAM_LANEINFO
    (mazdacan.py, OWN_CRUISE_WHEEL), where openpilot's is the only copy on bus 0. Not a CRZ_CTRL of openpilot's
    behind the radar's: CRZ_CTRL has no counter, the cluster showed both, the set indicator and the distance bars
    flickering (routes a4, a5). The set indicator stays white
  - not engaged, behind a radar standby frame without ACC_SET_ALLOWED: openpilot's own standby frame, with it
    whenever main is on and the brake is up, as with the radar silenced. The counter is one further, so the PCM
    takes openpilot's and the radar's are repeats. On the road (route a4): the PCM engaged on it 4.7 and 9.2 s
    after the radar's return, on the driver's RES and SET+
  - a radar still starting up (RADAR_UP_FRAMES) that ends its cruise doesn't end openpilot's. Route a4, both times:
    the radar's frame was engaged for one frame 0.04 to 0.07 s after the PCM, then standby again with byte 4 bit 4
    and CRZ_CTRL DISPLAY_MSG 7, and openpilot's frames stopped for it: the PCM's cruise ended 0.09 s later
REJOIN (8)  OWN_CRUISE, and the restarted radar's MRCC is made to join. It joins no cruise that runs: with the PCM's
  cruise on under openpilot's frames its standby frame had ACC_SET_ALLOWED in 0 of 6,717 frames in the first 12 s
  after a return and in 18 of 2,108 from then to 60 s, and it engaged after none of 8 SET or RES presses there
  (routes 98 to a2). With the cruise ended it has the bit 0.06 s later (route 9d), and a RES then engaged the PCM
  within 0.08 s and the radar with it (10 of 10). So, once, when the radar has talked for RADAR_UP_FRAMES and the
  car rolls with nothing to brake for:
  - openpilot's frames stop, and CANCEL ends the PCM's cruise (carcontroller.py, the headless cruise): left with
    the radar's standby frames alone the PCM kept it (route a9)
  - RES is pressed for the driver as soon as the radar's frame has ACC_SET_ALLOWED, or REJOIN_WAIT_FRAMES after the
    cruise ended whatever it says, then with openpilot's own standby frame behind the radar's as in OWN_CRUISE: the
    PCM takes the RES either way, a radar that still refuses leaves the cruise openpilot's alone
  - the car state keeps the cruise engaged meanwhile (radar_takeover.py, bridge_cruise), so openpilot doesn't
    disengage. Past REJOIN_PRESS_FRAMES without the PCM's cruise it does, as for any cruise that ended
  The panda lets openpilot's RES through and engages again only in its rejoin window (safety/modes/mazda.h,
  MAZDA_REJOIN_WINDOW, 1.2 s from the cruise's end), and exits controls for that gap: no steering torque in it.
  UNTESTED, all of it: how many standby frames the PCM takes before its cruise ends, and how the gap feels
STANDBY_HOLD (9)  The stop without a silence: the radar's MRCC is off for it, and on again after.
    radar      engaged ... | off ........................................ | engaged
    openpilot  engaged ... | engaged, stop bits, hold, unlatch, launch ... | engaged
  Whether a radar whose MRCC is off has to be silenced at all. One stop says it needn't (route a8 seg 4 +26.5, the
  radar back 6 s and so not silenced): no stop bit and no RESUME_UNLATCHING in its 341 frames, the body latched its
  hold 3.6 s after the standstill on openpilot's stop bits, as with the radar silenced (3.3 to 3.7 s), and the hold
  state never flickered. The driver's gas let that hold go: openpilot's unlatch pulse there is UNTESTED.
  - the split, on the way into the stop (EARLY_SILENCE_SPEED, EARLY_SILENCE_ACCEL): openpilot's frames stop and
    CANCEL ends the radar's MRCC and the PCM's cruise together. From the PCM's cruise ending RES is pressed, with
    openpilot's standby frame behind the radar's as in OWN_CRUISE, for SPLIT_RES_FRAMES and no longer: the PCM is to
    take it on openpilot's ACC_SET_ALLOWED, the radar is to miss it, its own bit comes 0.06 to 0.13 s after the
    cruise ended (routes 9d, a8) and it took no press with the bit clear (8 of 8). UNTESTED, all of it: whether the
    PCM takes a RES that soon after a CANCEL (the soonest logged 0.6 s), and whether the radar misses it. A radar
    that joined is silenced for the stop as in OWN_CRUISE. A PCM that didn't take it leaves no cruise: openpilot
    disengages, the car rolling at under 1 m/s
  - the stop, hold and launch behind the radar's standby frames, the radar not silenced
  - the rejoin once under way, as in REJOIN
  The panda lets a RES through only in its rejoin window and opens none within 10 s of the last (safety/modes/
  mazda.h, MAZDA_REJOIN_LOCKOUT): a split or a rejoin begins no sooner than WINDOW_GAP_FRAMES after the last, a stop
  that comes sooner is silenced

From the plan's first frame asking to go to the unlatch pulse, at a body-held stop (the simulated car of
tests/test_radar_race.py, TestLaunchOrder, with the radar's restart as logged, below): HOLD_SILENCE 0.57 to 1.28 s
(the count twice, 0.05 to 0.2 s each, for the release and again by long control once the radar is back, the session
request up to 0.5 s, the restart 0.42 s), RADAR_FIRST 0.42 to 0.43 s, LAUNCH_FIRST within 0.01 s. The body then lets
go 0.15 s after the pulse begins and the brake is off after about 0.47 s (stock, routes 60 to 62), whichever mode.

Engagement: openpilot keeps its own engaged state for these frames. It begins with the PCM's cruise (the driver's SET
or RES) and ends with the brake, CANCEL, the PCM's cruise, or the radar's ACC_ACTIVE falling: the radar ended its
cruise, and its standby frames are then the only ones. openpilot disengaging for any other reason ends it as well.
Ended, nothing is sent until the PCM's cruise has ended and
begun again. So ACC_ACTIVE at the PCM is the radar's whenever the radar decides it, and openpilot's while the radar
has none to give (silenced, restarting, or in standby since its restart).

The radar's restart (19 of 19 releases, routes 45 to 90): its first frame 70 to 90 ms after the default session
request, 13 frames of status 0x03 with the counter held at 0, then status 0x01 with the counter running from 1.
The PCM must take none of those, so the last counter it took has to be the one the radar's next frame carries:
- before the radar is back, openpilot's own frames go out in pairs on bus 0, counters 1 then 0 (RETURN_PAIR): the
  PCM takes both, and a power-on frame (0) is a repeat whenever it comes
- behind each of the first 12 power-on frames, the same pair
- behind the 13th, counter 1 alone: the radar's first running frame (1) is the repeat
- from then on, the radar's counter + 1
A frame of the radar's that isn't plain cruise gets nothing behind it: a status other than 0x01 and 0x03, or bit 44
or 53 (status 0x8D with bit 53 braked the car on route 82, the radar's candidate emergency braking).

Selector (override) control for an engaged radar's hard braking, as radar_shadow.py has it (Astrom & Hagglund,
Advanced PID Control, 2006; hysteresis after Liberzon, Switching in Systems and Control, 2003): below
BRAKE_PRIORITY_ON the frame carries min(radar, openpilot) until the radar is back above BRAKE_PRIORITY_OFF.

HEURISTIC: SILENCE_AFTER_FRAMES, SETTLED_CYCLES, the RESUME_ timings and all of REJOIN_ and SPLIT_ are chosen, not derived. POWER_ON_FRAMES is
the count in every restart logged, nothing says the radar keeps to it. RADAR_UP_FRAMES is the ~12 s a restarted
radar takes before it accepts a SET, and a margin: one event says a radar silenced while it starts up comes back
faulted (route 98, 0.36 s after its return), nothing says how long it needs. Until then a stop is held as in RACE,
behind the radar's frames.

On the road (routes 97 to 9b): the PCM keeps its cruise through a silencing and the return, and the body takes the
hold 3.35 to 4.1 s after the radar goes quiet. The restarted radar stays in standby without ACC_SET_ALLOWED while
the PCM's cruise is on, so AutoResume hasn't pressed yet. Still untested: a launch by openpilot's pulse from a
body-held stop, every launch so far began with the gas. RADAR_FIRST and the modes after it haven't been on
the road. In LAUNCH_FIRST and STOP_BITS_KEPT the radar restarts with the car rolling and openpilot's command positive, where HOLD_SILENCE had it
parked and held: the PCM then takes the frame pairs at twice the rate with a command to go in them.
"""
from opendbc.car.mazda.longcontrol import (LAUNCH_INTENT_COUNT, RELEASE_EARLY_ACCEL, RELEASE_EARLY_FRAMES, RELEASE_FAST_ACCEL,
                                           RELEASE_FAST_WEIGHT)
from opendbc.car.mazda.radar_shadow import BRAKE_PRIORITY_OFF, BRAKE_PRIORITY_ON, crz_info_accel

OFF, RACE, HOLD_SILENCE, RADAR_FIRST, LAUNCH_FIRST, STOP_BITS_KEPT, STOP_BITS_RADAR_ON, OWN_CRUISE, REJOIN, STANDBY_HOLD = range(10)
SILENCING_MODES = (HOLD_SILENCE, RADAR_FIRST, LAUNCH_FIRST, STOP_BITS_KEPT, OWN_CRUISE, REJOIN, STANDBY_HOLD)
# the stop is let go on the plan's first frame asking to go
FIRST_FRAME_MODES = (RADAR_FIRST, LAUNCH_FIRST, STOP_BITS_KEPT, STOP_BITS_RADAR_ON, OWN_CRUISE, REJOIN, STANDBY_HOLD)
LAUNCH_FIRST_MODES = (LAUNCH_FIRST, STOP_BITS_KEPT, OWN_CRUISE, REJOIN, STANDBY_HOLD)  # the launch is openpilot's with the radar still silent
OWN_CRUISE_MODES = (OWN_CRUISE, REJOIN, STANDBY_HOLD)  # the orange wheel and openpilot's standby frames over a radar in standby

STATUS_NORMAL, STATUS_POWER_ON = 0x01, 0x03  # ERROR_STATUS, byte 0
POWER_ON_FRAMES = 13       # the radar's status 0x03 frames after a restart, counter 0
RETURN_PAIR = (1, 0)       # counters of openpilot's own frames on bus 0 while the radar is on its way back
SETTLED_CYCLES = 3         # frames in a row behind the radar's running ones: the race is on again

SILENCE_AFTER_FRAMES = 30  # control frames (0.3 s) openpilot has held a standstill before the radar is silenced
# OWN_CRUISE_MODES, the early silence: the radar is silenced on the way into a stop, before either sends a stop bit,
# and is back once the car rolls again. With both sending them the body's hold flipped between releasing and idle on
# every frame, from openpilot's stop bits at 0.28 m/s to the silence 0.29 s after the standstill (route a6, three
# stops of three, 0.42 s each), and whether a hold then latches is down to the EPB frame's place between two radar
# frames. Back once the car rolls from that stop. For a stop that never came, hysteresis switching (Liberzon,
# Switching in Systems and Control, 2003): silenced under EARLY_SILENCE_SPEED, back above EARLY_RETURN_SPEED.
# HEURISTICS: EARLY_SILENCE_SPEED is above the 0.51 to 0.54 m/s the radar raised its own stop bits at (7 rolling
# stops of 7) by about as much again; EARLY_RETURN_SPEED is above it and the idle creep's 0.9 m/s. EARLY_SILENCE_ACCEL
# tells a stop from a crawl: of 33 times an engaged car fell under 1.0 m/s and stood within 6 s the request was under
# it at 32 (routes 98 to a6, -0.27 to -1.50; the one at 0.00), of 12 it didn't stand at 4 (-0.44 to -1.30).
# UNTESTED: a radar silenced while the car rolls, all 13 silences measured were at a standstill
EARLY_SILENCE_SPEED = 1.0   # m/s
EARLY_RETURN_SPEED = 1.75   # m/s
EARLY_SILENCE_ACCEL = -0.25  # m/s^2
RADAR_UP_FRAMES = 1500     # control frames (15 s) the radar has talked since its restart before it is silenced

RESUME_PRESS_FRAMES = 30   # 0.3 s of RES, the driver's presses are 0.13 to 0.19 s
RESUME_RETRY_FRAMES = 200  # from one press to the next while the radar still isn't engaged
RESUME_MAX_PRESSES = 3

SPLIT_CANCEL_FRAMES = 30   # control frames (0.3 s) for the PCM's cruise to end on the CANCEL, or the split is off
SPLIT_CANCEL_PERIOD = 10   # a CANCEL again each 0.1 s until the cruise has ended
SPLIT_RES_FRAMES = 6       # 60 ms of RES from the cruise's end: two button frames, under the radar's 0.06 to 0.13 s
SPLIT_PRESS_FRAMES = 40    # 0.4 s from the cruise's end for the PCM's cruise to be on again
WINDOW_GAP_FRAMES = 1100   # 11 s between two of the panda's rejoin windows, its lockout is 10 s
REJOIN_DROP_FRAMES = 30   # control frames (0.3 s) for the PCM's cruise to end once openpilot's frames stop, or the race goes on
REJOIN_WAIT_FRAMES = 10   # 0.1 s from the cruise's end for the radar's ACC_SET_ALLOWED, then RES whatever it says
# 1.0 s of RES from the cruise's end for the PCM to take it, inside the panda's window of 1.2 s. With 0.4 s, and the
# panda's window 0.25 s for a miscounted PEDALS rate, 4 RES frames in 0.15 s went out and the PCM took none (route aa
# seg 2 +29.86), the driver's RES 4.2 s later it took. Upstream presses for as long as it wants to go
REJOIN_PRESS_FRAMES = 100
# HEURISTIC: REJOIN_MIN_SPEED is under the creep openpilot launches at in these modes (2.5 m/s, openpilot
# accel_boost.py TEST_CREEP_SPEED), above EARLY_RETURN_SPEED. It was 3.0: on route a8 the car was under that for the
# whole of one return of three
REJOIN_MIN_SPEED = 2.0    # m/s
REJOIN_MIN_ACCEL = -0.3   # m/s^2, the plan's: nothing to brake for while the cruise is off
REJOIN_MAX_TORQUE = 0.2   # of the steering torque limit: the torque is off for the gap


def crz_info_engaged(dat: bytes) -> bool:
  """ACC_ACTIVE (bit 33)"""
  return bool(dat[4] & 0x02)


def crz_info_set_allowed(dat: bytes) -> bool:
  """ACC_SET_ALLOWED (bit 34): the brake is up and the radar takes a SET or RES"""
  return bool(dat[4] & 0x04)


def crz_info_plain(dat: bytes) -> bool:
  """The radar's frame of plain cruise, engaged or standby: status 0x01 without bit 44 or bit 53"""
  return dat[0] == STATUS_NORMAL and not dat[5] & 0x10 and not dat[6] & 0x20


def crz_info_standby(dat: bytes | None) -> bool:
  """The radar's running frame of plain cruise, not engaged"""
  return dat is not None and len(dat) == 8 and crz_info_plain(dat) and not crz_info_engaged(dat)


def standby_counter(stock_frame: bytes | None) -> int | None:
  """OWN_CRUISE: the counter of openpilot's standby frame behind the radar's of this control frame. Only behind a
  standby frame that withholds ACC_SET_ALLOWED: one with it needs nothing behind it"""
  if not crz_info_standby(stock_frame) or crz_info_set_allowed(stock_frame):
    return None
  return ((stock_frame[6] & 0x0F) + 1) % 16


class Engagement:
  """openpilot's own engaged state for the frames it sends behind the radar's"""
  def __init__(self):
    self.active = False
    self.ended = False          # until the PCM's cruise has ended: no way back in without a new SET or RES
    self.radar_engaged = False  # the radar's ACC_ACTIVE in its last plain frame

  def update(self, on: bool, cruise_enabled: bool, op_enabled: bool, brake_pressed: bool, cancel_pressed: bool,
             stock_frame: bytes | None, radar_alive: bool, radar_starting: bool = False) -> bool:
    """Every control frame. on: a test mode runs. cruise_enabled: the PCM's cruise. op_enabled: openpilot is
    enabled, and its disengaging for any reason ends this too. radar_starting: OWN_CRUISE_MODES, the radar hasn't
    been up for long, and its cruise ending isn't openpilot's"""
    radar_ended = False
    if not radar_alive:
      self.radar_engaged = False  # silenced: not the radar ending its cruise
    elif stock_frame is not None and crz_info_plain(stock_frame):
      engaged = crz_info_engaged(stock_frame)
      radar_ended = self.radar_engaged and not engaged and not radar_starting
      self.radar_engaged = engaged
    if not on or not cruise_enabled:
      self.active = self.ended = False
    elif brake_pressed or cancel_pressed or radar_ended or (self.active and not op_enabled):
      self.active, self.ended = False, True
    elif not self.ended:
      self.active = op_enabled
    return self.active


class RaceFrames:
  """The counters of openpilot's frames behind the radar's frame of this control frame, and the radar's hard braking"""
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.power_on = 0  # of the radar's power-on frames since its restart
    self.cycles = 0    # frames in a row sent behind the radar's running ones
    self.radar_priority = False
    self.radar_accel = 0.

  @property
  def settled(self) -> bool:
    return self.cycles >= SETTLED_CYCLES

  def update(self, stock_frame: bytes | None, frames: int = 1) -> list[int]:
    """stock_frame: the radar's latest CRZ_INFO of this control frame, None when none came. frames: how many came"""
    if stock_frame is None or len(stock_frame) != 8:
      return []
    counter = stock_frame[6] & 0x0F
    if stock_frame[0] == STATUS_POWER_ON:
      self.power_on += max(frames, 1)
      self.cycles = 0
      if self.power_on >= POWER_ON_FRAMES:
        return [(counter + 1) % 16]
      return [(counter + 1) % 16, counter]
    self.power_on = 0
    if not crz_info_plain(stock_frame):
      self.cycles = 0
      return []
    self.cycles += 1
    return [(counter + 1) % 16]

  def arbitrate(self, stock_frame: bytes) -> None:
    """Whether the engaged radar brakes hard, from its frame"""
    self.radar_accel = crz_info_accel(stock_frame)
    if not crz_info_engaged(stock_frame) or self.radar_accel > BRAKE_PRIORITY_OFF:
      self.radar_priority = False
    elif self.radar_accel < BRAKE_PRIORITY_ON:
      self.radar_priority = True

  def limit(self, accel: float) -> float:
    """openpilot's command, or the lower of the two while the engaged radar brakes hard"""
    return min(accel, self.radar_accel) if self.radar_priority else accel


class HoldSilence:
  """The stop of the silencing modes: when the radar is silenced for a hold, and when it is given back"""
  IDLE, SILENCE, RETURN = range(3)

  def __init__(self):
    self.launch_intent_count = LAUNCH_INTENT_COUNT  # 1 in FIRST_FRAME_MODES
    self.launch_first = False  # LAUNCH_FIRST_MODES: given back once the car rolls, the launch is openpilot's before that
    self.early = False       # OWN_CRUISE_MODES: silenced on the way into the stop
    self.stood = False       # the early silence's stop came
    self.keep_standby = False  # STANDBY_HOLD: a radar in standby isn't silenced
    self.state = self.IDLE
    self.held_frames = 0     # openpilot holding at a standstill, in a row
    self.stopped_frames = 0  # of this standstill
    self.intent = 0          # the plan asking to go, as longcontrol.py counts it
    self.radar_stop = False  # the radar set its own stop bits at this standstill: its stop, the body holds it
    self.radar_up = 0        # control frames the radar has talked with no takeover under way, up to RADAR_UP_FRAMES

  @property
  def active(self) -> bool:
    return self.state != self.IDLE

  @property
  def want_silence(self) -> bool:
    return self.state == self.SILENCE

  @property
  def returning(self) -> bool:
    return self.state == self.RETURN

  def update(self, on: bool, standstill: bool, holding: bool, radar_stop: bool, radar_alive: bool, radar_stock: bool,
             race_settled: bool, plan: float, gas_pressed: bool, v_ego: float = 0., radar_standby: bool = False) -> None:
    """Every control frame. on: the test runs and openpilot is engaged. holding: openpilot's long control holds the
    stop. radar_stop: the radar's frame of this control frame has a stop bit. radar_stock: no takeover or release of
    the radar is under way (radar_takeover.py, STOCK). plan: the acceleration asked for"""
    self.radar_up = min(self.radar_up + 1, RADAR_UP_FRAMES) if (radar_alive and radar_stock) else 0
    if not standstill:
      self.stopped_frames, self.radar_stop = 0, False
    else:
      self.stopped_frames += 1
      self.radar_stop = self.radar_stop or radar_stop
    if not on:
      self.state, self.held_frames, self.intent, self.stood = self.IDLE, 0, 0, False
      return

    if self.state == self.IDLE:
      self.held_frames = self.held_frames + 1 if (standstill and holding) else 0
      # not a radar still starting up: silenced again 0.36 s after its return it came back with its faults set for
      # the rest of the drive (route 98)
      stop_ahead = self.early and v_ego < EARLY_SILENCE_SPEED and plan < EARLY_SILENCE_ACCEL and not gas_pressed
      kept = self.keep_standby and radar_standby
      if (self.held_frames >= SILENCE_AFTER_FRAMES or stop_ahead) and self.radar_up >= RADAR_UP_FRAMES and not self.radar_stop and not kept:
        self.state, self.intent = self.SILENCE, 0
    elif self.state == self.SILENCE:
      # the launch is held back from long control while the radar is away, so its release is counted here
      threshold = RELEASE_EARLY_ACCEL if self.stopped_frames <= RELEASE_EARLY_FRAMES else 0.
      if plan > threshold:
        self.intent += RELEASE_FAST_WEIGHT if plan > RELEASE_FAST_ACCEL else 1
      else:
        self.intent = 0
      launch = not self.launch_first and (gas_pressed or self.intent >= self.launch_intent_count)
      if self.early:
        # back once the car rolls from the stop, as in LAUNCH_FIRST_MODES: the EPS blocks the steering for 3.3 to
        # 3.5 s from the radar's first frame (14 returns of 14, routes a6 to a9), which at a roll it does anyway.
        # Given back at EARLY_RETURN_SPEED openpilot disengaged for it (route a9). That speed is only for a stop
        # that never came
        self.stood = self.stood or standstill
        if (self.stood and not standstill) or v_ego >= EARLY_RETURN_SPEED:
          self.state, self.stood = self.RETURN, False
      elif launch or not standstill:
        self.state = self.RETURN
    # given back once the release is through, not while a radar just asked to go quiet still talks (route 98: the
    # cruise dropped for 0.55 s). A launch called off is a hold again, behind the radar's frames while it starts up
    elif self.radar_up and race_settled:
      self.state, self.held_frames = self.IDLE, 0


class Split:
  """STANDBY_HOLD: CANCEL ends the radar's MRCC and the PCM's cruise, and a RES at once begins the PCM's again on
  openpilot's standby frame, before the radar allows a SET"""
  IDLE, CANCEL, PRESS = range(3)

  def __init__(self):
    self.state = self.IDLE
    self.frames = 0
    self.tried = False  # once per stop

  @property
  def active(self) -> bool:
    return self.state != self.IDLE

  @property
  def standby(self) -> bool:
    """openpilot's own standby frame behind the radar's: its ACC_SET_ALLOWED is what the PCM takes the RES on"""
    return self.state == self.PRESS

  def update(self, on: bool, ready: bool, under_way: bool, pcm_cruise: bool) -> tuple[bool, bool]:
    """Every control frame. on: the mode runs and openpilot is engaged. ready: openpilot's frames run behind an
    engaged radar's and a stop is ahead. under_way: the car is past that stop, the next may be split again.
    Whether CANCEL is to be sent on this frame, and whether RES is pressed"""
    if under_way:
      self.tried = False
    if not on:
      self.state = self.IDLE
      return False, False
    if self.state == self.IDLE:
      if ready and not self.tried:
        self.state, self.frames, self.tried = self.CANCEL, 0, True
        return True, False
      return False, False
    self.frames += 1
    if self.state == self.CANCEL:
      if not pcm_cruise:
        self.state, self.frames = self.PRESS, 0
        return False, True
      if self.frames > SPLIT_CANCEL_FRAMES:
        self.state = self.IDLE
      return self.active and self.frames % SPLIT_CANCEL_PERIOD == 0, False
    if pcm_cruise or self.frames > SPLIT_PRESS_FRAMES:
      self.state = self.IDLE
      return False, False
    return False, self.frames < SPLIT_RES_FRAMES


class Rejoin:
  """REJOIN: openpilot's frames withheld until the PCM's cruise ends, then RES, so the restarted radar's MRCC joins"""
  IDLE, DROP, PRESS = range(3)

  def __init__(self):
    self.state = self.IDLE
    self.frames = 0
    self.tried = False  # once per return of the radar

  @property
  def active(self) -> bool:
    return self.state != self.IDLE

  @property
  def standby(self) -> bool:
    """The radar had its time: openpilot's own standby frame behind the radar's, should it still withhold the bit"""
    return self.state == self.PRESS and self.frames > REJOIN_WAIT_FRAMES

  def update(self, on: bool, ready: bool, radar_alive: bool, pcm_cruise: bool, stock_frame: bytes | None) -> bool:
    """Every control frame. on: the mode runs, openpilot is engaged and nothing ended its cruise. ready: the race is
    settled behind a radar in standby that has started up, and the car may coast a moment. True while RES is to be
    pressed"""
    if not radar_alive or (stock_frame is not None and crz_info_plain(stock_frame) and crz_info_engaged(stock_frame)):
      self.tried = False  # silenced, or its MRCC engaged: in standby again, it may be asked in again
    if not on:
      self.state = self.IDLE
      return False
    if self.state == self.IDLE:
      if ready and not self.tried:
        self.state, self.frames, self.tried = self.DROP, 0, True
      return False
    self.frames += 1
    if self.state == self.DROP:
      if not pcm_cruise:
        self.state, self.frames = self.PRESS, 0
      elif self.frames > REJOIN_DROP_FRAMES:
        self.state = self.IDLE
      return False
    if pcm_cruise or self.frames > REJOIN_PRESS_FRAMES:
      self.state = self.IDLE
      return False
    return self.frames > REJOIN_WAIT_FRAMES or (crz_info_standby(stock_frame) and crz_info_set_allowed(stock_frame))


class AutoResume:
  """The silencing modes: RES for the driver once the restarted radar takes it, so its MRCC joins the cruise still
  engaged"""
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.since: int | None = None  # control frames since the press under way began
    self.presses = 0

  def update(self, on: bool, stock_frame: bytes | None) -> bool:
    """on: openpilot's frames run behind the radar's and the car moves. True while RES is to be pressed"""
    radar_in = stock_frame is not None and (crz_info_engaged(stock_frame) or not crz_info_plain(stock_frame))
    if not on or radar_in:
      self.reset()
      return False
    if self.since is None:
      if stock_frame is None or not crz_info_set_allowed(stock_frame) or self.presses >= RESUME_MAX_PRESSES:
        return False
      self.since = 0
      self.presses += 1
    self.since += 1
    if self.since > RESUME_RETRY_FRAMES:
      self.since = None
      return False
    return self.since <= RESUME_PRESS_FRAMES

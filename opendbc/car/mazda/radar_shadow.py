"""openpilot's acceleration with the stock radar alive: a copy behind each of the radar's CRZ_INFO frames.

The radar is never silenced. The driver's own MRCC is engaged and the radar keeps sending CRZ_INFO, so whatever it
does on the bus, emergency braking included, is still there. Right after each radar frame a copy of it goes out on
bus 0 with the counter one further and openpilot's ACCEL_CMD; every other bit is the radar's.

Why the PCM takes the copy (acceptance probe, drive 0000005d, reports/mazda-pcm-crz-info.md): it accepts a
CRZ_INFO whose checksum is right and whose counter differs from the last one it accepted, read from a one-frame
buffer every 10 ms or less. Once it has read the copy of frame k (counter k+1), the radar's own frame k+1 is a
repeat and is dropped, and the copy behind that one is taken: openpilot holds the command for as long as each copy
is read before the radar's next frame, 20 ms later. A copy that comes too late loses that one cycle to the radar's
frame. From here a copy leaves 3 to 16 ms after the radar's frame (pandad polls every 10 ms); on drives 47 and 48
copies sent this way held the PCM's request through most of every 100 ms burst. Stop sending and the radar's next
frame is taken again: the fallback is the stock car, and nothing has to be handed back.

What goes in the copy:
- Selector (override) control, Astrom & Hagglund, Advanced PID Control (2006); Glattfelder & Schaufelberger, Control
  Systems with Input and Output Constraints (2003): of two controllers on one actuator the more conservative command
  wins while the constraint is active. Here the constraint is the radar braking hard: then the copy carries
  min(radar, openpilot), so it never asks for less braking than the radar's frame did. The same low select applies
  at a standstill while the radar brakes at all (under BODY_HOLD_ACCEL, its relaxed command once the body holds the
  car), so openpilot can hold a stop but doesn't launch against the radar's braking. A collision-mitigation request
  having priority over ACC is ISO 22839 and UN R152.
- Launching, as the radar does it. Stopped, the body takes the hold after about 4.5 s, the radar drops its stop bits
  and relaxes its command to raw -1, and then waits for the driver: it launches on the gas or RES only, with a
  RESUME_UNLATCHING pulse (drives 61 and 62: 0.12 to 0.18 s of it at 215.6, 418.9 and 391.9 s). With the low select
  on that relaxed command openpilot's plan could not launch either (drive 61 at 214 and 711 s: the lead pulled away,
  the plan asked +0.4 to +0.85, the copy stayed at 0 until the gas). So the copy runs the owned command's stop and go
  (longcontrol.py) from a standstill: the plan must ask to go for LAUNCH_INTENT_COUNT, a body-held stop is released
  by one pulse, and the command ramps up from the hold. The radar's frames with stop bits are still never copied:
  while it holds a stop itself, it alone launches.
- The radar's own launch (its RESUME_UNLATCHING frames) is copied like any other frame, with its unlatch bit cleared,
  while openpilot sends: openpilot's stop and go decide, and its own launch sends its own pulse. Two drives showed what
  leaving those frames uncopied did. Drive 8d seg 3 at 50 s: openpilot stopped for nothing the radar saw, and from the
  standstill on the radar sent RESUME_UNLATCHING on every other frame with no pedal or button pressed. Those frames
  gave the PCM the radar's +1.9 m/s^2 and released the hold, each clean frame between them started the copy afresh from
  the radar's +1.9 so it never got back to openpilot's -1.0, and the car rolled on until the driver braked. Drive 8e
  seg 6: on the launch from the radar's own body-held stop, the copy started afresh between the radar's pulses, held
  again at the standstill, and the body re-took the hold at each pulse (HOLD_STATE flickering 2 and 5 up to 27 times).
  By the selector rule above, the stop is the more conservative of the two commands. While openpilot sends nothing
  (the gas pressed, say) the radar's launch stays whole.
- Stopping, as the radar does it, where openpilot stops and the radar doesn't (a stop sign, or a lead that was
  already standing, which the radar keeps among its stationary objects). The command alone doesn't hold the car:
  drives 88 and 89 (88 at 68.4 and 201.7 s, 89 at 85.0 and 137.6 s), copies at -1.00 without stop bits, the DSC let
  go 2.5 to 3 s after the stop and the car crept on, while the radar's own stop (89 at 272.9 s, its STOPPING bit) was
  held by the body 4 s in. So the copy carries the owned command's stop bits (longcontrol.py, as openpilot-only mode
  sends them) until the body has the hold, and then its relaxed command. Unverified: the radar's own frame, without
  stop bits, still wins a cycle now and then.
- Hysteresis on that switch, Liberzon, Switching in Systems and Control (2003): priority is taken below
  BRAKE_PRIORITY_ON and given back above BRAKE_PRIORITY_OFF, so a radar command sitting at the threshold doesn't chatter.
- Bumpless transfer, Hanus, Kinnaert & Henrotte, Automatica 23(6), 1987: the command starts from the one the
  powertrain is acting on and may rise by at most JERK_UP from the last one sent, so taking over and getting the
  command back after the radar braked are both smooth. Falling is never limited. Without a pedal that is the radar's
  own command, which the PCM follows. After the gas it isn't: the driver's foot drove the car, the radar's command
  and the PCM's ACCEL_REQUEST were both elsewhere (drive 70 at 28.1 s: car +0.8, radar +1.8, PCM -0.4, and starting
  from the radar's stepped the PCM's request from -0.5 to +1.7). The PCM's ACCEL_REQUEST isn't the car's state then
  either: off a command it tracks the car's acceleration slowly, rising at about 0.3 m/s^3 (drive 74), so under the
  gas it lags the car by 1 to 2 m/s^2. So the first copy after the gas starts from the car's own acceleration (aEgo,
  as openpilot's planner resets to it). Simulated over drives 70 and 74 with a first-order powertrain fitted to 60
  releases (mazda_aeb/handover_sim.py), it moved the car least of the radar's command, the PCM's request and aEgo.
- HEURISTIC: the two thresholds. -1.5 m/s^2 is the value the race simulation (mazda_pcm_twin.py) was run with, not a
  derived one. The grounded alternatives are the pure low select (BRAKE_PRIORITY_ON = +inf: openpilot may only ever
  brake more than the radar) or a threshold taken from the radar's own command statistics once its emergency path is
  identified.

Which one the PCM took (Ownership): the PCM's own CRZ_EVENTS.ACCEL_REQUEST follows the ACCEL_CMD it acts on, within
a row or so while moving (drives 47, 48). Each sample is compared with the copies and the radar's commands of the
last MATCH_CYCLES cycles: within MATCH_TOL of a copy and of no radar command it is openpilot's, the other way round the
radar's, and when it fits both or neither it isn't counted. So the share only says something while the two commands
differ, and nothing at a standstill, where the PCM's request is rate limited. MATCH_TOL is from the measurement:
ACCEL_REQUEST reads 0.001 off the command and its scale differs by up to 0.002 over the range.

Never sent: without the radar's engaged frame and a checksum reproduced here, on a frame with a stop bit (the radar's
stop stays whole), on one with the unlatch bit while no copy is going out (nor does such a frame start the copy), or
when the radar's command is outside what openpilot may send. The car
controller also sends none while the stock system brakes for a collision (carstate stock_aeb, an assumed signal).
"""
from collections import deque

from opendbc.car.mazda.longcontrol import ACCEL_MAX, ACCEL_MIN, BODY_HOLD_ACCEL, JERK_UP, LongControl
from opendbc.car.mazda.mazdacan import crz_info_inverted_sum
from opendbc.car.mazda.radar_probe import crz_info_probe

RADAR_FRAME_DT = 0.02        # s, CRZ_INFO is 50 Hz
BRAKE_PRIORITY_ON = -1.5     # m/s^2: the radar brakes harder than this and its braking can't be weakened
BRAKE_PRIORITY_OFF = -1.0    # and gives the command back above this

MATCH_TOL = 0.01     # m/s^2 between ACCEL_REQUEST and the command it follows
MATCH_CYCLES = 5     # radar frames (100 ms) back a sample may be answering
SHARE_WINDOW = 50    # ACCEL_REQUEST samples, 1 s
SHARE_MIN = 10       # of them told apart before a share is given


def crz_info_accel(dat: bytes) -> float:
  """ACCEL_CMD, 13 bits from bit 17, 1/1024 m/s^2 offset -4"""
  return (((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)) / 1024 - 4


def crz_info_stop_bits(dat: bytes) -> bool:
  """STOPPING (bit 42), STOPPING_2 (bit 52) or RESUME_UNLATCHING (bit 54)"""
  return bool(dat[5] & 0x04 or dat[6] & 0x50)


def crz_info_radar_stop(dat: bytes) -> bool:
  """STOPPING (bit 42) or STOPPING_2 (bit 52)"""
  return bool(dat[5] & 0x04 or dat[6] & 0x10)


def crz_info_unlatching(dat: bytes) -> bool:
  """RESUME_UNLATCHING (bit 54)"""
  return bool(dat[6] & 0x40)


def crz_info_no_unlatch(dat: bytes) -> bytes:
  """The frame with RESUME_UNLATCHING (bit 54) cleared"""
  dat = bytearray(dat)
  dat[6] &= 0xBF
  dat[7] = crz_info_inverted_sum(dat)
  return bytes(dat)


def crz_info_stop(dat: bytes) -> bytes:
  """The frame with STOPPING (bit 42) and STOPPING_2 (bit 52) set"""
  dat = bytearray(dat)
  dat[5] |= 0x04
  dat[6] |= 0x10
  dat[7] = crz_info_inverted_sum(dat)
  return bytes(dat)


def crz_info_unlatch(dat: bytes) -> bytes:
  """The frame with RESUME_UNLATCHING (bit 54) set"""
  dat = bytearray(dat)
  dat[6] |= 0x40
  dat[7] = crz_info_inverted_sum(dat)
  return bytes(dat)


class Arbiter:
  """Which acceleration goes in the copy, one call per radar frame. No CAN in here: the race simulation runs it too"""
  def __init__(self):
    self.accel = 0.              # the last one sent
    self.radar_priority = False  # the radar is braking hard: the lower of the two goes out

  def reset(self, radar_accel: float) -> None:
    self.accel = radar_accel
    self.radar_priority = False

  def update(self, radar_accel: float, plan: float, standstill: bool = False) -> float:
    if radar_accel < BRAKE_PRIORITY_ON:
      self.radar_priority = True
    elif radar_accel > BRAKE_PRIORITY_OFF:
      self.radar_priority = False
    # stopped, any braking of the radar's holds: its relaxed command while the body holds the car isn't braking
    radar_holds = standstill and radar_accel < BODY_HOLD_ACCEL - 1e-6
    target = min(radar_accel, plan) if (self.radar_priority or radar_holds) else plan
    target = min(max(target, ACCEL_MIN), ACCEL_MAX)
    self.accel = min(target, self.accel + JERK_UP * RADAR_FRAME_DT)
    return self.accel


class Ownership:
  """Whose command the PCM follows, from its ACCEL_REQUEST"""
  def __init__(self):
    self.cycles: deque[tuple[float, float]] = deque(maxlen=MATCH_CYCLES)  # (copy, radar) ACCEL_CMD, newest last
    self.verdicts: deque[bool | None] = deque(maxlen=SHARE_WINDOW)  # True openpilot's, False the radar's, None untold

  def reset(self) -> None:
    self.cycles.clear()
    self.verdicts.clear()

  def cycle(self, copy_accel: float, radar_accel: float) -> None:
    """A copy went out behind a radar frame"""
    self.cycles.append((copy_accel, radar_accel))

  def observe(self, accel_request: float) -> None:
    if not self.cycles:
      return
    ours = min(abs(accel_request - c) for c, _ in self.cycles) <= MATCH_TOL
    radars = min(abs(accel_request - r) for _, r in self.cycles) <= MATCH_TOL
    self.verdicts.append(None if ours == radars else ours)

  @property
  def share(self) -> float | None:
    """Of the last second's samples that could be told apart, the part that followed openpilot's copy. None with
    too few: the two commands are the same, or the PCM follows neither"""
    told = [v for v in self.verdicts if v is not None]
    return sum(told) / len(told) if len(told) >= SHARE_MIN else None


class RadarShadow:
  def __init__(self):
    self.active = False  # a copy went out behind the latest radar frame
    self.arbiter = Arbiter()
    self.ownership = Ownership()
    self.shaper = LongControl()  # the plan shaped as when openpilot owns the radar; of its stop logic, the launch only
    self.plan = 0.
    self.unlatch = False  # the launch's RESUME_UNLATCHING pulse is playing
    self.stop_bits = False  # stopping or stopped until the body has the hold: STOPPING and STOPPING_2
    self.radar_accel = 0.
    self.sent = 0
    self.after_gas = False  # the gas was pressed since the last copy: the next takeover starts from the car's accel

  @property
  def accel(self) -> float:
    return self.arbiter.accel

  @property
  def radar_priority(self) -> bool:
    return self.active and self.arbiter.radar_priority

  @property
  def pcm_share(self) -> float | None:
    return self.ownership.share if self.active else None

  def stop(self) -> None:
    self.active = False
    self.unlatch = False
    self.stop_bits = False
    self.ownership.reset()

  def observe(self, accel_requests: list[float], standstill: bool) -> None:
    """The PCM's ACCEL_REQUEST samples of this control frame, before update"""
    if self.active and not standstill:
      for a in accel_requests:
        self.ownership.observe(a)

  def _shape(self, plan: float, stopping: bool, v_ego: float, standstill: bool, body_hold: bool) -> float:
    cmd = self.shaper.update(True, True, plan, stopping, standstill, False, body_hold, v_ego)
    self.unlatch = cmd.resume_unlatching
    self.stop_bits = cmd.stopping
    return cmd.accel

  def update(self, enabled: bool, allowed: bool, stock_frame: bytes | None, plan: float, v_ego: float,
             standstill: bool, body_hold: bool = False, a_ego: float | None = None,
             gas_pressed: bool = False, stopping: bool = False) -> bytes | None:
    """One control frame. stock_frame: the radar's CRZ_INFO received this frame, None when none came. plan: the
    acceleration openpilot asks for. body_hold: EPB or Auto Hold holds the car. a_ego: the car's acceleration, where
    the first copy after the gas starts. stopping: the planner is in its stopping state. Returns the copy to send on
    bus 0 now, or None"""
    if gas_pressed:
      self.after_gas = True
    if not (enabled and allowed):
      self.stop()
      return None
    if self.active:
      self.plan = self._shape(plan, stopping, v_ego, standstill, body_hold)
    if stock_frame is None:
      return None

    radar_accel = crz_info_accel(stock_frame) if len(stock_frame) == 8 else ACCEL_MAX + 1
    if crz_info_radar_stop(stock_frame) or not ACCEL_MIN <= radar_accel <= ACCEL_MAX:
      self.stop()
      return None
    radar_go = crz_info_unlatching(stock_frame)
    if radar_go and not self.active:
      return None
    self.radar_accel = radar_accel
    if not self.active:
      start = radar_accel
      if self.after_gas and a_ego is not None:
        start = min(max(a_ego, ACCEL_MIN), ACCEL_MAX)
      self.shaper.reset()
      self.shaper.last_accel = start
      self.arbiter.reset(start)
      self.plan = self._shape(plan, stopping, v_ego, standstill, body_hold)

    last = self.arbiter.accel
    accel = self.arbiter.update(radar_accel, self.plan, standstill)
    dat = crz_info_probe(stock_frame, (stock_frame[6] & 0x0F) + 1, accel - radar_accel)
    if dat is None:  # not the radar's engaged frame, or a checksum not reproduced
      self.arbiter.accel = last
      self.stop()
      return None
    if radar_go:
      dat = crz_info_no_unlatch(dat)
    if self.unlatch:
      dat = crz_info_unlatch(dat)
    elif self.stop_bits:
      dat = crz_info_stop(dat)
    self.arbiter.accel = crz_info_accel(dat)  # as sent, to the bit
    self.ownership.cycle(self.arbiter.accel, radar_accel)
    self.active = True
    self.after_gas = False
    self.sent += 1
    return dat

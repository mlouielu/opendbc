"""
Silencing the CX-5's stock radar so openpilot can send its cruise msgs, and handing it back.

The radar (0x764/0x76C) stops broadcasting while it is in its programming session, and stays there as long as
tester present keeps arriving. It doesn't support CommunicationControl, so the usual ECU disable can't be used.
The radar talks for the first seconds of every drive, so who owns its msgs is decided here and nowhere else:
the car state feeds in what it receives every control frame (observe), the car controller then steps the
session (step) and sends what it says. All timing is in 100 Hz control frames.
"""
from dataclasses import dataclass, field
from enum import IntEnum

RADAR_UDS_ADDR = 0x764
UDS_PROGRAMMING_SESSION = b"\x02\x10\x02\x00\x00\x00\x00\x00"
UDS_DEFAULT_SESSION = b"\x02\x10\x01\x00\x00\x00\x00\x00"
UDS_TESTER_PRESENT = b"\x02\x3E\x80\x00\x00\x00\x00\x00"

# stock CRZ_INFO is 50 Hz, its longest gap seen was 106 ms
ALIVE_FRAMES = 5           # heard within 50 ms: the radar is talking
GONE_FRAMES = 127          # 1.27 s of silence on a healthy bus: the radar is quiet, ~12x its longest gap
GONE_AFTER_ACK_FRAMES = 25  # 0.25 s once it acknowledged this attempt's programming request

PEDALS_FRESH_FRAMES = 20       # 50 Hz
ENGINE_DATA_FRESH_FRAMES = 10  # 100 Hz

# CAM_LANEINFO is ~2 Hz, at worst 0.56 s apart
CAMERA_FRESH_FRAMES = 150
CAMERA_SETTLE_FRAMES = 100

UDS_PERIOD_FRAMES = 50        # at most one UDS msg every 0.5 s, well within the radar's ~5 s S3 timeout
# the least from one request to the next: P3client_phys >= P2server_max (ISO 14229-2), and the radar's session
# response gives its P2server_max as 50 ms (06 50 02 00 32 01 F4)
UDS_MIN_GAP_FRAMES = 5
ATTEMPT_BUDGET_FRAMES = 1000  # 10 s for a silencing or a release
RESTORE_CONFIRM_FRAMES = 10   # the radar must talk for 0.1 s before it counts as back

MAIN_OFF_SAMPLES = 10  # PEDALS samples with both ACC_OFF and ACC_ACTIVE low before main reads off


class RadarState(IntEnum):
  STOCK = 0       # the radar broadcasts, nothing is sent to it
  REQUESTING = 1  # asking it into the programming session
  OWNED = 2       # it is quiet and openpilot sends its msgs
  RESTORING = 3   # asking it back into the default session


class ReleaseResult(IntEnum):
  NONE = 0       # no release asked for, or still under way
  CONFIRMED = 1  # the radar broadcasts again and the request still stands
  TIMED_OUT = 2  # the defaultSession requests ran out of budget while restoring


@dataclass
class UdsReply:
  pci: int
  sid: int
  sub: int
  nrc: int

  @property
  def refusal(self) -> bool:
    # a negative response to session control. 0x78 is "response pending": keep waiting
    return self.pci == 0x03 and self.sid == 0x7F and self.sub == 0x10 and self.nrc != 0x78

  @property
  def programming_ack(self) -> bool:
    return self.pci == 0x06 and self.sid == 0x50 and self.sub == 0x02


class MainSwitch:
  """MRCC main from PEDALS: ACC_OFF (armed, idle) or ACC_ACTIVE (engaged). It reads off after
  MAIN_OFF_SAMPLES samples in a row with both low, brake pressed or not"""
  def __init__(self):
    self.low_samples = MAIN_OFF_SAMPLES

  @property
  def on(self) -> bool:
    return self.low_samples < MAIN_OFF_SAMPLES

  def update(self, samples: list[tuple[bool, bool]]) -> bool:
    for acc_off, acc_active in samples:
      self.low_samples = 0 if (acc_off or acc_active) else min(self.low_samples + 1, MAIN_OFF_SAMPLES)
    return self.on


class CameraSettle:
  """The camera is settled once its own CAM_LANEINFO (bus 2) has been fresh and shown neither its boot marker
  (NO_ERR_BIT, set while booting) nor a latched fault (LAS_FAULT) for CAMERA_SETTLE_FRAMES. BIT2 is the
  auto high beam request, not a health bit"""
  def __init__(self):
    self.frames_since_msg = CAMERA_FRESH_FRAMES  # stale until a msg is received
    self.settled_frames = 0
    self.last_ok = False
    self.high_beam = False

  @property
  def fresh(self) -> bool:
    return self.frames_since_msg < CAMERA_FRESH_FRAMES

  @property
  def settled(self) -> bool:
    return self.settled_frames >= CAMERA_SETTLE_FRAMES

  def update(self, samples: list[tuple[bool, bool, bool]]) -> None:
    """samples: (NO_ERR_BIT, LAS_FAULT, BIT2) of each CAM_LANEINFO received from the camera this frame"""
    self.frames_since_msg = 0 if samples else min(self.frames_since_msg + 1, CAMERA_FRESH_FRAMES)
    if samples:
      self.last_ok = not any(booting or fault for booting, fault, _ in samples)
      self.high_beam = samples[-1][2]
    ok = self.fresh and self.last_ok
    self.settled_frames = min(self.settled_frames + 1, CAMERA_SETTLE_FRAMES) if ok else 0
    self.high_beam = self.high_beam and self.fresh


@dataclass
class RadarActions:
  uds: bytes | None = None  # a request for 0x764 on bus 0
  frames_on: bool = False   # send the radar's msgs in its place


@dataclass
class RadarObservation:
  stock_frames: int = 0  # stock CRZ_INFO received on bus 0 this frame (not openpilot's echoes)
  pedals_received: bool = False
  engine_data_received: bool = False
  can_valid: bool = False
  replies: list[UdsReply] = field(default_factory=list)
  standstill: bool = False
  v_ego: float = 0.
  drive_gear: bool = False
  stock_cruise_engaged: bool = False  # PEDALS.ACC_ACTIVE


class RadarTakeover:
  def __init__(self):
    self.state = RadarState.STOCK
    self.obs = RadarObservation()

    # liveness of the stock radar
    self.stock_seen = False
    self.frames_since_stock = 0
    self.quiet_frames = 0  # silence counted only on a healthy bus
    self.frames_since_pedals = PEDALS_FRESH_FRAMES
    self.frames_since_engine_data = ENGINE_DATA_FRESH_FRAMES
    self.alive_streak = 0  # frames in a row the radar is alive on a healthy bus
    self.restored_frames = 0  # of those, since a default session request went out

    # this attempt (episode)
    self.programming_session_requested = False
    self.programming_acked = False
    self.default_session_requested = False
    self.dwell_frames = 0  # since the current state was entered
    self.frames_since_uds = UDS_PERIOD_FRAMES
    self.frames_on = False

    # this drive
    self.programming_session_ever_requested = False
    self.silenced_once = False
    self.given_up = False
    self.moving_closed = False

    # how the last release went, for the caller
    self.release_result = ReleaseResult.NONE

    self.camera = CameraSettle()

    # developer only, set by the car controller (radar_race.py, HOLD_SILENCE): the radar may be silenced, parked,
    # with cruise engaged, and the car state keeps that cruise as openpilot's while the radar goes and returns
    self.allow_engaged = False
    self.allow_rolling = False  # developer only (radar_race.py, the early silence): allow_engaged while the car rolls too
    # developer only, set by the car controller (radar_race.py): the first default session request of a release goes
    # out UDS_MIN_GAP_FRAMES after the last tester present, not a whole period after. Its repeats keep the period
    self.fast_release = False
    # developer only, set by the car controller (radar_race.py, REJOIN): the car state keeps the cruise engaged while
    # openpilot lets the PCM's end and presses RES for the radar to join
    self.bridge_cruise = False
    self.released_from_owned = False  # this release began with the radar silenced

  @property
  def release_confirmed(self) -> bool:
    return self.release_result == ReleaseResult.CONFIRMED

  @property
  def release_timed_out(self) -> bool:
    return self.release_result == ReleaseResult.TIMED_OUT

  # ***** what the car state sees *****

  @property
  def bus_healthy(self) -> bool:
    return (self.frames_since_pedals < PEDALS_FRESH_FRAMES and self.frames_since_engine_data < ENGINE_DATA_FRESH_FRAMES and
            self.obs.can_valid)

  @property
  def alive(self) -> bool:
    return self.stock_seen and self.frames_since_stock < ALIVE_FRAMES

  @property
  def gone(self) -> bool:
    return self.quiet_frames >= (GONE_AFTER_ACK_FRAMES if self.programming_acked else GONE_FRAMES)

  @property
  def owned(self) -> bool:
    # the radar is quiet and openpilot sends its msgs. A bus blip after the first silencing doesn't undo it:
    # the radar stays in its session, and any stock msg ends ownership through alive
    return self.state == RadarState.OWNED and not self.alive and (self.gone or self.silenced_once)

  @property
  def stock_cruise_engaged(self) -> bool:
    return self.alive and self.obs.stock_cruise_engaged

  @property
  def acc_faulted(self) -> bool:
    # a release timed out, or the radar talks again after it was silenced without being asked to: two masters.
    # Never before the first silencing, the boot is expected to take a while
    two_masters = self.silenced_once and self.alive and self.state != RadarState.RESTORING and not self.release_confirmed
    return self.release_timed_out or two_masters

  def observe(self, obs: RadarObservation, camera_samples: list[tuple[bool, bool, bool]]) -> None:
    self.obs = obs
    self.camera.update(camera_samples)
    self.frames_since_pedals = 0 if obs.pedals_received else min(self.frames_since_pedals + 1, PEDALS_FRESH_FRAMES)
    self.frames_since_engine_data = 0 if obs.engine_data_received else min(self.frames_since_engine_data + 1, ENGINE_DATA_FRESH_FRAMES)

    if obs.stock_frames:
      self.stock_seen = True
      self.frames_since_stock = 0
      self.programming_acked = False  # an ack only counts if the radar has stayed quiet since
    else:
      self.frames_since_stock = min(self.frames_since_stock + 1, ALIVE_FRAMES)

    # silence counts only on a healthy bus, and restarts when the bus recovers
    if obs.stock_frames or not self.bus_healthy:
      self.quiet_frames = 0
    else:
      self.quiet_frames = min(self.quiet_frames + 1, GONE_FRAMES)

    self.alive_streak = self.alive_streak + 1 if (self.alive and self.bus_healthy) else 0
    self.restored_frames = self.restored_frames + 1 if (self.alive_streak and self.default_session_requested) else 0

    # the radar's acknowledgment usually follows its last msg within the same frame
    if self.programming_session_requested and any(r.programming_ack for r in obs.replies):
      self.programming_acked = True

    if self.owned:
      self.silenced_once = True

  # ***** what the car controller does *****

  def _moving_allowed(self, max_speed_kph: float) -> bool:
    return max_speed_kph > 0 and 0 < self.obs.v_ego * 3.6 < max_speed_kph and self.obs.drive_gear and not self.moving_closed

  def stock_cruise_in_the_way(self, release_requested: bool, max_speed_kph: float) -> bool:
    """A takeover is asked for while moving, and only the radar's own engaged MRCC keeps it from starting"""
    return (self.state == RadarState.STOCK and not release_requested and not self.given_up and self.stock_cruise_engaged and
            self.camera.settled and self.bus_healthy and self._moving_allowed(max_speed_kph))

  def _attempt_conditions(self, max_speed_kph: float) -> bool:
    # what must keep holding while a request is in flight
    parked = self.obs.standstill
    if self.allow_engaged:
      return self.camera.settled and self.bus_healthy and (parked or self.allow_rolling)
    return self.camera.settled and self.bus_healthy and not self.stock_cruise_engaged and (parked or self._moving_allowed(max_speed_kph))

  def _enter(self, state: RadarState) -> None:
    self.released_from_owned = state == RadarState.RESTORING and self.state == RadarState.OWNED
    self.state = state
    self.dwell_frames = 0
    if state in (RadarState.STOCK, RadarState.REQUESTING):
      # a programmingSession request starts from scratch, or none is in flight: forget the last one and its reply
      self.programming_session_requested = self.programming_acked = False
    if state == RadarState.RESTORING:
      # likewise for the defaultSession request, and the radar must prove itself back from here on
      self.default_session_requested = False
      self.restored_frames = 0
    if state == RadarState.STOCK:
      self.frames_on = False

  def _uds(self, msg: bytes, min_gap: int = UDS_PERIOD_FRAMES) -> bytes | None:
    if self.frames_since_uds < min_gap:
      return None
    self.frames_since_uds = 0
    if msg == UDS_PROGRAMMING_SESSION:
      self.programming_session_requested = True
      self.programming_session_ever_requested = True
    elif msg == UDS_DEFAULT_SESSION:
      self.default_session_requested = True
    return msg

  def _restored(self, release_requested: bool) -> None:
    # Back to broadcasting. When the caller asked for this, report it as confirmed until the caller lets go of
    # the request. Either way the radar is no longer counted as silenced, so taking it again starts over as if
    # it were the drive's first takeover
    self.release_result = ReleaseResult.CONFIRMED if release_requested else ReleaseResult.NONE
    self.silenced_once = False
    self._enter(RadarState.STOCK)

  def step(self, release_requested: bool, max_speed_kph: float = 0.) -> RadarActions:
    """One control frame. release_requested: give the radar back and keep it stock while it stands.
    max_speed_kph: below it (and in D), a takeover may also start while moving. 0 disables that"""
    uds = None
    self.dwell_frames += 1
    self.frames_since_uds = min(self.frames_since_uds + 1, UDS_PERIOD_FRAMES)
    if not release_requested and self.release_confirmed:
      self.release_result = ReleaseResult.NONE

    if self.state == RadarState.STOCK:
      if release_requested:
        if self.release_confirmed:
          pass
        elif not self.programming_session_ever_requested and self.alive and self.bus_healthy:
          # never touched: the radar only has to be heard talking
          if self.alive_streak >= RESTORE_CONFIRM_FRAMES:
            self.release_result = ReleaseResult.CONFIRMED
        else:
          self._enter(RadarState.RESTORING)
      elif not self.given_up and self.camera.settled and self.bus_healthy and (self.allow_engaged or not self.stock_cruise_engaged):
        if self.gone:
          # quiet for long on a healthy bus, e.g. still in its session from a previous process: adopt it at any speed
          self._enter(RadarState.OWNED)
        elif self.alive and self._attempt_conditions(max_speed_kph):
          self._enter(RadarState.REQUESTING)
          uds = self._uds(UDS_PROGRAMMING_SESSION)

    elif self.state == RadarState.REQUESTING:
      refused = any(r.refusal for r in self.obs.replies)
      if refused:
        self.given_up = True
        self._enter(RadarState.RESTORING)
      elif release_requested or not self._attempt_conditions(max_speed_kph):
        # undo a request that may have landed, nothing to undo otherwise
        self._enter(RadarState.RESTORING if self.programming_session_requested else RadarState.STOCK)
      elif self.programming_session_requested and not self.alive:
        self._enter(RadarState.OWNED)
      elif self.dwell_frames >= ATTEMPT_BUDGET_FRAMES:
        self.given_up = True
        self._enter(RadarState.RESTORING)
      else:
        uds = self._uds(UDS_PROGRAMMING_SESSION)

    elif self.state == RadarState.OWNED:
      if release_requested:
        self._enter(RadarState.RESTORING)
      elif self.alive:
        # the radar came back on its own: stop at once. Moving, it keeps the bus until the next stop
        if not self.obs.standstill:
          self.moving_closed = True
        self._enter(RadarState.STOCK)

    if self.state == RadarState.RESTORING:
      if self.restored_frames >= RESTORE_CONFIRM_FRAMES:
        self._restored(release_requested)
      else:
        if self.dwell_frames >= ATTEMPT_BUDGET_FRAMES:
          self.release_result = ReleaseResult.TIMED_OUT
        if not self.release_timed_out and not (self.default_session_requested and self.alive):
          # developer only (fast_release): the first request of a release doesn't wait out the tester present's period
          first = self.fast_release and self.released_from_owned and not self.default_session_requested
          uds = self._uds(UDS_DEFAULT_SESSION, UDS_MIN_GAP_FRAMES if first else UDS_PERIOD_FRAMES)

    if self.state == RadarState.OWNED:
      if self.frames_since_uds >= UDS_PERIOD_FRAMES:
        uds = self._uds(UDS_TESTER_PRESENT)
      self.frames_on = True
    elif self.state == RadarState.RESTORING:
      # keep the camera fed until the radar talks again, through bus blips once started
      if self.alive:
        self.frames_on = False
      elif (self.bus_healthy and self.programming_session_requested) or self.gone:
        self.frames_on = True
    else:
      self.frames_on = False

    if self.owned:
      self.silenced_once = True
    return RadarActions(uds=uds, frames_on=self.frames_on)

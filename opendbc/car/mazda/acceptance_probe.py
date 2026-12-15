"""Validating the PCM's CRZ_INFO counter and checksum acceptance while openpilot owns the radar (radar_takeover.py).

Once the radar is silenced openpilot is the only sender of CRZ_INFO, and the PCM's CRZ_EVENTS (its own message, so it
survives the takeover) shows what it acts on: ACCEL_REQUEST follows the ACCEL_CMD of the frames it accepts. At a stop it
does so through a rate limiter, about 0.08 m/s^2 per 20 ms, and updates every other 50 Hz row, so a command that changes
every frame never lines up with it frame for frame. CRZ_EVENTS.ACCEL_CMD is only a coarse copy of ACCEL_REQUEST.

So each burst settles on a baseline and marks one frame. Every frame sends GAP_ACCEL (0) except the frame under test,
which sends DIP_ACCEL and goes out HOLD_FRAMES times as identical copies (same counter, same payload). A rejected frame
leaves the PCM's state unchanged, so its copies meet the same state and are rejected too: ACCEL_REQUEST stays flat. An
accepted one sets the target to DIP_ACCEL for the hold, and ACCEL_REQUEST dips well past DIP_THRESH. A rate limiter
answers a one-sample pulse with at most slew * dt, which every-other-row sampling can miss; the copies stretch the pulse
so the dip is deep and seen. Every probe frame brakes or holds: none asks the car to move.

The frame under test is told by its counter relative to the frame before it:
  control   +1, valid checksum   the positive control: must be accepted, or the read is broken, not the PCM
  checksum  +1, wrong checksum   is the checksum checked
  reappear  -1 (k..k+2, then k+1)   does a stale lower counter get back in (the race's crux)
  repeat     0 (k, then k)       is the exact repeat of the last accepted counter dropped
  window    -2 (k..k+3, then k+1)   a reappearance further back: the depth of any counter memory
  skip      +2 (k..k+2, then k+4)   is a strict +1 step required

After a burst the counter resumes one past the last prefix frame, which every rule accepts if the marked frame was
rejected, so the PCM resyncs at once. On (re)entry the probe continues the counter bus 0 was carrying. Bus 2 (the camera)
is left to the caller. Developer only, off by default, stopped and owned only; the car controller forces the stop hold
while it runs. The same dip test runs live here (observe) for the onroad light and offline in mazda_acceptance_scan.py.
"""

from dataclasses import dataclass

GAP_ACCEL = 0.0        # m/s^2, the baseline: every frame but the one under test
DIP_ACCEL = -0.3       # m/s^2, the frame under test: braking, so no probe frame asks the car to move
HOLD_FRAMES = 4        # 50 Hz copies of the frame under test, 80 ms: ~0.3 m/s^2 of dip at the stop's slew, and under
                       # the 106 ms the radar's own frames have been seen to gap if the copies are all rejected
GAP_FRAMES = 25        # 0.5 s of baseline between bursts: the dip recovers and the counter resyncs
DIP_THRESH = 0.1       # m/s^2 below the baseline that counts as a dip: an accepted hold reaches ~0.25-0.3, a rejected 0
VERDICT_SAMPLES = 12   # CRZ_EVENTS samples (~240 ms) to wait for the dip before calling the frame rejected

# (name, prefix offsets, offset of the frame under test, that frame has a wrong checksum); keep the names and order in
# sync with mazda_acceptance_scan.py and the onroad light (long_indicator.py)
TESTS = (
  ("control", (0, 1, 2), 3, False),
  ("checksum", (0, 1, 2), 3, True),
  ("reappear", (0, 1, 2), 1, False),
  ("repeat", (0,), 0, False),
  ("window", (0, 1, 2, 3), 1, False),
  ("skip", (0, 1, 2), 4, False),
)


@dataclass(frozen=True)
class Send:
  counter: int          # 0..15, the CTR to put in the frame
  accel: float          # m/s^2 for ACCEL_CMD
  break_checksum: bool  # corrupt the checksum byte (bus 0 only, this frame only)
  test: str             # "gap" or a TESTS name
  marked: bool          # a copy of the frame under test


@dataclass(frozen=True)
class Verdict:
  test: str
  test_index: int       # into TESTS
  accepted: bool        # ACCEL_REQUEST dipped past DIP_THRESH
  baseline: float
  minimum: float


@dataclass
class _Pending:
  test_index: int
  baseline: float
  minimum: float
  samples: int = 0


class AcceptanceProbe:
  def __init__(self):
    self.counter = 0  # the next bus-0 counter while the probe runs
    self.idle = True  # not running: the next allowed frame continues bus 0's counter and starts with a full gap
    self.in_gap = True
    self.gap_left = GAP_FRAMES
    self.test_idx = 0
    self.steps: list[tuple[int, float, bool, bool]] = []  # (offset, accel, wrong checksum, frame under test)
    self.step_idx = 0
    self.base = 0  # the current burst's k
    self.last: Send | None = None
    self.sent = 0
    # the live dip test
    self.last_sample: float | None = None  # the latest ACCEL_REQUEST
    self.pending: _Pending | None = None
    self.verdict_count = 0
    self.last_verdict: Verdict | None = None

  @property
  def active(self) -> bool:
    return not self.in_gap

  def _start_burst(self) -> None:
    _, prefix, marked, bad = TESTS[self.test_idx]
    self.in_gap = False
    self.base = self.counter
    self.step_idx = 0
    self.steps = [(o, GAP_ACCEL, False, False) for o in prefix] + [(marked, DIP_ACCEL, bad, True)] * HOLD_FRAMES

  def _end_burst(self) -> None:
    prefix = TESTS[self.test_idx][1]
    self.counter = (self.base + prefix[-1] + 1) % 16  # one past the last frame every rule accepted
    self.in_gap = True
    self.gap_left = GAP_FRAMES
    self.test_idx = (self.test_idx + 1) % len(TESTS)

  def _record(self, send: Send) -> Send:
    self.last = send
    self.sent += 1
    return send

  def update(self, enabled: bool, allowed: bool, frame: int, bus_counter: int = 0) -> Send | None:
    """One CRZ_INFO cycle (50 Hz). allowed: openpilot owns the radar, is engaged, the car is stopped and the gas is up.
    bus_counter: the counter bus 0 would carry next, continued on (re)entry. Returns the bus-0 frame to send in place
    of the normal one, or None to send the normal frame."""
    if not (enabled and allowed):
      self.pending = None
      if self.active:
        self.test_idx = (self.test_idx + 1) % len(TESTS)  # cut short: on to the next test
      self.in_gap = True
      self.idle = True
      return None

    if self.idle:
      self.idle = False
      self.counter = bus_counter % 16
      self.in_gap = True
      self.gap_left = GAP_FRAMES

    if self.in_gap:
      send = Send(self.counter, GAP_ACCEL, False, "gap", False)
      self.counter = (self.counter + 1) % 16
      self.gap_left -= 1
      if self.gap_left == 0:
        self._start_burst()
      return self._record(send)

    offset, accel, bad, marked = self.steps[self.step_idx]
    if marked and not self.steps[self.step_idx - 1][3]:
      self._arm()  # the first copy of the frame under test
    send = Send((self.base + offset) % 16, accel, bad, TESTS[self.test_idx][0], marked)
    self.step_idx += 1
    if self.step_idx == len(self.steps):
      self._end_burst()
    return self._record(send)

  # ***** the live dip test *****

  def _arm(self) -> None:
    if self.last_sample is not None:
      self.pending = _Pending(self.test_idx, self.last_sample, self.last_sample)

  def observe(self, samples: list[float]) -> Verdict | None:
    """Every control frame: the ACCEL_REQUEST samples received since the last call. Returns a verdict when the frame
    under test has dipped (accepted) or stayed flat for VERDICT_SAMPLES (rejected)."""
    verdict = None
    for s in samples:
      p = self.pending
      if p is not None:
        p.samples += 1
        p.minimum = min(p.minimum, s)
        if p.minimum <= p.baseline - DIP_THRESH:
          verdict = self._decide(True)
        elif p.samples >= VERDICT_SAMPLES:
          verdict = self._decide(False)
      self.last_sample = s
    return verdict

  def _decide(self, accepted: bool) -> Verdict:
    p = self.pending
    self.pending = None
    self.verdict_count += 1
    self.last_verdict = Verdict(TESTS[p.test_index][0], p.test_index, accepted, p.baseline, p.minimum)
    return self.last_verdict

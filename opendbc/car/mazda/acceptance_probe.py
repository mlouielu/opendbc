"""Probing how the PCM accepts CRZ_INFO while openpilot owns the radar (radar_takeover.py), to build a twin of its check.

Once the radar is silenced openpilot is the only sender of CRZ_INFO, and the PCM's CRZ_EVENTS (its own message, so it
survives the takeover) shows what it acts on: ACCEL_REQUEST follows the ACCEL_CMD of the frames it accepts. At a stop it
does so through a rate limiter, about 0.08 m/s^2 per 20 ms, published every other 50 Hz row. CRZ_EVENTS.ACCEL_CMD is only
a coarse copy of ACCEL_REQUEST. So every test rests on a baseline (GAP_ACCEL) and gives the frames whose fate it asks
about the braking value DIP_ACCEL, held for 80 ms: ACCEL_REQUEST dips ~0.25 below its baseline if the PCM ended up acting
on a dip frame, and stays flat otherwise. Every frame holds or brakes; none asks the car to move.

The first stopped drive (marked-frame probe, 2026-12-15) found: accept iff the checksum is right and the counter differs
from the last accepted one, for steps -2..+2. This version asks the two things a twin of the check still needs:
  step+d   the full sweep: the frame under test is L+d for every d in 0..15 (step+1 is the positive control, step+0 the
           repeat, step-1 = L+15 and so on), held as HOLD_COPIES identical copies, so a rejected frame's copies meet the
           same state and are rejected too
  checksum step+1 with a wrong checksum
  pairs    two frames in one control frame (sent back to back) or 10 ms apart, one dip and one baseline, the same counter
           or the next two. Whether the PCM checks every frame as it arrives or samples one per cycle (first or latest)
           decides which pairs dip, see mazda_pcm_twin.py. The pair is held by copies of its second counter carrying its
           first frame's accel, which each candidate behavior drops or answers as it answered the pair
L is the counter of the tag: the last gap frame before each test, which sends -(index + 1) * TAG_STEP so the scorer
(mazda_acceptance_scan.py) knows the test exactly. A tag of at most -0.03 m/s^2 is lost in the baseline.

The probe runs every control frame (100 Hz) and owns bus 0's CRZ_INFO while it runs; bus 2 (the camera) is left to the
caller. After a test the counter resumes at the first value that is neither L nor any counter the test sent, which every
rule accepts whichever frame was last accepted, so the PCM resyncs at once. On (re)entry the probe continues the counter
bus 0 was carrying. Developer only, off by default, stopped and owned only; the car controller forces the stop hold
while it runs. observe() judges each test live (dip or flat) for the onroad light.
"""

from dataclasses import dataclass

GAP_ACCEL = 0.0      # m/s^2, the baseline
DIP_ACCEL = -0.3     # m/s^2, the value whose arrival the test reads: braking, so no probe frame asks the car to move
TAG_STEP = 1 / 1024  # m/s^2, one ACCEL_CMD bit: the tag before test i sends -(i + 1) * TAG_STEP
HOLD_COPIES = 4      # frames under test (or hold frames) at 50 Hz, 80 ms: ~0.3 m/s^2 of dip at the stop's slew, and
                     # under the 106 ms the radar's own frames have been seen to gap if all are rejected
GAP_FRAMES = 16      # 0.32 s of baseline at 50 Hz before each test: a dip recovers in ~80 ms. 16, not 15, so the tag
                     # counter L drifts from test to test and round to round instead of repeating: every test meets
                     # every absolute counter, wrap from 15 to 0 included
DIP_THRESH = 0.1     # m/s^2 below the baseline that counts as a dip
VERDICT_SAMPLES = 12  # CRZ_EVENTS samples (~240 ms) after a test starts to wait for the dip

# a frame in a test: (counter offset from L, accel, wrong checksum); a slot is the frames of one control frame, in order
Spec = tuple[int, float, bool]
Slot = tuple[Spec, ...]


def _single(d: int, bad: bool = False) -> tuple[Slot, ...]:
  """The frame under test L+d, held as HOLD_COPIES identical copies at 50 Hz"""
  frame = ((d % 16, DIP_ACCEL, bad),)
  slots: list[Slot] = [frame]
  for _ in range(HOLD_COPIES - 1):
    slots += [(), frame]
  return tuple(slots)


def _pair(first: tuple[int, float], second: tuple[int, float], spaced: bool) -> tuple[Slot, ...]:
  """Two frames (offset, accel) in one control frame, or 10 ms apart, then held by copies of the second's counter
  carrying the first's accel at 50 Hz"""
  a, b = (first[0], first[1], False), (second[0], second[1], False)
  hold = ((second[0], first[1], False),)
  slots: list[Slot] = [(a,), (b,)] if spaced else [(a, b)]
  for _ in range(HOLD_COPIES - 1):
    slots += [(), hold]
  return tuple(slots)


def _step_name(d: int) -> str:
  return f"step{d - 16 if d > 8 else d:+d}"


_D, _B = DIP_ACCEL, GAP_ACCEL
# keep the names stable: the scorer and the twin key their tables on them
TESTS: tuple[tuple[str, tuple[Slot, ...]], ...] = (
  ("step+1", _single(1)),  # the positive control: must dip, or the read is broken
  ("same dip1st", _pair((1, _D), (1, _B), False)),
  ("same dip2nd", _pair((1, _B), (1, _D), False)),
  ("diff dip1st", _pair((1, _D), (2, _B), False)),
  ("diff dip2nd", _pair((1, _B), (2, _D), False)),
  ("same dip1st 10ms", _pair((1, _D), (1, _B), True)),
  ("same dip2nd 10ms", _pair((1, _B), (1, _D), True)),
  ("diff dip1st 10ms", _pair((1, _D), (2, _B), True)),
  ("diff dip2nd 10ms", _pair((1, _B), (2, _D), True)),
  ("checksum", _single(1, bad=True)),
  *((_step_name(d), _single(d)) for d in (0, *range(2, 16))),
)
TEST_NAMES = tuple(name for name, _ in TESTS)


def tag_accel(index: int) -> float:
  return -(index + 1) * TAG_STEP


@dataclass(frozen=True)
class Send:
  counter: int          # 0..15, the CTR to put in the frame
  accel: float          # m/s^2 for ACCEL_CMD
  break_checksum: bool  # corrupt the checksum byte (bus 0 only, this frame only)
  test: str             # the test this frame belongs to (the gap and its tag belong to the test they lead into)
  role: str             # "gap", "tag" or "test"


@dataclass(frozen=True)
class Verdict:
  test: str
  test_index: int
  dipped: bool          # ACCEL_REQUEST dipped past DIP_THRESH within VERDICT_SAMPLES of the test's first frame
  baseline: float
  minimum: float


@dataclass
class _Pending:
  test_index: int
  baseline: float
  minimum: float
  samples: int = 0


def resume_counter(last: int, test_counters: set[int]) -> int:
  """The first counter after L that is neither L nor one the test sent: accepted whichever was accepted last"""
  for step in range(1, 17):
    c = (last + step) % 16
    if c != last and c not in test_counters:
      return c
  raise ValueError("no free counter")  # a test can't use all 16


class AcceptanceProbe:
  def __init__(self):
    self.counter = 0  # the first counter of the next gap
    self.idle = True  # not running: the next allowed frame continues bus 0's counter and starts a fresh gap
    self.test_idx = 0
    self.slots: list[tuple[str, tuple[tuple[int, float, bool], ...]]] = []  # (role, absolute frames) left in the segment
    self.in_test = False
    self.last: Send | None = None
    self.sent = 0
    # the live dip test
    self.last_sample: float | None = None  # the latest ACCEL_REQUEST
    self.pending: _Pending | None = None
    self.verdict_count = 0
    self.last_verdict: Verdict | None = None

  @property
  def active(self) -> bool:
    return self.in_test

  def _build_segment(self) -> None:
    """The gap with its tag, then the current test, as absolute frames per control frame"""
    slots: list[tuple[str, tuple[tuple[int, float, bool], ...]]] = []
    c = self.counter
    for i in range(GAP_FRAMES):
      tag = i == GAP_FRAMES - 1
      slots.append(("tag" if tag else "gap", ((c, tag_accel(self.test_idx) if tag else GAP_ACCEL, False),)))
      slots.append(("gap", ()))
      if not tag:
        c = (c + 1) % 16
    last = c  # L: the tag's counter
    counters = set()
    for slot in TESTS[self.test_idx][1]:
      frames = tuple(((last + off) % 16, accel, bad) for off, accel, bad in slot)
      counters.update(f[0] for f in frames)
      slots.append(("test", frames))
    self.counter = resume_counter(last, counters)
    if self.test_idx == len(TESTS) - 1:
      # once a round, step one counter further, so each test's L walks through all 16 values, not every other one
      self.counter = resume_counter(self.counter, counters | {last}) if (self.counter + 1) % 16 in counters | {last} \
        else (self.counter + 1) % 16
    self.slots = slots

  def update(self, enabled: bool, allowed: bool, frame: int, bus_counter: int = 0) -> list[Send] | None:
    """One control frame (100 Hz). allowed: openpilot owns the radar, is engaged, the car is stopped and the gas is up.
    bus_counter: the counter bus 0 would carry next, continued on (re)entry. Returns the frames to send on bus 0 this
    control frame (possibly none) while the probe runs, or None when it doesn't and bus 0 carries the normal frame."""
    if not (enabled and allowed):
      self.pending = None
      if self.in_test:
        self.test_idx = (self.test_idx + 1) % len(TESTS)  # cut short: on to the next test
      self.in_test = False
      self.idle = True
      self.slots = []
      return None

    if self.idle:
      self.idle = False
      self.counter = bus_counter % 16
      self.slots = []
    if not self.slots:
      self._build_segment()

    role, frames = self.slots.pop(0)
    name = TESTS[self.test_idx][0]
    if role == "test" and not self.in_test:
      self.in_test = True
      self._arm()
    sends = [self._record(Send(c, a, bad, name, role)) for c, a, bad in frames]
    if role == "test" and not self.slots:
      self.in_test = False
      self.test_idx = (self.test_idx + 1) % len(TESTS)
    return sends

  def _record(self, send: Send) -> Send:
    self.last = send
    self.sent += 1
    return send

  # ***** the live dip test *****

  def _arm(self) -> None:
    if self.last_sample is not None:
      self.pending = _Pending(self.test_idx, self.last_sample, self.last_sample)

  def observe(self, samples: list[float]) -> Verdict | None:
    """Every control frame: the ACCEL_REQUEST samples received since the last call. Returns a verdict when the test
    has dipped, or stayed flat for VERDICT_SAMPLES"""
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

  def _decide(self, dipped: bool) -> Verdict:
    p = self.pending
    self.pending = None
    self.verdict_count += 1
    self.last_verdict = Verdict(TESTS[p.test_index][0], p.test_index, dipped, p.baseline, p.minimum)
    return self.last_verdict

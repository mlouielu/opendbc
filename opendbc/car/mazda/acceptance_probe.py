"""Validating the PCM's CRZ_INFO counter and checksum acceptance while openpilot owns the radar (radar_takeover.py).

The counter race (radar_probe.py) can only probe the rule while the stock radar is still driving, so its echo is
confounded by the radar's own frame on the bus. Once the radar is silenced and openpilot owns CRZ_INFO, openpilot is
the sole sender, so the PCM's CRZ_EVENTS (sent by the PCM, so it survives the takeover) is an unconfounded readback:
ACCEL_REQUEST, the accel the PCM forwarded to the DSC, follows the ACCEL_CMD of the frame the PCM accepted, one
50 Hz cycle (20 ms) later. Each burst below gives every frame a distinct ACCEL_CMD (a gentle braking staircase, never
the gap value), so the echo shows exactly which sent frame the PCM latched.

This harness owns the bus-0 CRZ_INFO counter and ACCEL_CMD while it runs. Bus 2 (the camera) is left untouched by the
caller and keeps a clean monotonic frame, so a malformed counter or a wrong checksum never reaches the camera. Each
burst is preceded by a GAP of clean monotonic frames so the PCM's last-accepted counter is well defined before it, and
a burst stops at once if ownership or standstill is lost. Developer only, off by default, stationary only; it is scored
offline from the route's raw CAN with mazda_acceptance_scan.py.

TESTS, run in turn:
  waveform          clean monotonic counter, the accel staircase: acceptance and actuation of a clean owned stream
  checksum          monotonic counter, two frames in the middle with a deliberately wrong checksum: is the sum gated
  counter_reappear  k, k+1, k+2, k+1, k+3: does a stale lower counter get back in after a higher one (the race's crux)
  counter_repeat    k, k: the pure repeat of the last accepted counter
  counter_window    k, k+1, k+2, k+3, k+1: the reappearance three frames back, for the depth of any counter memory
"""

from dataclasses import dataclass

GAP_ACCEL = 0.0    # m/s^2, the clean frames between bursts; bursts never use it, so a burst is a non-zero run in the log
ACCEL_RUNG = -0.1  # m/s^2 per staircase rung: distinct, gentle braking, well above the echo's ~0.001 resolution
GAP_FRAMES = 50    # 1 s of clean monotonic CRZ_INFO (50 Hz) before each burst, for the PCM to resync its counter

# each step: (counter offset from the burst's base k, accel rung index, deliberately wrong checksum)
TESTS = (
  ("waveform", tuple((i, i, False) for i in range(8))),
  ("checksum", ((0, 0, False), (1, 1, True), (2, 2, True), (3, 3, False), (4, 4, False))),
  ("counter_reappear", ((0, 0, False), (1, 1, False), (2, 2, False), (1, 3, False), (3, 4, False))),
  ("counter_repeat", ((0, 0, False), (0, 1, False))),
  ("counter_window", ((0, 0, False), (1, 1, False), (2, 2, False), (3, 3, False), (1, 4, False))),
)


def rung_accel(rung: int) -> float:
  return round((rung + 1) * ACCEL_RUNG, 4)  # -0.1, -0.2, ...; never GAP_ACCEL


@dataclass(frozen=True)
class Send:
  counter: int          # 0..15, the CTR to put in the frame
  accel: float          # m/s^2 for ACCEL_CMD
  break_checksum: bool  # corrupt the checksum byte (bus 0 only, this frame only)
  test: str             # "gap" or a TESTS name
  offset: int           # counter offset from the burst base, -1 in a gap
  step: int             # index within the burst, -1 in a gap


class AcceptanceProbe:
  def __init__(self):
    self.counter = 0  # the next bus-0 counter to send
    self.in_gap = True
    self.gap_left = GAP_FRAMES
    self.test_idx = 0
    self.step_idx = 0
    self.base = 0  # the current burst's k
    self.last: Send | None = None
    self.sent = 0

  @property
  def active(self) -> bool:
    return not self.in_gap

  def _advance_test(self) -> None:
    self.in_gap = True
    self.gap_left = GAP_FRAMES
    self.step_idx = 0
    self.test_idx = (self.test_idx + 1) % len(TESTS)

  def _record(self, send: Send) -> Send:
    self.last = send
    self.sent += 1
    return send

  def update(self, enabled: bool, allowed: bool, frame: int) -> Send | None:
    """One CRZ_INFO cycle (50 Hz). allowed: openpilot owns the radar, is engaged and the car is stopped.
    Returns the bus-0 frame to send in place of the normal one, or None to send the normal monotonic frame."""
    if not (enabled and allowed):
      if self.active:
        self._advance_test()  # cut short: resync with a full gap before the next test
      return None

    if self.in_gap:
      send = Send(self.counter, GAP_ACCEL, False, "gap", -1, -1)
      self.counter = (self.counter + 1) % 16
      self.gap_left -= 1
      if self.gap_left == 0:
        self.in_gap = False
        self.base = self.counter  # the burst starts from the next counter after the gap
      return self._record(send)

    name, steps = TESTS[self.test_idx]
    offset, rung, bad = steps[self.step_idx]
    send = Send((self.base + offset) % 16, rung_accel(rung), bad, name, offset, self.step_idx)
    self.step_idx += 1
    if self.step_idx == len(steps):
      # resume monotonic from one past the burst's highest counter, so the next gap stays clean
      self.counter = (self.base + max(o for o, _, _ in steps) + 1) % 16
      self._advance_test()
    return self._record(send)

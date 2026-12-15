import unittest

from opendbc.car.mazda.acceptance_probe import (
  DIP_ACCEL,
  DIP_THRESH,
  GAP_ACCEL,
  GAP_FRAMES,
  HOLD_FRAMES,
  TESTS,
  VERDICT_SAMPLES,
  AcceptanceProbe,
  Send,
)

BASELINE = 0.001  # what ACCEL_REQUEST settles on under GAP_ACCEL (the first stopped drive)


def run(probe: AcceptanceProbe, n: int, enabled: bool = True, allowed: bool = True, bus_counter: int = 0) -> list[Send | None]:
  return [probe.update(enabled, allowed, f, bus_counter) for f in range(n)]


def burst_len(i: int) -> int:
  return len(TESTS[i][1]) + HOLD_FRAMES


def until_test(probe: AcceptanceProbe, index: int) -> list[Send]:
  """Run the probe through the tests before `index` and the gap ahead of it; returns every frame sent"""
  n = sum(GAP_FRAMES + burst_len(i) for i in range(index)) + GAP_FRAMES
  return [s for s in run(probe, n) if s is not None]


class TestAcceptanceProbe(unittest.TestCase):
  def test_gap_continues_bus_counter(self):
    out = run(AcceptanceProbe(), GAP_FRAMES, bus_counter=9)
    self.assertEqual([(9 + i) % 16 for i in range(GAP_FRAMES)], [s.counter for s in out])
    self.assertTrue(all(s.test == "gap" and s.accel == GAP_ACCEL and not s.break_checksum and not s.marked for s in out))

  def test_each_burst_settles_then_holds_the_frame_under_test(self):
    probe = AcceptanceProbe()
    sent = [s for s in run(probe, sum(GAP_FRAMES + burst_len(i) for i in range(len(TESTS)))) if s is not None]
    for name, prefix, marked, bad in TESTS:
      burst = [s for s in sent if s.test == name]
      self.assertEqual(len(prefix) + HOLD_FRAMES, len(burst), name)
      base = burst[0].counter
      # the prefix continues the counter at the baseline
      for s, o in zip(burst[:len(prefix)], prefix, strict=True):
        self.assertEqual(((base + o) % 16, GAP_ACCEL, False, False), (s.counter, s.accel, s.break_checksum, s.marked))
      # then identical copies of the frame under test, a braking dip
      for s in burst[len(prefix):]:
        self.assertEqual(((base + marked) % 16, DIP_ACCEL, bad, True), (s.counter, s.accel, s.break_checksum, s.marked))

  def test_frame_under_test_relative_to_the_frame_before(self):
    # what the offline scorer classifies by
    expected = {"control": 1, "checksum": 1, "reappear": 15, "repeat": 0, "window": 14, "skip": 2}
    for name, prefix, marked, _ in TESTS:
      self.assertEqual(expected[name], (marked - prefix[-1]) % 16, name)

  def test_no_probe_frame_asks_the_car_to_move(self):
    sent = [s for s in run(AcceptanceProbe(), 2000) if s is not None]
    self.assertTrue(all(s.accel <= 0. for s in sent))

  def test_resumes_one_past_the_last_prefix_frame(self):
    probe = AcceptanceProbe()
    sent = until_test(probe, 1)  # through the control burst and the gap after it
    control = [s for s in sent if s.test == "control"]
    after = [s for s in sent if s.test == "gap"][GAP_FRAMES:]
    prefix = TESTS[0][1]
    self.assertEqual((control[0].counter + prefix[-1] + 1) % 16, after[0].counter)

  def test_cut_short_moves_on_and_reenters_on_the_bus_counter(self):
    probe = AcceptanceProbe()
    run(probe, GAP_FRAMES + 2)  # into the control burst
    self.assertTrue(probe.active)
    self.assertIsNone(probe.update(True, False, 0, 0))
    self.assertFalse(probe.active)
    out = run(probe, GAP_FRAMES + burst_len(1), bus_counter=5)
    self.assertEqual(5, out[0].counter)  # continues what bus 0 was carrying
    self.assertEqual("checksum", [s for s in out if s.test != "gap"][0].test)

  def test_nothing_unless_enabled_and_allowed(self):
    self.assertTrue(all(s is None for s in run(AcceptanceProbe(), 500, enabled=False)))
    self.assertTrue(all(s is None for s in run(AcceptanceProbe(), 500, allowed=False)))


class TestLiveDip(unittest.TestCase):
  def armed(self, index: int = 0) -> AcceptanceProbe:
    """A probe that has just sent the first copy of test `index`'s frame under test, on a settled baseline"""
    probe = AcceptanceProbe()
    until_test(probe, index)
    probe.observe([BASELINE])
    for _ in range(len(TESTS[index][1]) + 1):  # the prefix, then the first copy
      probe.update(True, True, 0)
    self.assertIsNotNone(probe.pending)
    return probe

  def test_a_dip_is_accepted(self):
    probe = self.armed(0)
    self.assertIsNone(probe.observe([BASELINE, BASELINE]))  # the echo's lag
    verdict = probe.observe([BASELINE - 0.08, BASELINE - 0.16])
    self.assertTrue(verdict.accepted)
    self.assertEqual(("control", 0), (verdict.test, verdict.test_index))
    self.assertEqual(1, probe.verdict_count)
    self.assertIsNone(probe.pending)

  def test_flat_is_rejected_after_the_window(self):
    probe = self.armed(3)  # repeat
    verdict = None
    for _ in range(VERDICT_SAMPLES):
      self.assertIsNone(verdict)
      verdict = probe.observe([BASELINE - DIP_THRESH / 2])  # noise short of a dip
    self.assertFalse(verdict.accepted)
    self.assertEqual("repeat", verdict.test)

  def test_cut_short_drops_the_pending_frame(self):
    probe = self.armed(0)
    probe.update(True, False, 0)
    self.assertIsNone(probe.observe([BASELINE - 0.3]))
    self.assertEqual(0, probe.verdict_count)

  def test_no_baseline_no_verdict(self):
    probe = AcceptanceProbe()
    until_test(probe, 0)
    for _ in range(len(TESTS[0][1]) + 1):
      probe.update(True, True, 0)
    self.assertIsNone(probe.pending)  # never saw ACCEL_REQUEST: nothing to compare against


if __name__ == "__main__":
  unittest.main()

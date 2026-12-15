import unittest

from opendbc.car.mazda.acceptance_probe import GAP_ACCEL, GAP_FRAMES, TESTS, AcceptanceProbe, Send, rung_accel


def run(probe: AcceptanceProbe, n: int, enabled: bool = True, allowed: bool = True, start: int = 0) -> list[Send | None]:
  return [probe.update(enabled, allowed, f) for f in range(start, start + n)]


def gap_and(burst_len: int) -> int:
  return GAP_FRAMES + burst_len


class TestAcceptanceProbe(unittest.TestCase):
  def test_gap_is_clean_monotonic(self):
    probe = AcceptanceProbe()
    out = run(probe, GAP_FRAMES)
    self.assertTrue(all(s is not None and s.test == "gap" for s in out))
    # counters increment by one, mod 16, and never break the checksum or leave GAP_ACCEL
    counters = [s.counter for s in out]
    self.assertEqual([(counters[0] + i) % 16 for i in range(GAP_FRAMES)], counters)
    self.assertTrue(all(s.accel == GAP_ACCEL and not s.break_checksum for s in out))

  def test_first_burst_is_the_waveform_after_the_gap(self):
    name, steps = TESTS[0]
    self.assertEqual("waveform", name)
    probe = AcceptanceProbe()
    out = run(probe, gap_and(len(steps)))
    base = out[GAP_FRAMES - 1].counter + 1  # the counter right after the gap
    burst = out[GAP_FRAMES:]
    for send, (offset, rung, bad) in zip(burst, steps, strict=True):
      self.assertEqual(name, send.test)
      self.assertEqual((base + offset) % 16, send.counter)
      self.assertEqual(rung_accel(rung), send.accel)
      self.assertEqual(bad, send.break_checksum)

  def test_every_burst_frame_has_a_distinct_accel(self):
    # the echo can only name the accepted frame if each carries a different ACCEL_CMD
    for _name, steps in TESTS:
      accels = [rung_accel(rung) for _off, rung, _bad in steps]
      self.assertEqual(len(accels), len(set(accels)))
      self.assertNotIn(GAP_ACCEL, accels)

  def test_checksum_burst_breaks_only_the_middle_two(self):
    idx = next(i for i, (n, _s) in enumerate(TESTS) if n == "checksum")
    steps_before = sum(len(TESTS[i][1]) for i in range(idx))
    probe = AcceptanceProbe()
    out = [s for s in run(probe, (idx + 1) * GAP_FRAMES + steps_before + 5) if s is not None]
    burst = [s for s in out if s.test == "checksum"]
    self.assertEqual([False, True, True, False, False], [s.break_checksum for s in burst])

  def test_counter_reappear_sends_the_proposed_sequence(self):
    idx = next(i for i, (n, _s) in enumerate(TESTS) if n == "counter_reappear")
    probe = AcceptanceProbe()
    total = (idx + 1) * GAP_FRAMES + sum(len(TESTS[i][1]) for i in range(idx + 1))
    out = [s for s in run(probe, total) if s is not None]
    burst = [s for s in out if s.test == "counter_reappear"]
    base = burst[0].counter
    self.assertEqual([(base + o) % 16 for o in (0, 1, 2, 1, 3)], [s.counter for s in burst])

  def test_counter_stays_in_range(self):
    probe = AcceptanceProbe()
    for f in range(10000):
      s = probe.update(True, True, f)
      self.assertTrue(s is None or 0 <= s.counter <= 15)

  def test_resumes_monotonic_after_a_burst(self):
    _name, steps = TESTS[0]
    probe = AcceptanceProbe()
    out = run(probe, gap_and(len(steps)) + 3)
    burst = out[GAP_FRAMES:GAP_FRAMES + len(steps)]
    after = [s for s in out[GAP_FRAMES + len(steps):] if s is not None]
    # the next gap begins one past the burst's highest counter, then keeps incrementing
    base = burst[0].counter
    top = (base + max(o for o, _r, _b in steps)) % 16
    self.assertEqual((top + 1) % 16, after[0].counter)
    self.assertEqual("gap", after[0].test)
    self.assertEqual((after[0].counter + 1) % 16, after[1].counter)

  def test_cut_short_moves_to_the_next_test(self):
    probe = AcceptanceProbe()
    run(probe, GAP_FRAMES + 2)  # into the first burst
    self.assertTrue(probe.active)
    self.assertIsNone(probe.update(True, False, 0))  # standstill lost
    self.assertFalse(probe.active)
    # the next allowed run gives a fresh gap then the SECOND test, not the first again
    out = [s for s in run(probe, gap_and(len(TESTS[1][1]))) if s is not None]
    burst = [s for s in out if s.test != "gap"]
    self.assertEqual(TESTS[1][0], burst[0].test)

  def test_nothing_unless_enabled_and_allowed(self):
    self.assertTrue(all(s is None for s in run(AcceptanceProbe(), 500, enabled=False)))
    self.assertTrue(all(s is None for s in run(AcceptanceProbe(), 500, allowed=False)))

  def test_cycles_through_all_tests(self):
    probe = AcceptanceProbe()
    total = len(TESTS) * GAP_FRAMES + sum(len(s) for _n, s in TESTS) + GAP_FRAMES
    seen = {s.test for s in run(probe, total) if s is not None}
    self.assertEqual({"gap", *(n for n, _s in TESTS)}, seen)


if __name__ == "__main__":
  unittest.main()

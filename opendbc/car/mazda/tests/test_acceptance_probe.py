import unittest

from opendbc.car.mazda.acceptance_probe import (
  DIP_ACCEL,
  DIP_THRESH,
  GAP_ACCEL,
  GAP_FRAMES,
  HOLD_COPIES,
  TAG_STEP,
  TEST_NAMES,
  TESTS,
  VERDICT_SAMPLES,
  AcceptanceProbe,
  resume_counter,
  tag_accel,
)

BASELINE = 0.001  # what ACCEL_REQUEST settles on under GAP_ACCEL (the first stopped drive)


def step(probe: AcceptanceProbe, bus_counter: int = 5):
  """One control frame: (the role of the slot sent, its frames)"""
  role = probe.slots[0][0] if probe.slots else "gap"
  return role, probe.update(True, True, 0, bus_counter)


def segments(probe: AcceptanceProbe, n: int, bus_counter: int = 5) -> list[tuple[str, int, list, int]]:
  """Run n tests: (name, L, the test's slots as lists of Sends, the first gap counter after it)"""
  out, cur = [], None
  while len(out) < n:
    role, sends = step(probe, bus_counter)
    if role == "tag":
      cur = [sends[0].test, sends[0].counter, [], None]
    elif role == "test":
      cur[2].append(sends)
    elif cur is not None and cur[2] and sends:
      cur[3] = sends[0].counter
      out.append(tuple(cur))
      cur = None
  return out


class TestSchedule(unittest.TestCase):
  def test_the_tests(self):
    self.assertEqual(25, len(TESTS))
    self.assertEqual("step+1", TEST_NAMES[0])  # the positive control first
    self.assertEqual(len(TEST_NAMES), len(set(TEST_NAMES)))
    steps = {f"step{d:+d}" for d in range(-7, 9)}
    self.assertTrue(steps <= set(TEST_NAMES))

  def test_gap_then_tag_then_test(self):
    probe = AcceptanceProbe()
    sent = [step(probe, bus_counter=5) for _ in range(2 * GAP_FRAMES + 1)]
    gap = [s for _, sends in sent[:2 * GAP_FRAMES] for s in sends]
    self.assertEqual(GAP_FRAMES, len(gap))  # 50 Hz: every other control frame
    self.assertTrue(all(sends == [] for _, sends in sent[1:2 * GAP_FRAMES:2]))
    self.assertEqual([(5 + i) % 16 for i in range(GAP_FRAMES)], [s.counter for s in gap])  # continues bus 0
    self.assertTrue(all(s.accel == GAP_ACCEL and s.role == "gap" for s in gap[:-1]))
    tag = gap[-1]
    self.assertEqual(("tag", tag_accel(0)), (tag.role, tag.accel))
    self.assertEqual("test", sent[-1][0])  # the test starts 20 ms after the tag

  def test_every_test_follows_its_spec(self):
    probe = AcceptanceProbe()
    for name, last, slots, _ in segments(probe, len(TESTS)):
      spec = dict(TESTS)[name]
      self.assertEqual(len(spec), len(slots), name)
      for got, want in zip(slots, spec, strict=True):
        self.assertEqual([((last + o) % 16, a, b) for o, a, b in want], [(s.counter, s.accel, s.break_checksum) for s in got],
                         name)

  def test_tags_name_their_test(self):
    probe = AcceptanceProbe()
    seen = []
    for _ in range(3 * len(TESTS) * (2 * GAP_FRAMES + 10)):
      for s in step(probe)[1]:
        if s.role == "tag":
          seen.append((s.test, round(-s.accel / TAG_STEP) - 1))
    self.assertTrue(all(TEST_NAMES[i] == name for name, i in seen))

  def test_pairs(self):
    probe = AcceptanceProbe()
    got = {name: (last, slots) for name, last, slots, _ in segments(probe, len(TESTS))}
    last, slots = got["same dip1st"]
    self.assertEqual([((last + 1) % 16, DIP_ACCEL), ((last + 1) % 16, GAP_ACCEL)], [(s.counter, s.accel) for s in slots[0]])
    self.assertTrue(all(s.counter == (last + 1) % 16 and s.accel == DIP_ACCEL for sl in slots[1:] for s in sl))  # held
    last, slots = got["diff dip2nd 10ms"]
    self.assertEqual([[((last + 1) % 16, GAP_ACCEL)], [((last + 2) % 16, DIP_ACCEL)]],
                     [[(s.counter, s.accel) for s in sl] for sl in slots[:2]])
    self.assertEqual(HOLD_COPIES - 1, sum(len(sl) for sl in slots[2:]))

  def test_no_frame_asks_the_car_to_move(self):
    probe = AcceptanceProbe()
    for _ in range(5000):
      for s in step(probe)[1]:
        self.assertLessEqual(s.accel, 0.)
        if s.role == "tag":
          self.assertGreaterEqual(s.accel, -0.03)

  def test_the_next_gap_resumes_on_a_free_counter(self):
    probe = AcceptanceProbe()
    for name, last, slots, resumed in segments(probe, 2 * len(TESTS)):
      used = {s.counter for sl in slots for s in sl} | {last}
      self.assertNotIn(resumed, used, name)

  def test_each_test_meets_every_counter(self):
    probe = AcceptanceProbe()
    seen: dict[str, set[int]] = {}
    for name, last, _, _ in segments(probe, 32 * len(TESTS)):
      seen.setdefault(name, set()).add(last)
    self.assertTrue(all(len(v) == 16 for v in seen.values()), {k: len(v) for k, v in seen.items()})

  def test_resume_counter(self):
    for last in range(16):
      for used in ({(last + 1) % 16}, {(last + 1) % 16, (last + 2) % 16}, set()):
        c = resume_counter(last, used)
        self.assertNotEqual(last, c)
        self.assertNotIn(c, used)


class TestRunning(unittest.TestCase):
  def test_nothing_unless_enabled_and_allowed(self):
    probe = AcceptanceProbe()
    self.assertTrue(all(probe.update(False, True, 0) is None for _ in range(300)))
    self.assertTrue(all(probe.update(True, False, 0) is None for _ in range(300)))

  def test_cut_short_moves_on_and_reenters_on_the_bus_counter(self):
    probe = AcceptanceProbe()
    for _ in range(2 * GAP_FRAMES + 2):  # into the first test
      step(probe)
    self.assertTrue(probe.active)
    self.assertIsNone(probe.update(True, False, 0))
    self.assertFalse(probe.active)
    role, sends = step(probe, bus_counter=11)
    self.assertEqual(("gap", 11), (role, sends[0].counter))  # a fresh gap, continuing bus 0
    name, *_ = segments(probe, 1, bus_counter=11)[0]
    self.assertEqual(TEST_NAMES[1], name)  # on to the next test


class TestLiveDip(unittest.TestCase):
  def armed(self, index: int = 0) -> AcceptanceProbe:
    """A probe whose test `index` has just sent its first slot, on a settled baseline"""
    probe = AcceptanceProbe()
    if index:
      segments(probe, index)
    probe.observe([BASELINE])
    while not probe.active:
      step(probe)
    self.assertIsNotNone(probe.pending)
    return probe

  def test_a_dip(self):
    probe = self.armed(0)
    self.assertIsNone(probe.observe([BASELINE, BASELINE]))  # the echo's lag
    verdict = probe.observe([BASELINE - 0.08, BASELINE - 0.16])
    self.assertTrue(verdict.dipped)
    self.assertEqual(("step+1", 0), (verdict.test, verdict.test_index))
    self.assertEqual(1, probe.verdict_count)

  def test_flat_after_the_window(self):
    probe = self.armed(TEST_NAMES.index("step+0"))
    verdict = None
    for _ in range(VERDICT_SAMPLES):
      self.assertIsNone(verdict)
      verdict = probe.observe([BASELINE - DIP_THRESH / 2])
    self.assertFalse(verdict.dipped)
    self.assertEqual("step+0", verdict.test)

  def test_cut_short_drops_the_pending_test(self):
    probe = self.armed(0)
    probe.update(True, False, 0)
    self.assertIsNone(probe.observe([BASELINE - 0.3]))
    self.assertEqual(0, probe.verdict_count)

  def test_no_baseline_no_verdict(self):
    probe = AcceptanceProbe()
    while not probe.active:
      step(probe)
    self.assertIsNone(probe.pending)


if __name__ == "__main__":
  unittest.main()

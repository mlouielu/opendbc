import unittest

from opendbc.car.mazda.longcontrol import ACCEL_RAW, BITS_ONLY_FRAMES, BODY_HOLD_ACCEL, NEVER_HELD_RELEASE_ACCEL, REPULSE_FRAMES, LongControl


def raw(accel):
  return round(accel / ACCEL_RAW)


class Drive:
  """An engaged LongControl, one 100 Hz frame per step. CRZ_INFO goes out on even frames"""
  def __init__(self):
    self.lc = LongControl()
    self.engaged = True
    self.long_active = True
    self.plan = 0.
    self.stopping = False
    self.standstill = False
    self.gas = False
    self.body_hold = False
    self.v_ego = 0.
    self.frame = 0
    self.wire = []  # (frame, cmd) of the frames on the wire

  def step(self, n=1):
    cmd = None
    for _ in range(n):
      cmd = self.lc.update(self.engaged, self.long_active, self.plan, self.stopping, self.standstill, self.gas, self.body_hold, self.v_ego)
      if self.frame % 2 == 0:
        self.wire.append((self.frame, cmd))
      self.frame += 1
    return cmd

  def stop(self):
    # brake into a stop, then hold it
    self.v_ego, self.plan, self.stopping = 0.3, -0.8, True
    cmd = self.step(50)
    self.v_ego, self.standstill, self.plan = 0., True, -1.0
    self.step(50)
    return cmd

  def body_takes_hold(self):
    self.stop()
    self.step(300)
    self.body_hold = True
    self.step(10)


class TestStopAndGo(unittest.TestCase):
  def test_stopping(self):
    d = Drive()
    cmd = d.stop()
    self.assertTrue(cmd.stopping)
    self.assertLessEqual(cmd.accel, 0)
    cmd = d.step()
    self.assertTrue(cmd.stopping)
    self.assertFalse(cmd.resume_unlatching)
    self.assertFalse(cmd.body_holding)

  def test_stop_bits_never_rise_the_command(self):
    d = Drive()
    d.stop()
    held = d.step().accel
    d.plan = 0.1  # a drift up while arriving
    for _ in range(10):
      cmd = d.step()
      self.assertTrue(cmd.stopping)
      self.assertEqual(min(held, 0), cmd.accel)

  def test_body_takes_hold(self):
    d = Drive()
    d.stop()
    d.step(300)
    d.body_hold = True
    cmd = d.step()  # judged from the previous frame
    self.assertTrue(cmd.stopping)
    cmd = d.step()
    self.assertFalse(cmd.stopping)
    self.assertTrue(cmd.body_holding)
    self.assertEqual(-1, raw(cmd.accel))

  def test_body_held_release(self):
    d = Drive()
    d.body_takes_hold()
    d.plan, d.stopping = 0.2, False
    start = d.frame
    d.step(45)
    pulse = [(f, c) for f, c in d.wire if c.resume_unlatching]
    self.assertEqual(9, len(pulse))
    self.assertEqual(list(range(pulse[0][0], pulse[0][0] + 18, 2)), [f for f, _ in pulse])
    self.assertAlmostEqual(start + 19, pulse[0][0], delta=2)  # 0.2 s debounce
    self.assertFalse(any(c.stopping and c.resume_unlatching for _, c in d.wire))

    # pinned at raw -1 while the body holds
    self.assertTrue(all(raw(c.accel) == -1 for _, c in pulse))
    d.body_hold = False
    d.step(30)
    released = [raw(c.accel) for f, c in d.wire if f >= d.frame - 30]
    # +25 raw per msg up to the plan; past it, still stopped, it climbs faster (breakaway)
    steps = [b - a for a, b in zip(released, released[1:], strict=False) if b <= raw(d.plan)]
    self.assertTrue(steps and all(0 <= s <= 25 for s in steps), steps)
    self.assertGreater(released[-1], -1)

  def test_pulse_ceiling(self):
    d = Drive()
    d.body_takes_hold()
    d.plan, d.stopping = 1.5, False
    d.step(8)  # fast debounce
    d.body_hold = False
    for _ in range(30):
      cmd = d.step()
      if cmd.resume_unlatching:
        self.assertLessEqual(raw(cmd.accel), 250)
        self.assertGreaterEqual(raw(cmd.accel), -1)

  def test_one_more_pulse(self):
    d = Drive()
    d.body_takes_hold()
    d.plan, d.stopping = 0.2, False
    d.step(500)  # the body never lets go
    pulses = [f for f, c in d.wire if c.resume_unlatching]
    self.assertEqual(18, len(pulses))
    first, second = pulses[0], pulses[9]
    self.assertAlmostEqual(100, second - first, delta=2)
    self.assertFalse(any(c.stopping for f, c in d.wire if f >= first))

  def test_body_lets_go_no_second_pulse(self):
    d = Drive()
    d.body_takes_hold()
    d.plan, d.stopping = 0.2, False
    d.step(30)
    d.body_hold = False
    d.step(200)
    self.assertEqual(9, len([1 for _, c in d.wire if c.resume_unlatching]))

  def test_never_held_release(self):
    d = Drive()
    d.stop()
    d.step(100)
    d.plan, d.stopping = 0.5, False
    for _ in range(30):
      cmd = d.step()
      if not cmd.stopping:
        break
    self.assertFalse(cmd.resume_unlatching)
    self.assertEqual(-260, raw(cmd.accel))
    self.assertEqual(NEVER_HELD_RELEASE_ACCEL, cmd.accel)
    d.step(1)
    cmd = d.step(1)
    self.assertEqual(-235, raw(cmd.accel))
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))

  def test_gas_release(self):
    d = Drive()
    d.body_takes_hold()
    d.gas, d.long_active = True, False
    cmd = d.step()
    self.assertFalse(cmd.stopping)
    self.assertFalse(cmd.resume_unlatching)
    self.assertEqual(0., cmd.accel)
    d.step(200)
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))

  def test_flapping_plan_holds(self):
    d = Drive()
    d.body_takes_hold()
    d.stopping = False
    for i in range(100):
      d.plan = 0.1 if (i // 10) % 2 == 0 else 0.
      cmd = d.step()
      self.assertTrue(cmd.body_holding)
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))

  def test_firm_plan_releases_fast(self):
    d = Drive()
    d.body_takes_hold()
    d.plan, d.stopping = 0.35, False
    d.step(5)  # 0.05 s
    cmd = d.step()
    self.assertTrue(cmd.resume_unlatching)

  def test_a_launch_count_of_one_releases_on_the_first_frame(self):
    d = Drive()
    d.lc.launch_intent_count = 1
    d.body_takes_hold()
    d.plan, d.stopping = 0., False
    self.assertTrue(d.step(50).body_holding)
    d.plan = 0.05
    self.assertTrue(d.step().resume_unlatching)
    # and the count outlives a disengagement
    d.engaged = False
    d.step()
    self.assertEqual(1, d.lc.launch_intent_count)

  def test_early_threshold(self):
    # arriving at a stop, a small plan doesn't release in the first second
    d = Drive()
    d.v_ego, d.plan, d.stopping = 0.3, -0.5, True
    d.step(20)
    d.v_ego, d.standstill = 0., True
    d.plan = 0.2
    d.step(80)
    self.assertTrue(d.step().stopping)
    # after it, it does
    d.step(40)
    self.assertFalse(d.step().stopping)

  def test_breakaway(self):
    d = Drive()
    d.stop()
    d.step(100)
    d.plan, d.stopping = 0.3, False
    d.step(20)
    accels = [d.step().accel for _ in range(400)]
    self.assertAlmostEqual(1.05, max(accels), places=2)
    self.assertLessEqual(max(accels), 1.05 + 1e-6)
    # the car never moves: it gives up after 3 s and follows the plan again
    self.assertLess(accels[-1], 1.0)
    d.step(500)
    self.assertAlmostEqual(0.3, d.step().accel, places=3)

  def test_breakaway_cap(self):
    d = Drive()
    d.stop()
    d.step(100)
    d.plan, d.stopping = 1.2, False
    accels = [d.step().accel for _ in range(300)]
    self.assertAlmostEqual(1.45, max(accels), places=3)

  def test_ramp_hands_over_when_moving(self):
    d = Drive()
    d.stop()
    d.step(100)
    d.plan, d.stopping = 0.3, False
    d.step(20)
    d.standstill, d.v_ego = False, 0.5
    accels = [d.step().accel for _ in range(100)]
    self.assertLessEqual(max(accels), 0.31)
    self.assertAlmostEqual(0.3, accels[-1], places=3)

  def test_disengage_resets(self):
    d = Drive()
    d.body_takes_hold()
    d.engaged = False
    cmd = d.step()
    self.assertEqual(0., cmd.accel)
    self.assertFalse(cmd.stopping or cmd.resume_unlatching or cmd.body_holding)
    d.engaged = True
    cmd = d.step()
    self.assertTrue(cmd.stopping)
    self.assertFalse(cmd.body_holding)


class TestStopBitsKept(unittest.TestCase):
  """keep_stop_bits, developer only: the frame of a hold doesn't change when the body latches it, and the release
  tries the stop bits dropped before the pulse"""
  def held(self):
    d = Drive()
    d.lc.keep_stop_bits = True
    d.lc.launch_intent_count = 1
    d.stop()
    d.step(300)
    before = d.step()
    d.body_hold = True
    d.step(10)
    return d, before

  def test_the_frame_stays_when_the_body_latches(self):
    d, before = self.held()
    cmd = d.step(500)
    self.assertTrue(cmd.stopping)
    self.assertTrue(cmd.body_holding)
    self.assertFalse(cmd.resume_unlatching)
    self.assertEqual(raw(before.accel), raw(cmd.accel))
    self.assertLess(raw(cmd.accel), -1)

  def test_the_bits_dropped_let_the_body_go(self):
    d, _ = self.held()
    d.plan, d.stopping = 0.2, False
    cmd = d.step()
    self.assertFalse(cmd.stopping)
    self.assertFalse(cmd.resume_unlatching)
    self.assertEqual(NEVER_HELD_RELEASE_ACCEL, cmd.accel)  # as a stop the body never held
    d.step(13)
    d.body_hold = False  # 0.14 s, as the hold it hadn't latched
    cmd = d.step(300)
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))
    self.assertGreater(cmd.accel, d.plan)  # still stopped: the breakaway climb

  def test_the_pulse_when_the_body_still_holds(self):
    d, _ = self.held()
    d.plan, d.stopping = 0.2, False
    go = d.frame
    d.step(BITS_ONLY_FRAMES + REPULSE_FRAMES - 10)
    pulse = [f for f, c in d.wire if c.resume_unlatching]
    self.assertEqual(9, len(pulse))
    self.assertAlmostEqual(go + BITS_ONLY_FRAMES, pulse[0], delta=2)
    # from the pulse on it is the body-held release: raw -1 until the body lets go
    self.assertTrue(all(raw(c.accel) == -1 for f, c in d.wire if f >= pulse[0]))
    self.assertFalse(any(c.stopping for f, c in d.wire if f >= go))
    d.body_hold = False
    cmd = d.step(100)
    self.assertGreater(raw(cmd.accel), -1)
    self.assertEqual(9, len([1 for _, c in d.wire if c.resume_unlatching]))

  def test_one_more_pulse_and_never_a_third(self):
    d, _ = self.held()
    d.plan, d.stopping = 0.2, False
    go = d.frame
    d.step(600)  # the body never lets go
    pulses = [f for f, c in d.wire if c.resume_unlatching]
    self.assertEqual(18, len(pulses))
    self.assertAlmostEqual(go + BITS_ONLY_FRAMES, pulses[0], delta=2)
    self.assertAlmostEqual(REPULSE_FRAMES, pulses[9] - pulses[0], delta=2)

  def test_called_off_before_the_pulse_is_the_hold_again(self):
    d, before = self.held()
    d.plan, d.stopping = 0.2, False
    d.step(10)
    d.plan, d.stopping = -1.0, True
    cmd = d.step(200)
    self.assertTrue(cmd.stopping)
    self.assertLess(raw(cmd.accel), -1)
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))

  def test_the_gas_gets_no_pulse(self):
    d, _ = self.held()
    d.gas = True
    cmd = d.step(100)
    self.assertFalse(cmd.stopping)
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))

  def test_a_stop_the_body_hasnt_latched_is_let_go_as_ever(self):
    d = Drive()
    d.lc.keep_stop_bits = True
    d.lc.launch_intent_count = 1
    d.stop()
    d.step(100)
    d.plan, d.stopping = 0.5, False
    cmd = d.step()
    self.assertEqual(NEVER_HELD_RELEASE_ACCEL, cmd.accel)
    d.step(200)
    self.assertFalse(any(c.resume_unlatching for _, c in d.wire))


class TestCommandShaping(unittest.TestCase):
  def test_override_is_neutral(self):
    d = Drive()
    d.v_ego, d.plan = 10., 1.0
    d.step(100)
    d.long_active = False
    self.assertEqual(0., d.step().accel)
    # taking back control ramps in
    d.long_active = True
    self.assertAlmostEqual(0.03, d.step().accel, places=5)

  def test_jerk_limits(self):
    d = Drive()
    d.v_ego, d.plan = 5., -3.0
    accels = [d.step().accel for _ in range(5)]
    self.assertAlmostEqual(-0.5, accels[-1], places=5)
    d.plan = -0.5
    d.step(100)
    d.plan = 2.0
    self.assertAlmostEqual(-0.46, d.step().accel, places=5)

  def test_limits(self):
    d = Drive()
    d.v_ego, d.plan = 5., -10.
    d.step(500)
    self.assertEqual(-3.5, d.step().accel)
    d.plan = 10.
    d.step(500)
    self.assertEqual(2.0, d.step().accel)

  def test_positive_ceiling(self):
    for v_ego, ceiling in ((5., 2.0), (14., 0.95), (18., 0.85), (30., 0.65)):
      d = Drive()
      d.v_ego, d.plan = v_ego, 2.0
      d.step(1000)
      self.assertAlmostEqual(ceiling, d.step().accel, places=5)

  def test_positive_build_rate(self):
    d = Drive()
    d.v_ego, d.plan = 20., 0.5
    d.step(10)
    self.assertAlmostEqual(0.066, d.step().accel, places=5)  # 0.6 m/s^3 for 11 frames

  def test_lift(self):
    d = Drive()
    d.v_ego, d.plan = 5., 1.0
    d.step(200)
    d.plan = 0.
    self.assertAlmostEqual(0.98, d.step().accel, places=5)
    # braking bypasses it
    d.plan = -1.
    self.assertAlmostEqual(0.88, d.step().accel, places=5)


class TestConstants(unittest.TestCase):
  def test_raw_values(self):
    self.assertEqual(-1, raw(BODY_HOLD_ACCEL))
    self.assertEqual(-260, raw(NEVER_HELD_RELEASE_ACCEL))


if __name__ == "__main__":
  unittest.main()

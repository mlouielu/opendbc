import unittest

from opendbc.car.mazda.mazdacan import crz_info_inverted_sum
from opendbc.car.mazda.stop_interleave import DUPLICATE, MAX_FRAMES, OFF, STOP_CLEARED, StopInterleave, interleaved_frame
from opendbc.car.mazda.tests.test_mazda_long import MazdaCar

# openpilot's engaged CRZ_INFO holding a stop: -1.0 m/s^2, STOPPING and STOPPING_2, counter 5
HOLDING = bytearray(bytes.fromhex("01FFE1FC26841500"))
HOLDING[7] = crz_info_inverted_sum(HOLDING)
HOLDING = bytes(HOLDING)


def counter(dat: bytes) -> int:
  return dat[6] & 0x0F


def stop_bits(dat: bytes) -> tuple[bool, bool]:
  return bool(dat[5] & 0x04), bool(dat[6] & 0x10)


class TestInterleavedFrame(unittest.TestCase):
  def test_stop_cleared_is_openpilots_frame_without_the_stop_bits(self):
    dat = interleaved_frame(HOLDING, STOP_CLEARED)
    self.assertEqual((False, False), stop_bits(dat))
    self.assertEqual(counter(HOLDING), counter(dat))
    self.assertEqual(HOLDING[:5], dat[:5])  # the command and every other bit unchanged
    self.assertEqual(crz_info_inverted_sum(dat), dat[7])

  def test_duplicate_is_an_exact_repeat(self):
    self.assertEqual(HOLDING, interleaved_frame(HOLDING, DUPLICATE))


class TestStopInterleave(unittest.TestCase):
  def run_frames(self, test, n, variant=STOP_CLEARED, stop=True, standstill=True):
    return [test.update(variant, stop, standstill) for _ in range(n)]

  def test_off_and_outside_a_held_stop_sends_nothing(self):
    for variant, stop, standstill in ((OFF, True, True), (STOP_CLEARED, False, True), (STOP_CLEARED, True, False)):
      test = StopInterleave()
      test.sent(0, HOLDING)
      self.assertEqual([{}] * 10, self.run_frames(test, 10, variant, stop, standstill))

  def test_while_openpilot_holds_a_stop_on_every_bus_it_sends(self):
    test = StopInterleave()
    test.sent(0, HOLDING)
    test.sent(2, HOLDING)
    out = self.run_frames(test, 5)
    self.assertTrue(all(set(o) == {0, 2} for o in out))
    self.assertTrue(test.active)

  def test_ends_with_the_stop_bits_and_waits_for_the_car_to_move(self):
    test = StopInterleave()
    test.sent(0, HOLDING)
    self.run_frames(test, 300)
    self.assertEqual([{}], self.run_frames(test, 1, stop=False))  # the body took the hold
    self.assertEqual([{}] * 5, self.run_frames(test, 5))  # still at that stop
    self.run_frames(test, 10, stop=False, standstill=False)  # moved
    self.assertTrue(self.run_frames(test, 1)[0])  # the next stop runs again

  def test_at_most_ten_seconds_a_stop(self):
    test = StopInterleave()
    test.sent(0, HOLDING)
    out = self.run_frames(test, MAX_FRAMES + 50)
    self.assertTrue(all(out[:MAX_FRAMES]))
    self.assertFalse(any(out[MAX_FRAMES:]))
    self.assertFalse(test.active)


class TestInCarController(unittest.TestCase):
  def stopped_car(self, variant):
    car = MazdaCar()
    for _ in range(400):
      car.step()
      if car.radar.owned:
        break
    self.assertTrue(car.radar.owned)
    car.CI.CC.stop_interleave_variant = variant
    car.acc_active = True
    car.step(4)
    start = car.frame
    car.step(200, accel=-1.0, stopping=True)
    return car, start

  def test_between_openpilots_frames_the_same_counter(self):
    for variant in (STOP_CLEARED, DUPLICATE):
      car, start = self.stopped_car(variant)
      for bus in (0, 2):
        frames = [(f, d) for f, _, d, _ in car.sent(0x21b, bus=bus, since=start)]
        # openpilot's own frame brings a new counter, the interleaved one repeats the one before
        own = {f: d for i, (f, d) in enumerate(frames) if i == 0 or counter(d) != counter(frames[i - 1][1])}
        extra = [(f, d) for f, d in frames if f not in own]
        self.assertGreater(len(extra), 80, variant)
        for f, d in extra:
          self.assertIn(f - 1, own)  # one control frame (10 ms) after openpilot's own
          self.assertEqual(stop_bits(own[f - 1]), (True, True))  # only while openpilot sends its stop bits
          self.assertEqual(counter(own[f - 1]), counter(d))
          self.assertEqual(own[f - 1][2:5], d[2:5])  # openpilot's command
          if variant == STOP_CLEARED:
            self.assertEqual((False, False), stop_bits(d))
          else:
            self.assertEqual(own[f - 1], d)
          self.assertEqual(crz_info_inverted_sum(d), d[7])

  def test_off_by_default_and_stops_with_the_body_hold(self):
    car, start = self.stopped_car(OFF)
    self.assertEqual(len(car.sent(0x21b, bus=0, since=start + 10)), len(range(start + 10, car.frame, 2)))
    car, _ = self.stopped_car(STOP_CLEARED)
    car.body_hold = True
    car.step(20, accel=-1.0, stopping=True)
    start = car.frame
    car.step(100, accel=-1.0, stopping=True)
    self.assertEqual(len(car.sent(0x21b, bus=0, since=start)), 50)  # openpilot's own alone, at 50 Hz


if __name__ == "__main__":
  unittest.main()

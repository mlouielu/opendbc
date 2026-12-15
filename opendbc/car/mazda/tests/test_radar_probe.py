import unittest

from opendbc.car.mazda.mazdacan import crz_info_inverted_sum
from opendbc.car.mazda.radar_probe import PROBE_ACCEL_DELTA, PROBE_PERIOD_FRAMES, PROBE_TESTS, RadarProbe, crz_info_probe

# the radar's engaged frame: ACCEL_CMD -0.3 (raw 3789), ACC_ACTIVE, ACC_SET_ALLOWED, NEW_SIGNAL_7, counter 5
ENGAGED = bytes.fromhex("01FFE1D9A6800500")
ENGAGED = ENGAGED[:7] + bytes([crz_info_inverted_sum(ENGAGED)])
STANDBY = bytes.fromhex("01FFE3FFC000005D")  # cruise not engaged
SINGLES = [n for t, n in PROBE_TESTS if t == "single"]


def accel_raw(dat: bytes) -> int:
  return ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)


def counted(stock: bytes, counter: int) -> bytes:
  """the radar's frame with another counter"""
  return crz_info_probe(stock, counter, 0.)


class TestProbeFrame(unittest.TestCase):
  def test_copies_the_frame_with_the_counter_and_the_shift(self):
    self.assertEqual(3789, accel_raw(ENGAGED))
    dat = crz_info_probe(ENGAGED, 6, PROBE_ACCEL_DELTA)
    self.assertEqual(3789 + 51, accel_raw(dat))
    self.assertEqual(6, dat[6] & 0x0F)
    self.assertEqual(crz_info_inverted_sum(dat), dat[7])
    # everything else as the radar sent it
    self.assertEqual(ENGAGED[0], dat[0])
    self.assertEqual(ENGAGED[1], dat[1])
    self.assertEqual(ENGAGED[2] & 0xFC, dat[2] & 0xFC)
    self.assertEqual(ENGAGED[4] & 0x1F, dat[4] & 0x1F)
    self.assertEqual(ENGAGED[5], dat[5])
    self.assertEqual(ENGAGED[6] & 0xF0, dat[6] & 0xF0)

  def test_counter_wraps_and_the_shift_is_bounded(self):
    self.assertEqual(3, crz_info_probe(ENGAGED, 19, 0.)[6] & 0x0F)
    self.assertEqual(15, crz_info_probe(ENGAGED, -1, 0.)[6] & 0x0F)
    self.assertEqual(0x1FFF, accel_raw(crz_info_probe(ENGAGED, 0, 9.)))
    self.assertEqual(0, accel_raw(crz_info_probe(ENGAGED, 0, -9.)))
    self.assertEqual(ENGAGED, crz_info_probe(ENGAGED, 5, 0.))  # nothing changed: the same frame, same checksum

  def test_refuses_what_it_cannot_copy(self):
    self.assertIsNone(crz_info_probe(STANDBY, 1, PROBE_ACCEL_DELTA))  # not engaged
    bad = ENGAGED[:7] + bytes([ENGAGED[7] ^ 0x01])
    self.assertIsNone(crz_info_probe(bad, 1, PROBE_ACCEL_DELTA))  # a checksum we don't reproduce
    self.assertIsNone(crz_info_probe(ENGAGED[:7], 1, PROBE_ACCEL_DELTA))


class TestRadarProbe(unittest.TestCase):
  def run_probe(self, frames, enabled=True, allowed=True, every=2, probe=None, start=0):
    """the radar's frame every other control frame, its counter counting up, as on the bus"""
    probe, out = probe or RadarProbe(), []
    for f in range(start, start + frames):
      stock = counted(ENGAGED, f // every) if f % every == 0 else None
      dat = probe.update(enabled, allowed, stock, f)
      if dat is not None:
        out.append((f, dat))
    return probe, out

  def test_the_singles_one_a_second_on_the_radar_frame(self):
    probe, out = self.run_probe(len(SINGLES) * PROBE_PERIOD_FRAMES)
    self.assertEqual(len(SINGLES), len(out))
    frames = [f for f, _ in out]
    self.assertTrue(all(f % 2 == 0 for f in frames))  # on a frame the radar's frame came in
    self.assertEqual([PROBE_PERIOD_FRAMES] * (len(SINGLES) - 1), [b - a for a, b in zip(frames, frames[1:])])
    for (f, dat), offset in zip(out, SINGLES, strict=True):
      self.assertEqual((f // 2 + offset) % 16, dat[6] & 0x0F)
      self.assertEqual(accel_raw(ENGAGED) + 51, accel_raw(dat))
    self.assertEqual(len(SINGLES), probe.sent)
    self.assertEqual(("single", SINGLES[-1]), (probe.last.test, probe.last.offset))

  def test_the_race_then_the_duplicates_then_round_again(self):
    singles = len(SINGLES) * PROBE_PERIOD_FRAMES
    probe, out = self.run_probe(singles + 400)
    race = [(f, dat) for f, dat in out if f >= singles and f < singles + 10]
    self.assertEqual(5, len(race))  # one per radar frame, from the first allowed
    self.assertEqual([singles + 2 * i for i in range(5)], [f for f, _ in race])
    for f, dat in race:
      self.assertEqual((f // 2 + 1) % 16, dat[6] & 0x0F)  # each radar frame's counter + 1
    dup_start = singles + 8 + PROBE_PERIOD_FRAMES  # a second after the race's last copy
    dup = [(f, dat) for f, dat in out if dup_start <= f < dup_start + 10]
    self.assertEqual(10, len(dup))  # every control frame
    for f, dat in dup:
      self.assertEqual(((f // 2) + 1) % 16, dat[6] & 0x0F)  # the latest radar frame's counter + 1, twice each
    self.assertEqual(5 + 5 + 10, len([f for f, _ in out if f < dup_start + 10]))
    # the cycle starts over with the single repeat
    again = [(f, dat) for f, dat in out if f >= dup_start + 10]
    self.assertEqual(dup_start + 9 + PROBE_PERIOD_FRAMES + 1, again[0][0])  # the next radar frame after the gap
    self.assertEqual((again[0][0] // 2) % 16, again[0][1][6] & 0x0F)  # the repeat
    self.assertEqual(2, len(again))  # and the +1 a second later, within the run
    self.assertEqual(("single", 1), (probe.last.test, probe.last.offset))

  def test_waits_for_the_radar_frame(self):
    probe = RadarProbe()
    self.assertIsNone(probe.update(True, True, None, 0))
    self.assertIsNotNone(probe.update(True, True, ENGAGED, 1))
    for f in range(2, PROBE_PERIOD_FRAMES + 1):
      self.assertIsNone(probe.update(True, True, ENGAGED, f))
    self.assertIsNotNone(probe.update(True, True, ENGAGED, PROBE_PERIOD_FRAMES + 1))  # a second later

  def test_nothing_unless_enabled_and_allowed(self):
    self.assertEqual([], self.run_probe(500, enabled=False)[1])
    self.assertEqual([], self.run_probe(500, allowed=False)[1])
    probe = RadarProbe()
    for f in range(500):
      self.assertIsNone(probe.update(True, True, STANDBY if f % 2 == 0 else None, f))  # the radar isn't driving
    # allowed again: probes right away, and the tests go on where they stopped
    probe = RadarProbe()
    for f in range(3 * PROBE_PERIOD_FRAMES):
      probe.update(True, f < 150, counted(ENGAGED, f // 2) if f % 2 == 0 else None, f)
    self.assertEqual(2, probe.sent)
    self.assertIsNotNone(probe.update(True, True, ENGAGED, 300))
    self.assertEqual(SINGLES[2], probe.last.offset)

  def test_a_sequence_cut_short_moves_on(self):
    singles = len(SINGLES) * PROBE_PERIOD_FRAMES
    probe, out = self.run_probe(singles + 4)  # the race's first two copies
    self.assertEqual(len(SINGLES) + 2, probe.sent)
    self.assertTrue(probe.active)
    probe.update(True, False, None, singles + 4)  # the driver braked
    self.assertFalse(probe.active)
    probe, out = self.run_probe(PROBE_PERIOD_FRAMES + 20, probe=probe, start=singles + 5)
    self.assertEqual("dup", probe.last.test)  # the duplicates, not the race again
    self.assertEqual(10, len(out))


if __name__ == "__main__":
  unittest.main()

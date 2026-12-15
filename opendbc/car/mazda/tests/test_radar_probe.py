import unittest

from opendbc.car.mazda.mazdacan import crz_info_inverted_sum
from opendbc.car.mazda.radar_probe import PROBE_ACCEL_DELTA, PROBE_OFFSETS, PROBE_PERIOD_FRAMES, RadarProbe, crz_info_probe

# the radar's engaged frame: ACCEL_CMD -0.3 (raw 3789), ACC_ACTIVE, ACC_SET_ALLOWED, NEW_SIGNAL_7, counter 5
ENGAGED = bytes.fromhex("01FFE1D9A6800500")
ENGAGED = ENGAGED[:7] + bytes([crz_info_inverted_sum(ENGAGED)])
STANDBY = bytes.fromhex("01FFE3FFC000005D")  # cruise not engaged


def accel_raw(dat: bytes) -> int:
  return ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)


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
  def run_probe(self, frames, enabled=True, allowed=True, stock=ENGAGED, every=2):
    probe, out = RadarProbe(), []
    for f in range(frames):
      dat = probe.update(enabled, allowed, stock if f % every == 0 else None, f)
      if dat is not None:
        out.append((f, dat))
    return probe, out

  def test_one_a_second_on_the_radar_frame_through_the_offsets(self):
    probe, out = self.run_probe(10 * PROBE_PERIOD_FRAMES)
    self.assertEqual(10, len(out))
    frames = [f for f, _ in out]
    self.assertTrue(all(f % 2 == 0 for f in frames))  # on a frame the radar's frame came in
    self.assertEqual([PROBE_PERIOD_FRAMES] * 9, [b - a for a, b in zip(frames, frames[1:])])
    radar_counter = ENGAGED[6] & 0x0F
    counters = [dat[6] & 0x0F for _, dat in out]
    self.assertEqual([(radar_counter + o) % 16 for o in PROBE_OFFSETS] * 2, counters)
    self.assertEqual(10, probe.sent)
    self.assertEqual((PROBE_OFFSETS[-1], radar_counter), (probe.last.offset, probe.last.radar_counter))
    for _, dat in out:
      self.assertEqual(accel_raw(ENGAGED) + 51, accel_raw(dat))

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
    self.assertEqual([], self.run_probe(500, stock=STANDBY)[1])  # the radar isn't driving
    # allowed again: probes right away, and the offsets go on where they stopped
    probe = RadarProbe()
    for f in range(3 * PROBE_PERIOD_FRAMES):
      probe.update(True, f < 150, ENGAGED, f)
    self.assertEqual(2, probe.sent)
    self.assertIsNotNone(probe.update(True, True, ENGAGED, 300))
    self.assertEqual(PROBE_OFFSETS[2], probe.last.offset)


if __name__ == "__main__":
  unittest.main()

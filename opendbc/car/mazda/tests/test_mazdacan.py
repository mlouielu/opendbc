import unittest

from opendbc.can import CANPacker
from opendbc.car.mazda import mazdacan


class TestRadarFrames(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("mazda_2017")

  def crz_info(self, counter=0, engaged=False, armed=False, brake=False, accel=0., stopping=False, unlatch=False, bus=0):
    return mazdacan.create_crz_info(self.packer, bus, counter, engaged, armed, brake, accel, stopping, unlatch)

  def test_crz_info_shapes(self):
    for bus in (0, 2):
      self.assertEqual((0x21b, bytes.fromhex("01FFE3FFC000005D"), bus), self.crz_info(bus=bus))
      self.assertEqual((0x21b, bytes.fromhex("01FFE20006800097"), bus), self.crz_info(engaged=True, bus=bus))

    # armed and idle: SET is only taken with the brake up
    _, dat, _ = self.crz_info(armed=True)
    self.assertEqual((0xC4, 0x80), (dat[4], dat[5]))
    self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])
    _, dat, _ = self.crz_info(armed=True, brake=True)
    self.assertEqual((0xC0, 0x80), (dat[4], dat[5]))
    self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])

  def test_crz_info_counter(self):
    for counter in range(20):
      _, dat, _ = self.crz_info(counter=counter, engaged=True, stopping=True)
      self.assertEqual(counter % 16, dat[6] & 0x0F)
      self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])

  def test_crz_info_accel(self):
    for raw in (-3584, -1024, -260, -1, 0, 250, 2048):
      _, dat, _ = self.crz_info(engaged=True, accel=raw / 1024)
      decoded = ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)
      self.assertEqual(raw + 4096, decoded)

  def test_crz_info_sum_skips_stop_bits(self):
    # the stop and unlatch bits aren't summed, STOPPING_2 is
    base = bytearray(self.crz_info(engaged=True)[1])
    stopping = bytearray(base)
    stopping[5] |= 0x04
    unlatch = bytearray(base)
    unlatch[6] |= 0x40
    stopping_2 = bytearray(base)
    stopping_2[6] |= 0x10
    self.assertEqual(mazdacan.crz_info_inverted_sum(base), mazdacan.crz_info_inverted_sum(stopping))
    self.assertEqual(mazdacan.crz_info_inverted_sum(base), mazdacan.crz_info_inverted_sum(unlatch))
    self.assertNotEqual(mazdacan.crz_info_inverted_sum(base), mazdacan.crz_info_inverted_sum(stopping_2))

    _, dat, _ = self.crz_info(engaged=True, stopping=True)
    self.assertEqual((0x04, 0x10), (dat[5] & 0x04, dat[6] & 0x10))
    self.assertEqual(base[7], dat[7] + 0x10)
    _, dat, _ = self.crz_info(engaged=True, unlatch=True)
    self.assertEqual(0x40, dat[6] & 0x40)
    self.assertEqual(base[7], dat[7])

  def crz_ctrl(self, engaged=False, armed=False, body_holding=False, bars=2, lead=False, standstill=False, high_beam=False, warning=False):
    return mazdacan.create_crz_ctrl(self.packer, 0, engaged, armed, body_holding, bars, lead, standstill, high_beam, warning)[1]

  def test_crz_ctrl(self):
    self.assertEqual(bytes.fromhex("02010F0000000000"), self.crz_ctrl(armed=True))
    self.assertEqual(bytes.fromhex("0A010F0000001000"), self.crz_ctrl(engaged=True, armed=True))
    # the body holding clears ACC_ACTIVE_2
    self.assertEqual(bytes.fromhex("0A010F0000000000"), self.crz_ctrl(engaged=True, armed=True, body_holding=True))
    # main off
    self.assertEqual(bytes.fromhex("0201010000000000"), self.crz_ctrl())

  def test_crz_ctrl_distance(self):
    packer_dbc = self.packer.dbc.name_to_msg["CRZ_CTRL"].sigs["DISTANCE_SETTING"]
    for bars, setting in ((0, 3), (1, 4), (2, 3), (3, 2)):
      self.assertEqual(setting, packer_dbc.get_raw_value(self.crz_ctrl(armed=True, bars=bars)))

  def test_crz_ctrl_lead(self):
    sigs = self.packer.dbc.name_to_msg["CRZ_CTRL"].sigs
    for lead, standstill, distance in ((False, False, 0), (False, True, 0), (True, False, 2), (True, True, 3)):
      dat = self.crz_ctrl(armed=True, lead=lead, standstill=standstill)
      self.assertEqual(int(lead), sigs["RADAR_HAS_LEAD"].get_raw_value(dat))
      self.assertEqual(distance, sigs["RADAR_LEAD_RELATIVE_DISTANCE"].get_raw_value(dat))

  def test_crz_ctrl_relays(self):
    sigs = self.packer.dbc.name_to_msg["CRZ_CTRL"].sigs
    dat = self.crz_ctrl(high_beam=True, warning=True)
    self.assertEqual(0x20, dat[1] & 0x20)  # bit 13
    self.assertEqual(1, sigs["HANDS_OFF_STEERING"].get_raw_value(dat))
    self.assertEqual(9, sigs["HANDS_ON_STEER_WARN"].get_raw_value(dat))

  def test_radar_msgs(self):
    for bus in (0, 2):
      for counter in range(20):
        msgs = mazdacan.create_radar_msgs(bus, counter)
        self.assertEqual([0x499, 0x361, 0x362, 0x363, 0x364, 0x365, 0x366], [m[0] for m in msgs])
        self.assertTrue(all(m[2] == bus for m in msgs))
        self.assertEqual(bytes.fromhex("0008C00000000000"), msgs[0][1])
        for (addr, dat), (_, sent, _) in zip(mazdacan.EMPTY_TRACK_SLOTS, msgs[1:], strict=True):
          self.assertEqual(dat[:7], sent[:7], hex(addr))
          self.assertEqual((dat[7], counter % 16), (sent[7] & 0xF0, sent[7] & 0x0F), hex(addr))


if __name__ == "__main__":
  unittest.main()

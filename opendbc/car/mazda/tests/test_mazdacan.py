import unittest

from opendbc.can import CANPacker, CANParser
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

  def crz_ctrl(self, engaged=False, armed=False, body_holding=False, bars=2, lead_distance=0, cam=None, warning=False):
    return mazdacan.create_crz_ctrl(self.packer, 0, engaged, armed, body_holding, bars, lead_distance, cam, warning)[1]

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
    for distance in range(6):
      dat = self.crz_ctrl(armed=True, lead_distance=distance)
      self.assertEqual(int(distance > 0), sigs["RADAR_HAS_LEAD"].get_raw_value(dat))
      self.assertEqual(distance, sigs["RADAR_LEAD_RELATIVE_DISTANCE"].get_raw_value(dat))

  def test_crz_ctrl_relays(self):
    sigs = self.packer.dbc.name_to_msg["CRZ_CTRL"].sigs
    cam = {"LINE_VISIBLE": 0, "LINE_NOT_VISIBLE": 1, "LANE_STATUS": 1, "BIT2": 1, "NO_ERR_BIT": 0, "LAS_FAULT": 0,
           "CAMERA_BLINDED": 0}
    dat = self.crz_ctrl(cam=cam, warning=True)
    self.assertEqual(0x20, dat[1] & 0x20)  # bit 13
    self.assertEqual(1, sigs["HANDS_OFF_STEERING"].get_raw_value(dat))
    self.assertEqual(9, sigs["HANDS_ON_STEER_WARN"].get_raw_value(dat))

  def test_crz_ctrl_relays_the_cameras_las_lanes_and_hbc(self):
    # bits 1-0, 10-8 and 14-13 of the camera's CAM_LANEINFO, as the radar relays them (route 84 handback: LAS 3,
    # lanes 0, HBC orange; driving: LAS 1, lanes 2; the cluster's lane display values 3 and 4)
    for las, lanes, hbc in ((2, 1, 0), (3, 0, 3), (1, 2, 1), (1, 3, 1), (1, 4, 0), (0, 0, 0)):
      cam = {"LINE_VISIBLE": las & 1, "LINE_NOT_VISIBLE": las >> 1, "LANE_STATUS": lanes, "BIT2": hbc & 1,
             "NO_ERR_BIT": hbc >> 1, "LAS_FAULT": 0, "CAMERA_BLINDED": 0}
      raw = int.from_bytes(self.crz_ctrl(armed=True, cam=cam), "little")
      self.assertEqual((las, lanes, hbc), (raw & 3, (raw >> 8) & 7, (raw >> 13) & 3), (las, lanes, hbc))

  def test_camera_fault_popup(self):
    # the radar's pop-up: on with the camera's fault for 5.3 s, then off while the camera's stays on, again after a clear
    popup = mazdacan.CameraFaultPopup()
    self.assertIsNone(popup.update(None))
    cam = {"LAS_FAULT": 0, "CAMERA_BLINDED": 1, "LANE_STATUS": 2}
    shown = [popup.update(cam)["CAMERA_BLINDED"] for _ in range(400)]
    self.assertEqual([1] * mazdacan.CAMERA_FAULT_POPUP_FRAMES + [0] * (400 - mazdacan.CAMERA_FAULT_POPUP_FRAMES), shown)
    self.assertEqual(2, popup.update(cam)["LANE_STATUS"])
    self.assertEqual(0, popup.update({**cam, "CAMERA_BLINDED": 0})["CAMERA_BLINDED"])
    self.assertEqual(1, popup.update(cam)["CAMERA_BLINDED"])
    self.assertEqual(0, popup.update(cam)["LAS_FAULT"])

  def test_crz_ctrl_sbs_off(self):
    # the radar's SBS/SCBS OFF lamp, b7, for the driver's setting; nothing else changes
    on = int.from_bytes(self.crz_ctrl(armed=True), "little")
    off = int.from_bytes(mazdacan.create_crz_ctrl(self.packer, 0, False, True, False, 2, 0, None, False, sbs_off=True)[1],
                         "little")
    self.assertEqual(0, on & (1 << 7))
    self.assertEqual(1 << 7, on ^ off)

  def test_crz_ctrl_relays_no_fault_before_the_camera_msg(self):
    raw = int.from_bytes(self.crz_ctrl(armed=True, cam=None), "little")
    self.assertEqual(0, raw & ((1 << 40) | (1 << 42)))

  def test_crz_ctrl_relay_is_bit_exact_with_the_camera_frame(self):
    p = CANParser("mazda_2017", [("CAM_LANEINFO", float('nan'))], 2)
    # and the camera's faults: CCS frames with LAS_FAULT (b40), CAMERA_BLINDED (b42, with bits 52-55, not relayed), both
    mask = 0b11 | (0b111 << 8) | (0b11 << 13) | (1 << 40) | (1 << 42)
    for cam_hex in ("4201000000001060", "030000000005F060", "4122000000001060", "4064000000001060", "4300000000011040",
                    "036000000004F060"):
      p.update([(0, [(0x440, bytes.fromhex(cam_hex), 2)])])
      raw = int.from_bytes(self.crz_ctrl(armed=True, cam=p.vl["CAM_LANEINFO"]), "little")
      self.assertEqual(int.from_bytes(bytes.fromhex(cam_hex), "little") & mask, raw & mask, cam_hex)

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


class TestAlertCommand(unittest.TestCase):
  # the camera's CAM_LANEINFO (2022 CX-5): LAS standby, lanes hollow; LAS fault and blinded (route 86, frost);
  # bits 25-27 and 61, which the old copy dropped; lane departure left and right with the LDWS buzzer
  CAMERA = ("4201000000001060", "030000000005F060", "0201000E00000020", "0201000000000020", "4201000000001063",
            "4201000000001065")
  HANDS = (0b111 << 49) | (1 << 59)  # HANDS_WARN_3_BITS, HANDS_ON_STEER_WARN_2; never HANDS_ON_STEER_WARN (bit 56)

  def setUp(self):
    self.packer = CANPacker("mazda_2017")

  def camera_msg(self, dat: bytes) -> dict:
    cp = CANParser("mazda_2017", [("CAM_LANEINFO", float('nan'))], 2)
    cp.update([(0, [(0x440, dat, 2)])])
    return cp.vl["CAM_LANEINFO"]

  def test_the_camera_msg_goes_out_as_sent(self):
    for cam in self.CAMERA:
      _, dat, bus = mazdacan.create_alert_command(self.packer, self.camera_msg(bytes.fromhex(cam)), False, False)
      self.assertEqual((cam, 0), (dat.hex().upper(), bus))

  def test_steer_required_sets_only_openpilots_bits(self):
    for cam in self.CAMERA:
      raw = int.from_bytes(bytes.fromhex(cam), "little")
      _, dat, _ = mazdacan.create_alert_command(self.packer, self.camera_msg(bytes.fromhex(cam)), False, True)
      self.assertEqual(raw | self.HANDS, int.from_bytes(dat, "little"), cam)


class TestSteeringControl(unittest.TestCase):
  # the camera's CAM_LKAS on route 8f seg 24: in a lane departure with LDWS set to vibration (LDW, bit 23), and not
  CAM_LDW = "47668020020000E6"
  CAM_QUIET = "B8000020020000C4"

  def setUp(self):
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.mazda.interface import CarInterface
    from opendbc.car.mazda.values import CAR
    self.CP = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], False, False, False)
    self.packer = CANPacker("mazda_2017")

  def parse(self, dat: bytes, bus: int) -> dict:
    cp = CANParser("mazda_2017", [("CAM_LKAS", float('nan'))], bus)
    cp.update([(0, [(0x243, dat, bus)])])
    return dict(cp.vl["CAM_LKAS"])

  def as_camera(self, cam: str, **kw) -> bytes:
    """openpilot's CAM_LKAS from the camera's, with the camera's own torque request and counter"""
    lkas = self.parse(bytes.fromhex(cam), 2)
    _, dat, bus = mazdacan.create_steering_control(self.packer, self.CP, int(lkas["CTR"]), int(lkas["LKAS_REQUEST"]),
                                                   lkas, **kw)
    self.assertEqual(0, bus)
    return dat

  def test_the_camera_frame_is_reproduced_vibration_and_all(self):
    # every bit and the checksum: the camera's LDW is no longer dropped
    for cam in (self.CAM_LDW, self.CAM_QUIET):
      self.assertEqual(cam, self.as_camera(cam).hex().upper())

  def test_line_not_visible_goes_out_zero(self):
    # the camera's 'no lines' would make the EPS refuse openpilot's torque: the frame is the camera's without it
    lkas = self.parse(bytes.fromhex(self.CAM_QUIET), 2)
    lkas["LINE_NOT_VISIBLE"] = 1
    _, dat, _ = mazdacan.create_steering_control(self.packer, self.CP, int(lkas["CTR"]), int(lkas["LKAS_REQUEST"]), lkas)
    self.assertEqual(self.CAM_QUIET, dat.hex().upper())

  def test_the_vibration_can_be_asked_for(self):
    # the quiet camera frame with LDW set: byte 2 bit 7, and the checksum (a sum of the bytes subtracted) 0x80 less
    dat = self.as_camera(self.CAM_QUIET, ldw_vibration=True)
    want = bytearray(bytes.fromhex(self.CAM_QUIET))
    want[2] |= 0x80
    want[7] = (want[7] - 0x80) % 256
    self.assertEqual(bytes(want), dat)
    self.assertEqual(1, self.parse(dat, 0)["LDW"])


class TestTsrObject(unittest.TestCase):
  def test_the_camera_msg_goes_out_as_sent(self):
    packer = CANPacker("mazda_2017")
    cp = CANParser("mazda_2017", [("CAM_TSR_OBJECT", float('nan'))], 2)
    # idle, a speed sign, a close object (route 60 seg 3), and every bit alone
    frames = ["7F3FFF00000AFFFF", "7F3FFF0C402AFFFF", "52124B00000AD294", "52124B00000AD6B5", "FFFFFFFFFFFFFFFF", "0000000000000000"]
    frames += [(1 << bit).to_bytes(8, "little").hex() for bit in range(64)]
    for cam in frames:
      cp.update([(0, [(0x21d, bytes.fromhex(cam), 2)])])
      addr, dat, bus = mazdacan.create_tsr_object(packer, cp.vl["CAM_TSR_OBJECT"])
      self.assertEqual((0x21d, cam.upper(), 0), (addr, dat.hex().upper(), bus))


if __name__ == "__main__":
  unittest.main()

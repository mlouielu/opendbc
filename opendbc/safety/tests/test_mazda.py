#!/usr/bin/env python3
import itertools
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.mazda.values import MazdaSafetyFlags
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import make_msg


class TestMazdaSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):

  DBC = "mazda_2017"
  SAFETY_MODEL = CarParams.SafetyModel.mazda

  TX_MSGS = [[0x243, 0], [0x21d, 0], [0x09d, 0], [0x440, 0]]
  STANDSTILL_THRESHOLD = .1
  RELAY_MALFUNCTION_ADDRS = {0: (0x243, 0x21d, 0x440)}
  FWD_BLACKLISTED_ADDRS = {2: [0x243, 0x21d, 0x440]}

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 25
  MAX_TORQUE_LOOKUP = [0], [800]

  MAX_RT_DELTA = 300

  DRIVER_TORQUE_ALLOWANCE = 15
  DRIVER_TORQUE_FACTOR = 1

  # Mazda actually does not set any bit when requesting torque
  NO_STEER_REQ_BIT = True

  # PEDALS is valid while each brake switch's inverted copy disagrees with it; these are the copies with BRAKE_ON = BRAKE_ON_2 = 0
  RX_QUALITY_FLAGS = {
    "PEDALS": {"BRAKE_ON_INV": (1,), "BRAKE_ON_2_INV": (1,)},
  }

  def _torque_driver_msg(self, torque):
    values = {"STEER_TORQUE_SENSOR": torque}
    return self.packer.make_can_msg_safety("STEER_TORQUE", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_REQUEST": torque}
    return self.packer.make_can_msg_safety("CAM_LKAS", 0, values)

  def _speed_msg(self, speed):
    values = {"SPEED": speed}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_ON": brake, "BRAKE_ON_INV": not brake, "BRAKE_ON_2": brake, "BRAKE_ON_2_INV": not brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

  def test_brake_copies(self):
    # a PEDALS frame is valid exactly when both brake switches agree with their inverted copies
    for brake_on, brake_on_inv, brake_on_2, brake_on_2_inv in itertools.product((0, 1), repeat=4):
      values = {"BRAKE_ON": brake_on, "BRAKE_ON_INV": brake_on_inv, "BRAKE_ON_2": brake_on_2, "BRAKE_ON_2_INV": brake_on_2_inv}
      valid = brake_on != brake_on_inv and brake_on_2 != brake_on_2_inv
      self._reset_safety_hooks()
      self.assertEqual(valid, self._rx(self.packer.make_can_msg_safety("PEDALS", 0, values)), values)

  def _user_gas_msg(self, gas):
    values = {"PEDAL_GAS": gas}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRZ_ACTIVE": enable}
    return self.packer.make_can_msg_safety("CRZ_CTRL", 0, values)

  def _button_msg(self, resume=False, cancel=False):
    values = {
      "CAN_OFF": cancel,
      "CAN_OFF_INV": (cancel + 1) % 2,
      "RES": resume,
      "RES_INV": (resume + 1) % 2,
    }
    return self.packer.make_can_msg_safety("CRZ_BTNS", 0, values)

  def test_buttons(self):
    # only cancel allows while controls not allowed
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertFalse(self._tx(self._button_msg(resume=True)))

    # do not block resume if we are engaged already
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertTrue(self._tx(self._button_msg(resume=True)))

  def test_no_body_cruise_engagement(self):
    # without openpilot longitudinal, engagement follows the radar's CRZ_CTRL, not the body's ACC_ACTIVE
    self._rx(self._buttons_msg(SET_P=1))
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._pedals_msg(acc_active=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(0, self.safety.safety_a.state.mazda_enable_button_window)

    self.safety.set_controls_allowed(True)
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._buttons_msg(CAN_OFF=1))
    self.assertTrue(self.safety.get_controls_allowed())

  def _buttons_msg(self, **pressed):
    values = {}
    for name in ("CAN_OFF", "SET_P", "SET_M", "RES"):
      values[name] = pressed.get(name, 0)
      values[f"{name}_INV"] = 1 - values[name]
    return self.packer.make_can_msg_safety("CRZ_BTNS", 0, values)

  def _pedals_msg(self, acc_active, brake=False):
    values = {"ACC_ACTIVE": acc_active, "BRAKE_ON": brake, "BRAKE_ON_INV": not brake, "BRAKE_ON_2": brake, "BRAKE_ON_2_INV": not brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)


def crz_info_inverted_sum(dat) -> int:
  # the STOPPING (byte 5, 0x04) and RESUME_UNLATCHING (byte 6, 0x40) bits are left out of the sum
  return 0xFF - ((sum(dat[:7]) - (dat[5] & 0x04) - (dat[6] & 0x40)) & 0xFF)


def crz_info_dat(accel_raw=8190, acc_active=False, set_allowed=False, armed=False, stopping=False, unlatch=False, ctr=0) -> bytearray:
  # ERROR_STATUS 1, STATIC_1 0x7FF, then ACCEL_CMD in 13 bits from byte 2 bit 1 to byte 4 bit 5
  dat = bytearray([0x01, 0xFF, 0xE0 | (accel_raw >> 11), (accel_raw >> 3) & 0xFF, (accel_raw & 0x7) << 5, 0, 0, 0])
  dat[4] |= (0x04 if set_allowed else 0) | (0x02 if acc_active else 0)
  dat[5] |= (0x80 if armed else 0) | (0x04 if stopping else 0)
  dat[6] |= (0x10 if stopping else 0) | (0x40 if unlatch else 0) | (ctr & 0xF)
  dat[7] = crz_info_inverted_sum(dat)
  return dat


# the radar's msgs with nothing in view, counter nibbles 0
RADAR_FRAMES = {
  0x499: bytes.fromhex("0008C00000000000"),
  0x361: bytes.fromhex("FFF7FEFE1FC00080"),
  0x362: bytes.fromhex("FFF7FEFE1FC78C80"),
  0x363: bytes.fromhex("FFF7FEFE1FC00000"),
  0x364: bytes.fromhex("FFF7FEFE1FC00000"),
  0x365: bytes.fromhex("FFF7FE7FFBFF3FC0"),
  0x366: bytes.fromhex("FFF7FE7FFBFF3FC0"),
}


class TestMazdaLongSafety(common.LongitudinalAccelSafetyTest, TestMazdaSafety):
  SAFETY_PARAM = MazdaSafetyFlags.LONG

  RADAR_BUSES = (0, 2)
  TX_MSGS = [[0x243, 0], [0x21d, 0], [0x09d, 0], [0x440, 0], [0x764, 0],
             *[[addr, bus] for addr in (0x21b, 0x21c, *RADAR_FRAMES) for bus in (0, 2)]]

  def _pcm_status_msg(self, enable):
    return self._pedals_msg(acc_active=enable)

  def _user_brake_msg(self, brake):
    # the body keeps cruise engaged in these frames, so only the brake decides
    return self._pedals_msg(acc_active=True, brake=brake)

  def _accel_msg(self, accel, bus=0):
    # below -4 m/s^2 the 13 bit field ends, which is out of the limits anyway
    return self._crz_info_msg(crz_info_dat(max(round(accel * 1024) + 4096, 0)), bus)

  def _crz_info_msg(self, dat, bus=0):
    return common.make_msg(bus, 0x21b, dat=bytes(dat))

  def _engage(self):
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._buttons_msg(SET_M=1))
    self._rx(self._pedals_msg(acc_active=True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_enable_control_allowed_from_cruise(self):
    for button in ("SET_P", "SET_M", "RES"):
      with self.subTest(button=button):
        self._reset_safety_hooks()
        self._rx(self._pedals_msg(acc_active=False))
        self._rx(self._buttons_msg(**{button: 1}))
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._pedals_msg(acc_active=True))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_no_body_cruise_engagement(self):
    pass

  def test_engagement_needs_a_button_press(self):
    # without a press, or with only other buttons, an ACC_ACTIVE rising edge doesn't engage
    for buttons in ({}, {"CAN_OFF": 1}):
      for idle in (0, 1, 30):
        with self.subTest(buttons=buttons, idle=idle):
          self._reset_safety_hooks()
          self._rx(self._buttons_msg(**buttons))
          for _ in range(idle):
            self._rx(self._buttons_msg())
          self._rx(self._pedals_msg(acc_active=False))
          self._rx(self._pedals_msg(acc_active=True))
          self.assertFalse(self.safety.get_controls_allowed())

  def test_button_window(self):
    # a press opens a window of 10 CRZ_BTNS msgs; each msg without a press closes it by one
    for idle in range(12):
      with self.subTest(idle=idle):
        self._reset_safety_hooks()
        self._rx(self._pedals_msg(acc_active=False))
        self._rx(self._buttons_msg(SET_M=1))
        for _ in range(idle):
          self._rx(self._buttons_msg())
        self.assertEqual(max(10 - idle, 0), self.safety.safety_a.state.mazda_enable_button_window)
        self._rx(self._pedals_msg(acc_active=True))
        self.assertEqual(idle < 10, self.safety.get_controls_allowed())

  def test_press_reloads_window(self):
    self._rx(self._buttons_msg(SET_P=1))
    for _ in range(9):
      self._rx(self._buttons_msg())
    self._rx(self._buttons_msg(RES=1))
    for _ in range(9):
      self._rx(self._buttons_msg())
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._pedals_msg(acc_active=True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_only_rising_edge_engages(self):
    # ACC_ACTIVE already high when the button is pressed: no edge, no engagement
    self._rx(self._pedals_msg(acc_active=True))
    self._rx(self._buttons_msg(SET_P=1))
    self._rx(self._pedals_msg(acc_active=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_window_expiry_keeps_engagement(self):
    self._engage()
    for _ in range(20):
      self._rx(self._buttons_msg())
      self._rx(self._pedals_msg(acc_active=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._pedals_msg(acc_active=False))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cancel_button_disengages(self):
    self._engage()
    self._rx(self._buttons_msg(CAN_OFF=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(0, self.safety.safety_a.state.mazda_enable_button_window)

    # ACC_ACTIVE held, or cycled, doesn't engage again without a new press
    self._rx(self._pedals_msg(acc_active=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._pedals_msg(acc_active=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def _rejoin_window(self):
    return self.safety.safety_a.state.mazda_rejoin_window

  def _res_tx(self):
    return self._tx(self._buttons_msg(RES=1))

  def test_rejoin_window_after_a_cruise_that_ended_by_itself(self):
    self._engage()
    for _ in range(1200):  # past the lockout a reset leaves none of anyway
      self._rx(self._pedals_msg(acc_active=True))
    self._rx(self._pedals_msg(acc_active=False))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(120, self._rejoin_window())
    self.assertTrue(self._res_tx())
    self.assertFalse(self._tx(self._buttons_msg(SET_P=1)))
    self.assertFalse(self._tx(self._buttons_msg(RES=1, SET_M=1)))
    # openpilot's RES isn't received, the rising edge engages on the window alone
    self._rx(self._pedals_msg(acc_active=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(0, self._rejoin_window())

  def test_rejoin_window_runs_out(self):
    self._engage()
    for _ in range(10):  # the driver's press is long past
      self._rx(self._buttons_msg())
    self._rx(self._pedals_msg(acc_active=False))
    for left in range(119, -1, -1):
      self._rx(self._pedals_msg(acc_active=False))
      self.assertEqual(left, self._rejoin_window())
      self.assertEqual(left > 0, self._res_tx())
    self._rx(self._pedals_msg(acc_active=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_rejoin_window_after_the_brake_or_cancel(self):
    # the brake in the frame the cruise ends with, before it, and in the window
    for brake_frames in (0, 1, 3):
      with self.subTest(brake_frames=brake_frames):
        self._reset_safety_hooks()
        self._rx(self._speed_msg(20))
        self._engage()
        for _ in range(brake_frames):
          self._rx(self._pedals_msg(acc_active=True, brake=True))
        self._rx(self._pedals_msg(acc_active=False, brake=True))
        self.assertEqual(0, self._rejoin_window())
        self.assertFalse(self._res_tx())
    self._reset_safety_hooks()
    self._engage()
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._pedals_msg(acc_active=False, brake=True))
    self.assertEqual(0, self._rejoin_window())
    for when in ("before", "in the window"):
      with self.subTest(cancel=when):
        self._reset_safety_hooks()
        self._engage()
        if when == "before":
          self._rx(self._buttons_msg(CAN_OFF=1))
        self._rx(self._pedals_msg(acc_active=False))
        if when != "before":
          self._rx(self._buttons_msg(CAN_OFF=1))
        self.assertEqual(0, self._rejoin_window())
        self.assertFalse(self._res_tx())
        self._rx(self._pedals_msg(acc_active=True))
        self.assertFalse(self.safety.get_controls_allowed())

  def test_no_rejoin_window_without_controls(self):
    # a cruise that never was openpilot's
    self._rx(self._pedals_msg(acc_active=True))
    self._rx(self._pedals_msg(acc_active=False))
    self.assertEqual(0, self._rejoin_window())
    self.assertFalse(self._res_tx())

  def test_rejoin_lockout(self):
    self._engage()
    self._rx(self._pedals_msg(acc_active=False))
    self._rx(self._pedals_msg(acc_active=True))  # rejoined, 1 msg into the lockout
    self.assertTrue(self.safety.get_controls_allowed())
    for _ in range(997):
      self._rx(self._pedals_msg(acc_active=True))
    self._rx(self._pedals_msg(acc_active=False))  # the 999th msg after the window opened
    self.assertEqual(0, self._rejoin_window())
    self.assertFalse(self._res_tx())
    self._engage()
    self._rx(self._pedals_msg(acc_active=True))
    self._rx(self._pedals_msg(acc_active=False))
    self.assertEqual(120, self._rejoin_window())

  def test_cancel_with_enable_button(self):
    # a frame with both CAN_OFF and SET still cancels
    self._engage()
    self._rx(self._buttons_msg(CAN_OFF=1, SET_P=1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_crz_ctrl_ignored(self):
    # the radar's CRZ_CTRL neither engages nor disengages
    self._rx(self._buttons_msg(SET_P=1))
    self._rx(TestMazdaSafety._pcm_status_msg(self, False))
    self._rx(TestMazdaSafety._pcm_status_msg(self, True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(True)
    self._rx(TestMazdaSafety._pcm_status_msg(self, False))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_rx_checks_valid_without_crz_ctrl(self):
    for _, _, build in self._rx_check_builders():
      self._rx(build())
    self.assertTrue(self.safety.safety_config_valid())
    self.assertNotIn(0x21c, [m.addr for _, m, _ in self._rx_check_builders()])

  def test_accel_limits_both_buses(self):
    for bus in self.RADAR_BUSES:
      for accel_raw, allowed in ((-3585, False), (-3584, True), (0, True), (2048, True), (2049, False)):
        for controls_allowed in (True, False):
          with self.subTest(bus=bus, accel_raw=accel_raw, controls_allowed=controls_allowed):
            self.safety.set_controls_allowed(controls_allowed)
            msg = self._crz_info_msg(crz_info_dat(accel_raw + 4096), bus)
            self.assertEqual(allowed and (controls_allowed or accel_raw == 0), self._tx(msg))

  def test_accel_gas_pressed(self):
    # a command needs longitudinal allowed, gas pressed only allows the inactive accel
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._tx(self._crz_info_msg(crz_info_dat(4096 + 100))))
    self.assertTrue(self._tx(self._crz_info_msg(crz_info_dat(4096, acc_active=True))))

  def test_acc_active_needs_controls(self):
    for bus in self.RADAR_BUSES:
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        dat = crz_info_dat(4096, acc_active=True, set_allowed=True, armed=True)
        self.assertEqual(controls_allowed, self._tx(self._crz_info_msg(dat, bus)))
        # the stop bits alone need no controls, ACCEL_CMD decides
        dat = crz_info_dat(4096, stopping=True, unlatch=True)
        self.assertTrue(self._tx(self._crz_info_msg(dat, bus)))

  def test_standby_shapes(self):
    # the stock not-engaged frames are allowed byte exactly, whatever controls_allowed is
    for bus, controls_allowed, set_allowed, armed, ctr in itertools.product(self.RADAR_BUSES, (True, False), (True, False),
                                                                          (True, False), range(16)):
      self.safety.set_controls_allowed(controls_allowed)
      dat = crz_info_dat(set_allowed=set_allowed, armed=armed, ctr=ctr)
      self.assertTrue(self._tx(self._crz_info_msg(dat, bus)), dat.hex())

    self.safety.set_controls_allowed(False)
    self.assertEqual(bytes.fromhex("01FFE3FFC000005D"), crz_info_dat())

  def test_standby_shape_strict(self):
    # anything else is decoded as a command and blocked out of the limits even with controls, unless it's no command:
    # raw 8190, cruise off, no stop or unlatch bits, a valid checksum
    self.safety.set_controls_allowed(True)
    standby = crz_info_dat(set_allowed=True, armed=True, ctr=5)
    self.assertTrue(self._tx(self._crz_info_msg(standby)))

    variants = []
    for byte in range(7):
      for bit in range(8):
        dat = bytearray(standby)
        dat[byte] ^= 1 << bit
        # ACC_SET_ALLOWED, NEW_SIGNAL_7 and the counter are allowed to vary
        if (byte, 1 << bit) in ((4, 0x04), (5, 0x80)) or (byte == 6 and bit < 4):
          continue
        dat[7] = crz_info_inverted_sum(dat)
        variants.append(dat)
    for bit in range(8):
      dat = bytearray(standby)
      dat[7] ^= 1 << bit  # bad checksum
      variants.append(dat)
    # one off from a carry in the checksum's byte sum
    variants.append(bytearray(standby[:7]) + bytes([(standby[7] + 0x01) & 0xFF]))

    for dat in variants:
      with self.subTest(dat=dat.hex()):
        accel_raw = ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)
        command_allowed = -3584 <= accel_raw - 4096 <= 2048
        no_command = (accel_raw == 8190 and not dat[4] & 0x02 and not dat[5] & 0x04 and not dat[6] & 0x50 and
                      dat[7] == crz_info_inverted_sum(dat))
        self.assertEqual(command_allowed or no_command, self._tx(self._crz_info_msg(dat)))

  def test_no_command_sentinel(self):
    # the radar's AEB pulse as logged (status 0x8D, bits 44 and 53), ACCEL_CMD raw 8190 with cruise off: no command,
    # so allowed whatever controls_allowed is
    pulse = [bytes.fromhex("8dffe3ffc4902f0e"), bytes.fromhex("8dffe3ffc0902021"), bytes.fromhex("8dffe3ffc0802d24")]
    for bus, controls_allowed, dat in itertools.product(self.RADAR_BUSES, (True, False), pulse):
      with self.subTest(bus=bus, controls_allowed=controls_allowed, dat=dat.hex()):
        self.safety.set_controls_allowed(controls_allowed)
        self.assertTrue(self._tx(self._crz_info_msg(dat, bus)))

    self.safety.set_controls_allowed(True)
    for name, change in (("cruise on", lambda d: d.__setitem__(4, d[4] | 0x02)),
                         ("STOPPING", lambda d: d.__setitem__(5, d[5] | 0x04)),
                         ("STOPPING_2", lambda d: d.__setitem__(6, d[6] | 0x10)),
                         ("RESUME_UNLATCHING", lambda d: d.__setitem__(6, d[6] | 0x40)),
                         ("raw 8189", lambda d: d.__setitem__(4, (d[4] & 0x1F) | (5 << 5)))):
      with self.subTest(name=name):
        dat = bytearray(pulse[0])
        change(dat)
        dat[7] = crz_info_inverted_sum(dat)
        self.assertFalse(self._tx(self._crz_info_msg(dat)))
    with self.subTest(name="bad checksum"):
      dat = bytearray(pulse[0])
      dat[7] ^= 0x01
      self.assertFalse(self._tx(self._crz_info_msg(dat)))

  def test_crz_ctrl(self):
    for bus in self.RADAR_BUSES:
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        armed_idle = bytes.fromhex("02010F0000000000")
        engaged = bytes.fromhex("0A010F0000001000")
        self.assertTrue(self._tx(common.make_msg(bus, 0x21c, dat=armed_idle)))
        self.assertEqual(controls_allowed, self._tx(common.make_msg(bus, 0x21c, dat=engaged)))
        # only CRZ_ACTIVE needs controls
        self.assertTrue(self._tx(common.make_msg(bus, 0x21c, dat=b"\xF7" + b"\xFF" * 7)))

  def test_radar_frames(self):
    for (addr, frame), bus, controls_allowed in itertools.product(RADAR_FRAMES.items(), self.RADAR_BUSES, (True, False)):
      self.safety.set_controls_allowed(controls_allowed)
      for counter in range(16):
        dat = bytearray(frame)
        dat[7] |= counter
        # tracks have a counter in the low nibble of byte 7, 0x499 has none
        should_tx = addr != 0x499 or counter == 0
        self.assertEqual(should_tx, self._tx(common.make_msg(bus, addr, dat=bytes(dat))), (hex(addr), bus, counter))

      # every other bit is fixed
      for byte in range(8):
        for bit in range(4 if byte == 7 else 0, 8):
          dat = bytearray(frame)
          dat[byte] ^= 1 << bit
          self.assertFalse(self._tx(common.make_msg(bus, addr, dat=bytes(dat))), (hex(addr), bus, byte, bit))

  def test_no_radar_objects(self):
    occupied = bytes.fromhex("0A4000001C000000")
    for addr in RADAR_FRAMES:
      for bus in self.RADAR_BUSES:
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(common.make_msg(bus, addr, dat=occupied)), hex(addr))

  def test_radar_uds(self):
    allowed = ("023E8000", "02100100", "02100200")
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for req in allowed:
        dat = bytes.fromhex(req) + bytes(4)
        self.assertTrue(self._tx(common.make_msg(0, 0x764, dat=dat)), req)
        self.assertFalse(self._tx(common.make_msg(2, 0x764, dat=dat)), req)
        # zero padded only
        for byte in range(3, 8):
          padded = bytearray(dat)
          padded[byte] = 0x55
          self.assertFalse(self._tx(common.make_msg(0, 0x764, dat=bytes(padded))), (req, byte))

      blocked = ("02100300", "02270100", "03100200", "033E8000", "023E0000", "021E8000", "02100000",
                 "02000100", "02103E00", "023E0100", "02108000", "01100200")
      for req in blocked:
        self.assertFalse(self._tx(common.make_msg(0, 0x764, dat=bytes.fromhex(req) + bytes(4))), req)


class TestMazdaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(8)
  IGNITION_ON_VALUES = {6}  # 0x9E byte 0 high 3 bits

  def _ignition_msg(self, value, counter=None, bus=0):
    return make_msg(bus, 0x9E, dat=bytes([value << 5]) + b"\x00" * 7)


if __name__ == "__main__":
  unittest.main()

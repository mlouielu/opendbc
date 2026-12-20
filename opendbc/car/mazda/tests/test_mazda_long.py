import unittest

from opendbc.can import CANPacker
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.radar_probe import PROBE_TESTS
from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.mazda.carcontroller import LEAD_NO_LEVEL, LEAD_STANDSTILL_LEVEL
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.radar_takeover import RadarState, UDS_DEFAULT_SESSION, UDS_PROGRAMMING_SESSION, UDS_TESTER_PRESENT
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState

RADAR_MSGS = {0x21b, 0x21c, 0x499, 0x361, 0x362, 0x363, 0x364, 0x365, 0x366}


class MazdaCar:
  """A CX-5 2022 on the bus around the car interface: the body, the camera and a stock radar that answers
  session requests like the real one"""
  def __init__(self, alpha_long=True):
    self.CP = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], alpha_long, False, False)
    self.CI = CarInterface(self.CP)
    self.packer = CANPacker("mazda_2017")
    self.frame = 0

    self.radar_talking = True
    self.main_on = True
    self.acc_active = False
    self.brake = False
    self.gas = False
    self.speed_kph = 0.
    self.body_hold = False
    self.camera_booting = False
    self.stock_aeb = False  # the camera's AEB_NOT_ENGAGED drops
    self.sbs_setting: int | None = 2  # the camera's SBS_SCBC, None before its first CAM_SETTINGS
    self.radar_accel = -0.3  # the radar's own ACCEL_CMD while its MRCC is engaged

    self.sends: list[tuple[int, int, bytes, int]] = []  # (frame, addr, dat, bus)
    self.CS = None
    self.actuators = None
    self.pending: list[tuple[int, str]] = []
    self.events: list[tuple[int, str]] = []  # (frame, what the radar did)

  def rx_msgs(self):
    p, f = self.packer, self.frame
    msgs = [
      p.make_can_msg("ENGINE_DATA", 0, {"SPEED": self.speed_kph, "PEDAL_GAS": 10 if self.gas else 0}),
      p.make_can_msg("WHEEL_SPEEDS", 0, {k: self.speed_kph for k in ("FL", "FR", "RL", "RR")}),
      p.make_can_msg("STEER", 0, {}),
      p.make_can_msg("STEER_RATE", 0, {}),
      p.make_can_msg("STEER_TORQUE", 0, {}),
      p.make_can_msg("BLINK_INFO", 0, {}),
      p.make_can_msg("GEAR", 0, {"GEAR": 4, "BRAKE_HOLD": self.body_hold}),
      p.make_can_msg("EPB", 0, {"HOLD_STATE": 3 if self.body_hold else 2}),
      p.make_can_msg("SEATBELT", 0, {"DRIVER_SEATBELT": 1}),
      p.make_can_msg("DOORS", 0, {}),
      p.make_can_msg("BSM", 0, {}),
      p.make_can_msg("CRZ_EVENTS", 0, {"CRZ_SPEED": 50}),
      p.make_can_msg("CAM_LKAS", 2, {}),
      p.make_can_msg("CAM_PEDESTRIAN", 2, {"AEB_NOT_ENGAGED": not self.stock_aeb}),
    ]
    if self.sbs_setting is not None and f % 10 == 0:
      msgs.append(p.make_can_msg("CAM_SETTINGS", 2, {"SBS_SCBC": self.sbs_setting}))
    if f % 10 == 0:
      msgs.append(p.make_can_msg("CRZ_BTNS", 0, {}))
    if f % 2 == 0:
      msgs.append(p.make_can_msg("PEDALS", 0, {"ACC_OFF": self.main_on and not self.acc_active, "ACC_ACTIVE": self.acc_active,
                                                "BRAKE_ON": self.brake, "BRAKE_ON_INV": not self.brake}))
      if self.radar_talking:
        msgs.append(mazdacan.create_crz_info(p, 0, f // 2, self.acc_active, self.main_on, self.brake, self.radar_accel, False, False))
        msgs.append(p.make_can_msg("CRZ_CTRL", 0, {"CRZ_ACTIVE": self.acc_active, "CRZ_AVAILABLE": self.main_on}))
      # the camera's, every 20 ms, bytes 6-7 alternating as while it sees a close object
      msgs.append((0x21d, bytes.fromhex("52124B0C402AD294" if f % 4 else "52124B0C402AD6B5"), 2))
    if f % 50 == 0:
      msgs.append(p.make_can_msg("CAM_LANEINFO", 2, {"NO_ERR_BIT": self.camera_booting}))
    for at, event in [e for e in self.pending if e[0] <= f]:
      self.pending.remove((at, event))
      self.events.append((f, event))
      if event == "ack_programming":
        msgs.append((0x76c, bytes.fromhex("065002003201F400"), 0))
      elif event == "silence":
        self.radar_talking = False
      elif event == "talk":
        self.radar_talking = True
    return msgs

  def step(self, n=1, **cc):
    for _ in range(n):
      msgs = self.rx_msgs()
      # the panda's echoes of openpilot's own msgs come back with another source
      msgs += [(addr, dat, bus + 128) for f, addr, dat, bus in self.sends if f == self.frame - 1]
      nanos = int(self.frame * DT_CTRL * 1e9)
      self.CS = self.CI.update([(nanos, msgs)])
      self.actuators, sends = self.CI.apply(self.cc(**cc), nanos)
      for addr, dat, bus in sends:
        self.sends.append((self.frame, addr, dat, bus))
        if addr == 0x764 and dat == UDS_PROGRAMMING_SESSION:
          self.pending += [(self.frame + 1, "ack_programming"), (self.frame + 2, "silence")]
        elif addr == 0x764 and dat == UDS_DEFAULT_SESSION:
          self.pending.append((self.frame + 9, "talk"))
      self.frame += 1
    return self.CS

  def cc(self, enabled=None, long_active=None, accel=0., stopping=False, cancel=False, resume=False, lead=False):
    CC = structs.CarControl()
    CC.enabled = self.CS.cruiseState.enabled if enabled is None else enabled
    CC.longActive = CC.enabled and not self.gas if long_active is None else long_active
    CC.actuators.accel = accel
    CC.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
    CC.cruiseControl.cancel = cancel
    CC.cruiseControl.resume = resume
    CC.hudControl.leadVisible = lead
    CC.hudControl.leadDistanceBars = 2
    return CC.as_reader()

  def sent(self, addr, bus=None, since=0, dat=None):
    return [s for s in self.sends if s[1] == addr and s[0] >= since and (bus is None or s[3] == bus) and (dat is None or s[2] == dat)]

  @property
  def radar(self):
    return self.CI.CS.radar


class TestMazdaLongitudinal(unittest.TestCase):
  def own(self, car):
    for _ in range(400):
      car.step()
      if car.radar.owned:
        return
    self.fail("not owned")

  def test_params(self):
    CP = MazdaCar().CP
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertTrue(CP.alphaLongitudinalAvailable)
    self.assertTrue(CP.pcmCruise)
    self.assertFalse(CP.radarUnavailable)
    self.assertEqual(-1.0, CP.stopAccel)
    self.assertAlmostEqual(0.7, CP.longitudinalActuatorDelay, places=5)
    self.assertEqual(MazdaSafetyFlags.LONG, CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.LONG)

    for candidate in CAR:
      if candidate != CAR.MAZDA_CX5_2022:
        CP = CarInterface.get_params(candidate, gen_empty_fingerprint(), [], True, False, False)
        self.assertFalse(CP.openpilotLongitudinalControl, candidate)
        self.assertTrue(CP.radarUnavailable, candidate)

  def test_alpha_long_off(self):
    car = MazdaCar(alpha_long=False)
    self.assertFalse(car.CP.openpilotLongitudinalControl)
    self.assertEqual(0, car.CP.safetyConfigs[0].safetyParam)
    car.acc_active = True
    cs = car.step(500)
    self.assertEqual([], [s for s in car.sends if s[1] == 0x764 or s[1] in RADAR_MSGS])
    # cruise state from the radar's CRZ_CTRL, as before
    self.assertTrue(cs.cruiseState.enabled)
    self.assertTrue(cs.cruiseState.available)
    self.assertTrue(car.CI.CC.radar_released)
    self.assertFalse(car.CI.CC.radar_release_timed_out)

  def test_takeover(self):
    car = MazdaCar()
    cs = car.step(100)
    self.assertTrue(cs.canValid)
    self.assertTrue(cs.cruiseState.available)
    self.assertFalse(cs.cruiseState.enabled)
    self.own(car)
    start = car.frame
    cs = car.step(100)
    self.assertTrue(cs.canValid)  # CRZ_INFO and CRZ_CTRL are gone
    self.assertFalse(cs.accFaulted)
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_PROGRAMMING_SESSION)))

    # CRZ_INFO and CRZ_CTRL at 50 Hz, the rest at 10 Hz, on both buses
    for bus in (0, 2):
      self.assertEqual(50, len(car.sent(0x21b, bus, start)))
      self.assertEqual(50, len(car.sent(0x21c, bus, start)))
      for addr in RADAR_MSGS - {0x21b, 0x21c}:
        self.assertEqual(10, len(car.sent(addr, bus, start)), hex(addr))
    self.assertEqual(2, len(car.sent(0x764, 0, start, UDS_TESTER_PRESENT)))
    self.assertEqual([], car.sent(0x764, 2))

    # the counters are shared by both buses
    crz_info = car.sent(0x21b, since=start)
    self.assertEqual(crz_info[0][2][6] & 0xF, crz_info[1][2][6] & 0xF)
    self.assertEqual((crz_info[0][2][6] + 1) & 0xF, crz_info[2][2][6] & 0xF)

  def test_frames_start_with_ownership(self):
    car = MazdaCar()
    for _ in range(300):
      car.step()
      if car.radar.state == RadarState.OWNED:
        break
    self.assertEqual(car.frame - 1, car.sends[-1][0])
    self.assertTrue(car.sent(0x21b, 0, car.frame - 1))

  def test_stock_engagement_not_adopted(self):
    car = MazdaCar()
    car.acc_active = True
    car.step(300)
    self.assertEqual([], car.sent(0x764))  # not under an engaged stock MRCC

    # the driver cancels, openpilot takes over, the driver engages again
    car.acc_active = False
    self.own(car)
    cs = car.step(50)
    self.assertFalse(cs.cruiseState.enabled)
    car.acc_active = True
    cs = car.step(2)
    self.assertTrue(cs.cruiseState.enabled)

  def test_stock_mrcc_engages_openpilot_after_release(self):
    car = MazdaCar()
    car.acc_active = True
    self.assertTrue(car.step(4).cruiseState.enabled)  # never taken over

    car.acc_active = False
    self.own(car)
    car.step(100)
    car.CI.CC.radar_release_requested = True
    for _ in range(1500):
      car.step()
      if car.CI.CC.radar_released:
        break
    self.assertTrue(car.CI.CC.radar_released)
    self.assertFalse(car.CS.cruiseState.enabled)
    # the driver engages the radar's own MRCC: openpilot steers with it
    car.acc_active = True
    cs = car.step(4)
    self.assertTrue(cs.cruiseState.enabled)
    self.assertFalse(cs.accFaulted)
    self.assertEqual([], [s for s in car.sends if s[0] >= car.frame - 4 and s[1] in RADAR_MSGS])

  def test_engagement_before_ownership_blocked(self):
    car = MazdaCar()
    car.step(101)
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_PROGRAMMING_SESSION)))
    # SET pressed once the radar went quiet, before it counts as owned
    car.step(10)
    self.assertFalse(car.radar.owned)
    car.acc_active = True
    for _ in range(200):
      cs = car.step()
      self.assertFalse(cs.cruiseState.enabled)
    self.assertTrue(car.radar.owned)
    car.acc_active = False
    car.step(2)
    car.acc_active = True
    self.assertTrue(car.step(2).cruiseState.enabled)

  def test_cruise_standstill(self):
    car = MazdaCar()
    self.own(car)
    msgs = car.packer.make_can_msg("PEDALS", 0, {"STANDSTILL": 1, "ACC_OFF": 1, "BRAKE_ON_INV": 1})
    nanos = int(car.frame * DT_CTRL * 1e9)
    cs = car.CI.update([(nanos, [msgs])])
    self.assertFalse(cs.cruiseState.standstill)
    self.assertTrue(cs.standstill)

  def test_main_switch(self):
    car = MazdaCar()
    self.assertTrue(car.step(20).cruiseState.available)
    car.main_on = False
    car.step(18)  # 9 samples
    self.assertTrue(car.CS.cruiseState.available)
    car.step(2)
    self.assertFalse(car.CS.cruiseState.available)

  def test_engaged_frames(self):
    car = MazdaCar()
    self.own(car)
    car.speed_kph = 30.
    car.step(10)
    car.acc_active = True
    car.step(4)
    self.assertTrue(car.CS.cruiseState.enabled)
    start = car.frame
    car.step(4, accel=0.)
    dat = car.sent(0x21b, 0, start)[-1][2]
    self.assertEqual(bytes.fromhex("01FFE200068000"), dat[:4] + dat[4:5] + dat[5:6] + bytes([dat[6] & 0xF0]))
    ctrl = car.sent(0x21c, 2, start)[-1][2]
    self.assertEqual(0x0A, ctrl[0])
    self.assertEqual(0x10, ctrl[6] & 0x10)

  def test_gas_override(self):
    car = MazdaCar()
    self.own(car)
    car.speed_kph = 30.
    car.acc_active = True
    car.step(10, accel=1.0)
    car.gas = True
    start = car.frame
    car.step(10, accel=-2.0)
    for _, _, dat, _ in car.sent(0x21b, since=start + 1):
      self.assertEqual(0x02, dat[4] & 0x02)  # ACC_ACTIVE stays
      self.assertEqual(4096, ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5))
    self.assertEqual(0., car.actuators.accel)

  def test_the_cameras_tsr_object_goes_to_the_car_frame_for_frame(self):
    for long in (True, False):
      with self.subTest(openpilot_longitudinal=long):
        car = MazdaCar(alpha_long=long)
        car.step(100)
        sent = [dat.hex().upper() for _, _, dat, _ in car.sent(0x21d, bus=0)]
        self.assertEqual(["52124B0C402AD6B5", "52124B0C402AD294"] * 25, sent)

  def test_body_hold(self):
    car = MazdaCar()
    self.own(car)
    car.acc_active = True
    car.step(4)
    car.step(100, accel=-1.0, stopping=True)
    dat = car.sent(0x21b)[-1][2]
    self.assertEqual(0x04, dat[5] & 0x04)
    car.body_hold = True
    start = car.frame
    car.step(10, accel=-1.0, stopping=True)
    for _, _, dat, _ in car.sent(0x21b, since=start + 4):
      self.assertEqual(0, dat[5] & 0x04)
      self.assertEqual(4095, ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5))
    for _, _, dat, _ in car.sent(0x21c, since=start + 4):
      self.assertEqual(0, dat[6] & 0x10)

  def test_radar_returns(self):
    car = MazdaCar()
    self.own(car)
    car.acc_active = True
    car.step(4)
    self.assertTrue(car.CS.cruiseState.enabled)
    car.radar_talking = True
    car.pending.clear()
    start = car.frame
    cs = car.step(2)
    self.assertTrue(cs.accFaulted)
    self.assertFalse(cs.cruiseState.enabled)
    self.assertEqual([], [s for s in car.sends if s[0] > start and s[1] in RADAR_MSGS])

  def test_cancel(self):
    car = MazdaCar()
    car.acc_active = True
    car.step(200, enabled=False, cancel=True)
    self.assertEqual([], car.sent(0x09d))  # the driver's own MRCC before the first silencing

    car.acc_active = False
    self.own(car)
    car.acc_active = True
    car.step(4)
    start = car.frame
    car.step(60, cancel=True)
    cancels = [f - start for f, *_ in car.sent(0x09d, since=start)]
    self.assertEqual([19, 29, 39, 49, 59], cancels)
    self.assertTrue(all(dat[0] == 0x01 for _, _, dat, _ in car.sent(0x09d)))

  def test_no_resume_button(self):
    car = MazdaCar()
    self.own(car)
    car.acc_active = True
    car.step(500, resume=True)
    self.assertEqual([], car.sent(0x09d))

  def test_shutdown_release(self):
    car = MazdaCar()
    self.own(car)
    car.step(100)
    CC = car.CI.CC
    self.assertFalse(CC.radar_released)
    CC.radar_release_requested = True
    for _ in range(1500):
      car.step()
      if CC.radar_released or CC.radar_release_timed_out:
        break
    self.assertTrue(CC.radar_released)
    self.assertFalse(CC.radar_release_timed_out)
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_DEFAULT_SESSION)))
    self.assertFalse(car.CS.accFaulted)

  def test_lead_hysteresis(self):
    car = MazdaCar()
    self.own(car)

    def has_lead():
      return bool(car.sent(0x21c, 0)[-1][2][2] & 0x80)  # RADAR_HAS_LEAD, bit 23

    car.step(48, lead=True)
    self.assertFalse(has_lead())
    car.step(4, lead=True)
    self.assertTrue(has_lead())
    car.step(5, lead=False)
    car.step(30, lead=True)  # a short dropout doesn't hide it
    car.step(98, lead=False)
    self.assertTrue(has_lead())
    car.step(4, lead=False)
    self.assertFalse(has_lead())

  def test_lead_distance_sent(self):
    car = MazdaCar()
    self.own(car)
    sigs = car.packer.dbc.name_to_msg["CRZ_CTRL"].sigs

    def distance():
      return sigs["RADAR_LEAD_RELATIVE_DISTANCE"].get_raw_value(car.sent(0x21c, 0)[-1][2])

    car.step(60, lead=True)
    self.assertEqual(LEAD_STANDSTILL_LEVEL, distance())  # stopped behind it
    car.speed_kph = 50.
    car.step(10, lead=True)
    self.assertEqual(LEAD_NO_LEVEL, distance())  # no level given
    for level in (1, 4, 5):
      car.CI.CC.lead_distance_level = level
      car.step(2, lead=True)
      self.assertEqual(level, distance())
    car.step(110, lead=False)
    self.assertEqual(0, distance())

  def test_moving_takeover_cancels_stock_cruise(self):
    car = MazdaCar()
    car.speed_kph = 40.
    car.acc_active = True
    car.CI.CC.radar_release_requested = True
    car.CI.CC.moving_takeover_max_kph = 60.
    car.step(300)
    self.assertEqual([], car.sent(0x09d))  # the radar stays stock: its MRCC is left alone

    car.CI.CC.radar_release_requested = False
    start = car.frame
    car.step(30)
    cancels = car.sent(0x09d, since=start)
    self.assertEqual(3, len(cancels))  # 10 Hz
    self.assertTrue(all(dat[0] == 0x01 for _, _, dat, _ in cancels))
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))  # not while it is engaged

    # the MRCC ends: the takeover goes ahead and the cancels stop
    car.acc_active = False
    car.step(5)
    start = car.frame
    car.step(30)
    self.assertEqual([], car.sent(0x09d, since=start))
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_PROGRAMMING_SESSION)))

  def test_handback_while_engaged_cancels_first(self):
    car = MazdaCar()
    self.own(car)
    car.speed_kph = 50.
    car.acc_active = True  # openpilot drives on the silenced radar
    car.step(10)
    self.assertTrue(car.CS.cruiseState.enabled)

    car.CI.CC.radar_release_requested = True
    start = car.frame
    car.step(30)
    cancels = car.sent(0x09d, since=start)
    self.assertEqual(3, len(cancels))  # 10 Hz
    self.assertTrue(all(dat[0] == 0x01 for _, _, dat, _ in cancels))
    self.assertEqual([], car.sent(0x764, since=start, dat=UDS_DEFAULT_SESSION))  # not under the engaged cruise
    self.assertTrue(car.radar.owned)

    # cruise ends: the cancels stop and the radar is released
    car.acc_active = False
    car.step(5)
    start = car.frame
    car.step(30)
    self.assertEqual([], car.sent(0x09d, since=start))
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_DEFAULT_SESSION)))

  def test_no_cancel_at_standstill(self):
    car = MazdaCar()
    car.acc_active = True  # the radar's MRCC holds the car at a stop
    car.CI.CC.moving_takeover_max_kph = 60.
    car.step(300)
    self.assertEqual([], car.sent(0x09d))

  def test_moving_takeover_attribute(self):
    car = MazdaCar()
    car.speed_kph = 40.
    car.step(300)
    self.assertEqual([], car.sent(0x764))
    car.CI.CC.moving_takeover_max_kph = 60.
    car.step()
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_PROGRAMMING_SESSION)))


class TestRadarProbe(unittest.TestCase):
  """radar_probe.py on the car: the driver's MRCC drives, the radar stays stock, and a copy of its frame goes out"""
  def probing_car(self, speed_kph=60.):
    car = MazdaCar()
    car.acc_active = True
    car.speed_kph = speed_kph
    car.CI.CC.radar_probe_enabled = True
    car.CI.CC.radar_release_requested = True  # as card sets it while probing: the radar keeps the bus
    return car

  def test_copies_of_the_radar_frame_with_the_counter_under_test(self):
    car = self.probing_car()
    car.step(450)
    # never asked to be quiet; a release request while stock sends the radar one defaultSession request, as always
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))
    probes = car.sent(0x21b, bus=0)
    self.assertEqual(5, len(probes))
    for (f, _, dat, _), (_, offset) in zip(probes, PROBE_TESTS[:5], strict=True):
      self.assertEqual(0, f % 2)  # the frame the radar's frame came in
      radar_counter = (f // 2) % 16
      self.assertEqual((radar_counter + offset) % 16, dat[6] & 0x0F)
      # ACCEL_CMD -0.3 shifted by 0.05, the rest as the radar sent it
      self.assertEqual(3789 + 51, ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5))
      self.assertTrue(dat[4] & 0x02)  # ACC_ACTIVE
      self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])
    self.assertEqual(100, probes[1][0] - probes[0][0])
    self.assertEqual([], car.sent(0x21b, bus=2))

  def test_the_race_and_the_duplicates_follow(self):
    car = self.probing_car()
    car.step(720)
    sent = car.sent(0x21b, bus=0)
    self.assertEqual(5 + 5 + 10, len(sent))
    race, dup = sent[5:10], sent[10:]
    base = sent[0][0]  # the first frame the probe was allowed, once the car state is valid
    self.assertEqual([base + 500 + 2 * i for i in range(5)], [f for f, *_ in race])  # one per radar frame
    for f, _, dat, _ in race:
      self.assertEqual((f // 2 + 1) % 16, dat[6] & 0x0F)
    self.assertEqual(list(range(base + 608, base + 618)), [f for f, *_ in dup])  # every control frame, a second later
    for f, _, dat, _ in dup:
      self.assertEqual((f // 2 + 1) % 16, dat[6] & 0x0F)  # the latest radar frame's counter + 1
      self.assertEqual(3789 + 51, ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5))

  def test_only_while_the_radar_drives_at_speed(self):
    car = self.probing_car(speed_kph=20.)
    car.step(300)
    self.assertEqual([], car.sent(0x21b))
    car.speed_kph = 60.
    car.step(300)
    self.assertEqual(3, len(car.sent(0x21b)))
    car.acc_active = False  # the driver cancelled: nothing to copy
    car.step(300)
    self.assertEqual(3, len(car.sent(0x21b)))

  def test_off_by_default(self):
    car = MazdaCar()
    car.acc_active = True
    car.speed_kph = 60.
    car.step(300)
    self.assertEqual([], car.sent(0x21b))


class TestRadarInterface(unittest.TestCase):
  """the stock radar's track slots as radar points, there while the radar is alive"""
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], True, False, False)
    self.RI = CarInterface.RadarInterface(self.CP)
    self.packer = CANPacker("mazda_radar")
    self.frame = 0

  def step(self, n, tracks=None):
    """n control frames, the radar's four slots every tenth. tracks: {slot: (DIST_OBJ, ANG_OBJ, RELV_OBJ)}, the rest
    empty, or None for a silent radar. Returns the radar data published"""
    out = []
    for _ in range(n):
      msgs = []
      if tracks is not None and self.frame % 10 == 0:
        for i in range(1, 5):
          dist, ang, relv = tracks.get(i, (255.9375, 31.96875, -0.0625))
          msgs.append(self.packer.make_can_msg(f"RADAR_TRACK_36{i}", 0, {"DIST_OBJ": dist, "ANG_OBJ": ang, "RELV_OBJ": relv}))
      rd = self.RI.update([(int(self.frame * DT_CTRL * 1e9), msgs)])
      if rd is not None:
        out.append(rd)
      self.frame += 1
    return out

  def test_points_at_20hz_from_the_slots_in_use(self):
    out = self.step(100, {1: (50., 0., -2.), 3: (40., 30., 1.)})
    self.assertEqual(20, len(out))
    ahead, right = out[-1].points
    self.assertAlmostEqual(50., ahead.dRel, places=3)
    self.assertAlmostEqual(0., ahead.yRel, places=3)
    self.assertAlmostEqual(-2., ahead.vRel, places=3)
    self.assertAlmostEqual(34.641, right.dRel, places=2)
    self.assertAlmostEqual(-20., right.yRel, places=2)
    self.assertNotEqual(ahead.trackId, right.trackId)
    self.assertEqual({ahead.trackId, right.trackId}, {p.trackId for rd in out[1:] for p in rd.points})  # ids held
    for rd in out:
      self.assertFalse(rd.errors.canError or rd.errors.radarFault or rd.errors.radarUnavailableTemporary)

  def test_nothing_in_view(self):
    out = self.step(100, {})
    self.assertEqual(20, len(out))
    self.assertTrue(all(len(rd.points) == 0 for rd in out))

  def test_a_silenced_radar_is_no_points_and_no_error(self):
    self.step(100, {1: (50., 0., -2.)})
    out = self.step(100, None)
    self.assertEqual(20, len(out))  # radard keeps getting its 20 Hz
    self.assertEqual(0, len(out[-1].points))
    self.assertFalse(out[-1].errors.canError)
    self.assertFalse(out[-1].errors.radarUnavailableTemporary)
    # and its tracks are back when it is
    out = self.step(100, {1: (30., 0., 0.)})
    self.assertEqual(1, len(out[-1].points))

  def test_openpilots_own_empty_tracks_arent_read(self):
    # what openpilot sends in the silenced radar's place comes back from the panda with another source
    msgs = [(addr, dat, bus + 128) for addr, dat, bus in mazdacan.create_radar_msgs(0, 0)]
    for f in range(100):
      rd = self.RI.update([(int(f * DT_CTRL * 1e9), msgs)])
    self.assertEqual(0, len(rd.points))

  def test_without_openpilot_longitudinal_there_is_no_parser(self):
    CP = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], False, False, False)
    self.assertTrue(CP.radarUnavailable)
    self.assertIsNone(CarInterface.RadarInterface(CP).rcp)


def accel_raw(dat: bytes) -> int:
  return ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)


class TestRadarShadow(unittest.TestCase):
  """radar_shadow.py on the car: the radar stays alive with the driver's MRCC engaged, and openpilot's acceleration goes
  out as a copy behind each of its frames"""
  def shadowing_car(self, speed_kph=60.):
    car = MazdaCar()
    car.acc_active = True
    car.speed_kph = speed_kph
    car.CI.CC.radar_shadow_enabled = True
    car.CI.CC.radar_release_requested = True  # as card sets it until a held distance+: the radar keeps the bus
    return car

  def test_a_copy_behind_each_radar_frame_with_openpilots_accel(self):
    car = self.shadowing_car()
    car.step(400, accel=0.5)
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))  # never silenced
    copies = car.sent(0x21b, bus=0)
    self.assertGreater(len(copies), 150)
    self.assertEqual([], car.sent(0x21b, bus=2))
    self.assertEqual([], car.sent(0x21c))  # CRZ_CTRL and the tracks stay the radar's
    for (f, _, dat, _), (g, *_) in zip(copies, copies[1:], strict=False):
      self.assertEqual(0, f % 2)  # the frame the radar's frame came in
      self.assertEqual(2, g - f)
      self.assertEqual((f // 2 + 1) % 16, dat[6] & 0x0F)
      self.assertTrue(dat[4] & 0x02)  # ACC_ACTIVE
      self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])
    # from the radar's -0.3 up to the plan, and reported as what openpilot sends
    self.assertLess(accel_raw(copies[0][2]), 4096 - 200)
    self.assertAlmostEqual(4096 + 512, accel_raw(copies[-1][2]), delta=1)
    self.assertAlmostEqual(0.5, car.actuators.accel, delta=0.002)

  def test_the_pcms_request_tells_who_it_follows(self):
    # the harness's PCM sends no ACCEL_REQUEST near either command: nothing to tell, and nothing breaks
    car = self.shadowing_car()
    car.step(400, accel=0.5)
    self.assertIsNone(car.CI.CC.shadow.pcm_share)

  def test_the_radars_hard_brake_wins(self):
    car = self.shadowing_car()
    car.step(400, accel=0.5)
    car.radar_accel = -3.0
    car.step(4, accel=0.5)
    self.assertAlmostEqual(4096 - 3072, accel_raw(car.sent(0x21b, bus=0)[-1][2]), delta=1)

  def test_pedals_and_disengaging_leave_the_radar_alone(self):
    for change in ("gas", "brake", "disable", "cancel_mrcc"):
      car = self.shadowing_car()
      car.step(300, accel=0.5)
      sent = len(car.sent(0x21b))
      self.assertGreater(sent, 0, change)
      if change == "disable":
        car.step(100, accel=0.5, enabled=False)
      else:
        if change == "gas":
          car.gas = True
        elif change == "brake":
          car.brake = True
        else:
          car.acc_active = False
        car.step(100, accel=0.5)
      self.assertEqual(sent, len(car.sent(0x21b)), change)
      self.assertFalse(car.CI.CC.shadow.active, change)

  def test_no_copy_during_stock_aeb(self):
    car = self.shadowing_car()
    car.step(300, accel=0.5)
    sent = len(car.sent(0x21b))
    self.assertGreater(sent, 0)
    car.stock_aeb = True
    car.step(100, accel=0.5)
    self.assertLessEqual(len(car.sent(0x21b)) - sent, 1)  # the frame the bit arrived in
    self.assertFalse(car.CI.CC.shadow.active)
    quiet = len(car.sent(0x21b))
    # over: the copies start again from the radar's own command, not from the plan
    car.stock_aeb = False
    car.step(4, accel=0.5)
    resumed = car.sent(0x21b, bus=0)[quiet:]
    self.assertGreater(len(resumed), 0)
    self.assertLess(accel_raw(resumed[0][2]), 4096 - 200)

  def test_sbs_switched_off_is_read_and_changes_nothing(self):
    car = self.shadowing_car()
    car.sbs_setting = None
    car.step(100, accel=0.5)
    self.assertFalse(car.CI.CS.sbs_off)  # nothing said yet
    car.sbs_setting = 2
    car.step(100, accel=0.5)
    self.assertFalse(car.CI.CS.sbs_off)
    car.sbs_setting = 1
    car.step(100, accel=0.5)
    self.assertTrue(car.CI.CS.sbs_off)
    self.assertTrue(car.CI.CC.shadow.active)  # a warning only: the copies go on

  def test_not_while_openpilot_owns_the_radar(self):
    car = MazdaCar()
    car.CI.CC.radar_shadow_enabled = True
    for _ in range(400):
      car.step()
      if car.radar.owned:
        break
    self.assertTrue(car.radar.owned)
    self.assertFalse(car.CI.CC.shadow.active)

  def test_off_by_default(self):
    car = MazdaCar()
    car.acc_active = True
    car.speed_kph = 60.
    car.step(300, accel=0.5)
    self.assertEqual([], car.sent(0x21b))


if __name__ == "__main__":
  unittest.main()

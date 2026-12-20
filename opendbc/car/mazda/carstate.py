from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mazda.radar_takeover import MainSwitch, RadarObservation, RadarTakeover, UdsReply
from opendbc.car.mazda.values import CAR, DBC, LKAS_LIMITS

STOCK_CRZ_INFO_BYTES = ("ERROR_STATUS", "BYTE_1", "BYTE_2", "BYTE_3", "BYTE_4", "BYTE_5", "CTR1", "CHKSUM")  # bytes 0 to 7

ButtonType = structs.CarState.ButtonEvent.Type


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["GEAR"]["GEAR"]

    self.crz_btns_counter = 0
    self.acc_active_last = False
    self.lkas_allowed_speed = False

    self.distance_button = 0
    self.accel_button = 0
    self.decel_button = 0
    self.cancel_button = False  # CAN_OFF with its inverted copy

    # openpilot longitudinal: who owns the radar's msgs, observed here and stepped by the car controller
    self.radar: RadarTakeover | None = RadarTakeover() if CP.openpilotLongitudinalControl else None
    self.main_switch = MainSwitch()
    self.main_on = False
    self.engagement_blocked = True
    self.body_hold = False
    self.dsc_braking = False
    self.stock_aeb = False  # the stock system brakes for a collision (assumed signal, see update)
    self.sbs_off = False  # the driver switched the stock collision braking (SBS) off
    self.crz_events_accel_request: list[float] = []  # the PCM's ACCEL_REQUEST samples this frame: the command it acts on
    self.cam_high_beam = False

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["FL"],
      cp.vl["WHEEL_SPEEDS"]["FR"],
      cp.vl["WHEEL_SPEEDS"]["RL"],
      cp.vl["WHEEL_SPEEDS"]["RR"],
    )

    # Match panda speed reading
    speed_kph = cp.vl["ENGINE_DATA"]["SPEED"]
    ret.standstill = speed_kph <= .1

    can_gear = int(cp.vl["GEAR"]["GEAR"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    ret.genericToggle = bool(cp.vl["BLINK_INFO"]["HIGH_BEAMS"])
    ret.leftBlindspot = cp.vl["BSM"]["LEFT_BS_STATUS"] != 0
    ret.rightBlindspot = cp.vl["BSM"]["RIGHT_BS_STATUS"] != 0
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(40, cp.vl["BLINK_INFO"]["LEFT_BLINK"] == 1,
                                                                      cp.vl["BLINK_INFO"]["RIGHT_BLINK"] == 1)

    ret.steeringAngleDeg = cp.vl["STEER"]["STEER_ANGLE"]
    ret.steeringTorque = cp.vl["STEER_TORQUE"]["STEER_TORQUE_SENSOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > LKAS_LIMITS.STEER_THRESHOLD

    ret.steeringTorqueEps = cp.vl["STEER_TORQUE"]["STEER_TORQUE_MOTOR"]
    ret.steeringRateDeg = cp.vl["STEER_RATE"]["STEER_ANGLE_RATE"]

    ret.brakePressed = cp.vl["PEDALS"]["BRAKE_ON"] == 1
    ret.parkingBrake = cp.vl["EPB"]["EPB_ACTIVE"] == 1

    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["DRIVER_SEATBELT"] == 0
    ret.doorOpen = any([cp.vl["DOORS"]["FL"], cp.vl["DOORS"]["FR"],
                        cp.vl["DOORS"]["BL"], cp.vl["DOORS"]["BR"]])

    # TODO: this should be from 0 - 1.
    ret.gasPressed = cp.vl["ENGINE_DATA"]["PEDAL_GAS"] > 0

    # Either due to low speed or hands off
    lkas_blocked = cp.vl["STEER_RATE"]["LKAS_BLOCK"] == 1

    if self.CP.minSteerSpeed > 0:
      # LKAS is enabled at 52kph going up and disabled at 45kph going down
      # wait for LKAS_BLOCK signal to clear when going up since it lags behind the speed sometimes
      if speed_kph > LKAS_LIMITS.ENABLE_SPEED and not lkas_blocked:
        self.lkas_allowed_speed = True
      elif speed_kph < LKAS_LIMITS.DISABLE_SPEED:
        self.lkas_allowed_speed = False
    else:
      self.lkas_allowed_speed = True

    if self.radar is not None:
      self.update_radar_takeover(ret, cp, cp_cam, can_gear)
    else:
      # TODO: the signal used for available seems to be the adaptive cruise signal, instead of the main on
      #       it should be used for carState.cruiseState.nonAdaptive instead
      ret.cruiseState.available = cp.vl["CRZ_CTRL"]["CRZ_AVAILABLE"] == 1
      ret.cruiseState.enabled = cp.vl["CRZ_CTRL"]["CRZ_ACTIVE"] == 1
      ret.cruiseState.standstill = cp.vl["PEDALS"]["STANDSTILL"] == 1
    ret.cruiseState.speed = cp.vl["CRZ_EVENTS"]["CRZ_SPEED"] * CV.KPH_TO_MS

    # stock lkas should be on
    # TODO: is this needed?
    ret.invalidLkasSetting = cp_cam.vl["CAM_LANEINFO"]["LANE_STATUS"] == 0

    if ret.cruiseState.enabled:
      if not self.lkas_allowed_speed and self.acc_active_last:
        self.low_speed_alert = True
      else:
        self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    # Check if LKAS is disabled due to lack of driver torque when all other states indicate
    # it should be enabled (steer lockout). Don't warn until we actually get lkas active
    # and lose it again, i.e, after initial lkas activation
    ret.steerFaultTemporary = self.lkas_allowed_speed and lkas_blocked

    self.acc_active_last = ret.cruiseState.enabled

    self.crz_btns_counter = cp.vl["CRZ_BTNS"]["COUNTER"]
    self.cancel_button = cp.vl["CRZ_BTNS"]["CAN_OFF"] == 1 and cp.vl["CRZ_BTNS"]["CAN_OFF_INV"] == 0

    # camera signals
    self.cam_lkas = cp_cam.vl["CAM_LKAS"]
    self.cam_laneinfo = cp_cam.vl["CAM_LANEINFO"]
    # every frame of the camera's since the last update, each to be passed on once
    tsr = cp_cam.vl_all["CAM_TSR_OBJECT"]
    self.cam_tsr_objects = [dict(zip(tsr, frame, strict=True)) for frame in zip(*tsr.values(), strict=True)]

    ret.steerFaultPermanent = cp_cam.vl["CAM_LKAS"]["ERR_BIT_1"] == 1
    # on MAZDA_CX9, CAM_PEDESTRIAN comes from the car side (bus 0) instead of the camera
    if self.CP.carFingerprint != CAR.MAZDA_CX9:
      ret.stockFcw = cp_cam.vl["CAM_PEDESTRIAN"]["BRAKE_WARNING"] == 1
      # ASSUMED from the name: AEB_NOT_ENGAGED drops to 0 while the stock system brakes for a collision. It read 1 in
      # every frame of seven drives (4a to 60) and no drive with such an event has been logged, so this is unconfirmed.
      # Kept off carState.stockAeb, whose full-screen alert would stay up if the bit means something else. Before the
      # camera's first frame it reads 0 too: stock+OP then waits for it
      self.stock_aeb = cp_cam.vl["CAM_PEDESTRIAN"]["AEB_NOT_ENGAGED"] == 0

    if self.CP.openpilotLongitudinalControl:
      # the camera's copy of the SBS setting: 2 on, 1 off (five toggles, routes 83 and 84), which the radar follows
      # into CRZ_CTRL SBS_SCBS_OFF 18-30 ms later. Only the setting: nothing known says the camera or the radar has
      # failed. Off only once the msg has come, as its signals read 0 before
      self.sbs_off = cp_cam.ts_nanos["CAM_SETTINGS"]["SBS_SCBC"] > 0 and cp_cam.vl["CAM_SETTINGS"]["SBS_SCBC"] != 2

    # cruise control button events: distance, inc, and dec
    prev_distance_button = self.distance_button
    prev_accel_button = self.accel_button
    prev_decel_button = self.decel_button
    self.distance_button = cp.vl["CRZ_BTNS"]["DISTANCE_LESS"]
    self.accel_button = cp.vl["CRZ_BTNS"]["RES"]
    self.decel_button = cp.vl["CRZ_BTNS"]["SET_M"]

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.accel_button, prev_accel_button, {1: ButtonType.accelCruise}),
      *create_button_events(self.decel_button, prev_decel_button, {1: ButtonType.decelCruise}),
    ]

    return ret

  def update_radar_takeover(self, ret: structs.CarState, cp, cp_cam, can_gear: int) -> None:
    # the radar's CRZ_CTRL goes quiet once openpilot owns it: cruise state comes from the body's PEDALS
    pedals = cp.vl_all["PEDALS"]
    self.main_on = self.main_switch.update(list(zip(pedals["ACC_OFF"], pedals["ACC_ACTIVE"], strict=True)))
    stock_cruise_engaged = cp.vl["PEDALS"]["ACC_ACTIVE"] == 1

    # the body holds a standstill itself (EPB, or Auto Hold); EPB's HOLD_STATE reads 0 on bodies without it
    self.body_hold = cp.vl["EPB"]["HOLD_STATE"] == 3 or cp.vl["GEAR"]["BRAKE_HOLD"] == 1
    self.dsc_braking = cp.vl["CRZ_EVENTS"]["BRAKE_REQUEST"] == 1 and cp.vl["NEW_MSG_33"]["BRAKE_ACTIVE"] == 1
    self.crz_events_accel_request = [float(a) for a in cp.vl_all["CRZ_EVENTS"]["ACCEL_REQUEST"]]

    uds = cp.vl_all["RADAR_UDS_RESPONSE"]
    replies = [UdsReply(*map(int, r)) for r in zip(uds["PCI"], uds["SID"], uds["SUB"], uds["NRC"], strict=True)]
    laneinfo = cp_cam.vl_all["CAM_LANEINFO"]
    camera = [tuple(map(bool, s)) for s in zip(laneinfo["NO_ERR_BIT"], laneinfo["LAS_FAULT"], laneinfo["BIT2"], strict=True)]

    # the radar's own CRZ_INFO this frame (openpilot's echoes come back on another source), whole, for the probe
    info = cp.vl_all["CRZ_INFO"]
    self.stock_crz_info = bytes(int(info[s][-1]) for s in STOCK_CRZ_INFO_BYTES) if len(info["CHKSUM"]) else None

    self.radar.observe(RadarObservation(
      stock_frames=len(info["CHKSUM"]),
      pedals_received=len(pedals["ACC_ACTIVE"]) > 0,
      engine_data_received=len(cp.vl_all["ENGINE_DATA"]["SPEED"]) > 0,
      can_valid=self.out.canValid,  # the previous frame's
      replies=replies,
      standstill=ret.standstill,
      v_ego=ret.vEgo,
      drive_gear=can_gear == 4,
      stock_cruise_engaged=stock_cruise_engaged,
    ), camera)
    self.cam_high_beam = self.radar.camera.high_beam

    # an engagement that started before ownership, the driver's own MRCC, is never adopted: the body's ACC_ACTIVE
    # must have been seen low since ownership began
    owned = self.radar.owned
    if not owned:
      self.engagement_blocked = True
    elif not stock_cruise_engaged:
      self.engagement_blocked = False

    ret.cruiseState.available = self.main_on
    if self.radar.allow_engaged:
      # developer only (radar_race.py, HOLD_SILENCE): the cruise engaged is kept while the radar is silenced for a
      # hold and given back for the launch. Still never with two masters
      self.engagement_blocked = False
      ret.cruiseState.enabled = stock_cruise_engaged and not self.radar.acc_faulted
    elif owned:
      ret.cruiseState.enabled = stock_cruise_engaged and not self.engagement_blocked
    else:
      # the radar's own MRCC controls speed and openpilot only steers, as without openpilot longitudinal. Not while
      # the radar is quiet on its way to being owned, nor after it came back unasked
      # developer only (radar_race.py, REJOIN): nor does the cruise end while openpilot has the radar join it
      ret.cruiseState.enabled = (self.radar.stock_cruise_engaged or self.radar.bridge_cruise) and not self.radar.acc_faulted
    # PEDALS.STANDSTILL only means the wheels stopped. Reporting it deadlocks every stop
    ret.cruiseState.standstill = False
    ret.accFaulted = self.radar.acc_faulted

  @staticmethod
  def get_can_parsers(CP):
    pt_messages = []
    # not required: whether every Mazda's camera sends it isn't known. 50 Hz on the 2022 CX-5
    cam_messages = [("CAM_TSR_OBJECT", float('nan'))]
    if CP.openpilotLongitudinalControl:
      pt_messages = [
        ("PEDALS", 50),
        ("ENGINE_DATA", 100),
        # the PCM's, so it keeps coming with the radar silenced: its ACCEL_REQUEST follows the ACCEL_CMD the PCM acts on
        ("CRZ_EVENTS", 50),
        # gone once the radar is silenced, or not on every body
        ("CRZ_INFO", float('nan')),
        ("RADAR_UDS_RESPONSE", float('nan')),
        ("EPB", float('nan')),
        ("NEW_MSG_33", float('nan')),
      ]
      cam_messages += [("CAM_LANEINFO", 2), ("CAM_SETTINGS", float('nan'))]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
    }

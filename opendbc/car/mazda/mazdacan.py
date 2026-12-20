from opendbc.car.mazda.values import Buttons, MazdaFlags


def create_steering_control(packer, CP, frame, apply_torque, lkas, ldw_vibration: bool = False):
  """ldw_vibration: developer only, ask for the lane departure vibration whatever the camera does"""

  tmp = apply_torque + 2048

  lo = tmp & 0xFF
  hi = tmp >> 8

  # copy values from camera. LDW is the camera's lane departure vibration request: the EPS shakes the wheel while it
  # is set, with LDWS set to vibration (route 8f: 6 of 8 lane departures, 0.5 s each; with LDWS set to sound the
  # camera asks the cluster instead, in CAM_LANEINFO). Sent as 0, the wheel never shook while openpilot steered
  b1 = int(lkas["BIT_1"])
  er1 = int(lkas["ERR_BIT_1"])
  # LINE_NOT_VISIBLE goes out 0 whatever the camera says, as upstream sends it: the EPS refuses LKAS torque while it is
  # 1 (STEER_RATE LKAS_BLOCK on all 40326 frames, route 92), and the camera sets it whenever it has no lines, in standby
  # under ~60 km/h too, which left openpilot without steering ('Steering Assist Temporarily Unavailable')
  lnv = 0
  ldw = int(lkas["LDW"] or ldw_vibration)
  er2 = int(lkas["ERR_BIT_2"])

  # Some older models do have these, newer models don't.
  # Either way, they all work just fine if set to zero.
  steering_angle = 0
  b2 = 0

  tmp = steering_angle + 2048
  ahi = tmp >> 10
  amd = (tmp & 0x3FF) >> 2
  amd = (amd >> 4) | ((amd & 0xF) << 4)
  alo = (tmp & 0x3) << 2

  ctr = frame % 16
  # bytes:     [    1  ] [ 2 ] [             3               ]  [           4         ]
  csum = 249 - ctr - hi - lo - (lnv << 3) - er1 - (ldw << 7) - (er2 << 4) - (b1 << 5)

  # bytes      [ 5 ] [ 6 ] [    7   ]
  csum = csum - ahi - amd - alo - b2

  if ahi == 1:
    csum = csum + 15

  if csum < 0:
    if csum < -256:
      csum = csum + 512
    else:
      csum = csum + 256

  csum = csum % 256

  values = {}
  if CP.flags & MazdaFlags.GEN1:
    values = {
      "LKAS_REQUEST": apply_torque,
      "CTR": ctr,
      "ERR_BIT_1": er1,
      "LINE_NOT_VISIBLE": lnv,
      "LDW": ldw,
      "BIT_1": b1,
      "ERR_BIT_2": er2,
      "STEERING_ANGLE": steering_angle,
      "ANGLE_ENABLED": b2,
      "CHKSUM": csum
    }

  return packer.make_can_msg("CAM_LKAS", 0, values)


# developer only (radar_race.py, OWN_CRUISE): CAM_LANEINFO bits 27-26 (TJA_TRANSITION in the DBC), which the camera
# sets to 2 or 3 only while openpilot steers (2,000 s of 2,000 s with latActive and the PCM's cruise, routes 9f to a5)
# and the cluster shows as the orange steering wheel (the driver's account: it appeared once openpilot sent the
# camera's msg whole, the bits were 0 in openpilot's copy before, route 7c). The radar doesn't relay them, so on bus 0
# openpilot's copy is the only one. Which of 2 and 3 is which on the cluster isn't known: 2 is the one seen at low speed
OWN_CRUISE_WHEEL = 2


def create_alert_command(packer, cam_msg: dict, ldw: bool, steer_required: bool, own_cruise: bool = False):
  # the camera's msg as it sent it, which the panda keeps from the car: the cluster reads its LAS fault (LAS_FAULT),
  # blinded state (CAMERA_BLINDED and bits 52-55), lane departure warning (LDW_WARN_LL / LDW_WARN_RL with the LDWS
  # buzzer, HANDS_ON_STEER_WARN) and the bits not yet understood too. openpilot only adds its steer required ones
  values = dict(cam_msg)
  if own_cruise and not values["TJA_TRANSITION"]:
    values["TJA_TRANSITION"] = OWN_CRUISE_WHEEL
  if steer_required:
    # what the camera does with these, 2022 CX-5 (commaCarSegments and the car's own drives): HANDS_WARN_3_BITS is 5 in
    # 7 logs for ~1.6 s at 48-116 km/h; HANDS_ON_STEER_WARN_2 never set. Neither is confirmed as a steering warning on
    # the cluster: TODO: test each alone, parked (the CRZ_CTRL button's "cam" combinations). HANDS_ON_STEER_WARN (bit
    # 56) isn't set: the camera only ever sets it with LDW_WARN_LL or LDW_WARN_RL, for 1.1 s, so it is the lane
    # departure warning's (likely the LDWS buzzer), not a steering warning
    values.update({
      "HANDS_WARN_3_BITS": 0b111,
      "HANDS_ON_STEER_WARN_2": 1,
    })
  return packer.make_can_msg("CAM_LANEINFO", 0, values)


def create_tsr_object(packer, cam_msg: dict):
  # the camera's msg as it sent it, which the panda keeps from the car: the traffic sign speed limit for the cluster
  # and the close-range object (the DBC's comments). Every bit is in a signal, so the copy is whole
  values = dict(cam_msg)

  values.update({
    "CLOSE_OBJECT_0": 0x52,
    "CLOSE_OBJECT_FLAG_CANDIDATE": 0,
    "CLOSE_OBJECT_1": 18,
    "CLOSE_OBJECT_2": 0x4B,
    "TSR_SPEED": 0,
    "RESERVED_B4_BIT5": 0,
    "TSR_B4_BIT4_CANDIDATE": 0,
    "RESERVED_B4_LOW": 0,
    "RESERVED_B5_HIGH": 0,
    "TSR_SIGN_PRESENT": 0,
    "RESERVED_B5_BIT4": 0,
    "TSR_B5_LOW_CANDIDATE": 10,
    "CLOSE_OBJECT_6": 0xD2,
    "CLOSE_OBJECT_7": 0x94,
  })
  return packer.make_can_msg("CAM_TSR_OBJECT", 0, values)


def create_button_cmd(packer, CP, counter, button):

  can = int(button == Buttons.CANCEL)
  res = int(button == Buttons.RESUME)

  if CP.flags & MazdaFlags.GEN1:
    values = {
      "CAN_OFF": can,
      "CAN_OFF_INV": (can + 1) % 2,

      "SET_P": 0,
      "SET_P_INV": 1,

      "RES": res,
      "RES_INV": (res + 1) % 2,

      "SET_M": 0,
      "SET_M_INV": 1,

      "DISTANCE_LESS": 0,
      "DISTANCE_LESS_INV": 1,

      "DISTANCE_MORE": 0,
      "DISTANCE_MORE_INV": 1,

      "MODE_X": 0,
      "MODE_X_INV": 1,

      "MODE_Y": 0,
      "MODE_Y_INV": 1,

      "BIT1": 1,
      "BIT2": 1,
      "BIT3": 1,
      "COUNTER": (counter + 1) % 16,
    }

    return packer.make_can_msg("CRZ_BTNS", 0, values)


CRZ_INFO_STANDBY_ACCEL = (8190 - 4096) / 1024  # ACCEL_CMD while cruise isn't engaged


def crz_info_inverted_sum(dat: bytes | bytearray) -> int:
  # inverted byte sum of bytes 0 to 6, with STOPPING (byte 5, 0x04) and RESUME_UNLATCHING (byte 6, 0x40) left
  # out. STOPPING_2 is summed. A wrong sum on the stop and unlatch frames latches a camera fault
  return 0xFF - ((sum(dat[:7]) - (dat[5] & 0x04) - (dat[6] & 0x40)) & 0xFF)


def create_crz_info(packer, bus: int, counter: int, engaged: bool, armed: bool, brake_pressed: bool,
                    accel: float, stopping: bool, resume_unlatching: bool):
  """CRZ_INFO in place of the radar. Not engaged it's the radar's standby frame: ACCEL_CMD raw 8190, with
  NEW_SIGNAL_7 and ACC_SET_ALLOWED (the brake is up) when main is on. The body only takes a SET press while
  ACC_SET_ALLOWED is set"""
  values = {
    "ERROR_STATUS": 1,
    "STATIC_1": 0x7FF,
    "STATIC_2": 0,
    "CTR": counter % 16,
  }
  if engaged:
    values.update({
      "ACCEL_CMD": accel,
      "ACC_ACTIVE": 1,
      "ACC_SET_ALLOWED": 1,
      "NEW_SIGNAL_7": 1,
      "STOPPING": stopping,
      "STOPPING_2": stopping,
      "RESUME_UNLATCHING": resume_unlatching,
    })
  else:
    values.update({
      "ACCEL_CMD": CRZ_INFO_STANDBY_ACCEL,
      "ACC_SET_ALLOWED": armed and not brake_pressed,
      "NEW_SIGNAL_7": armed,
    })

  addr, dat, bus = packer.make_can_msg("CRZ_INFO", bus, values)
  dat = bytearray(dat)
  dat[7] = crz_info_inverted_sum(dat)
  return addr, bytes(dat), bus


# the radar's CRZ_CTRL FSC_MALFUNCTION and SBS_MALFUNCTION are a pop-up of the camera's LAS_FAULT and CAMERA_BLINDED,
# not the camera's state: set with the camera's fault and
# clear 5.11 to 5.33 s later while the camera's stays on (the 3 CX-5 commaCarSegments faults seen to start, all at
# power-on), off in the 29 mid-route segments a fault fills from before their start, never without it (0 of 9.2 million
# frames). A shorter fault is followed and held 0.5 s after it clears (route 8f: 4.5 s in, 4.97 to 4.99 s out)
CAMERA_FAULT_POPUP_FRAMES = 265  # CRZ_CTRL frames, 5.3 s at 50 Hz
CAMERA_FAULTS = ("LAS_FAULT", "CAMERA_BLINDED")
# the CRZ_CTRL message each raises. The radar also raises SBS_MALFUNCTION for its own fault, with RADAR_FAULT (iced,
# routes 80 and 81), which openpilot in its place has no cause to
CRZ_CTRL_FAULT_MSG = {"LAS_FAULT": "FSC_MALFUNCTION", "CAMERA_BLINDED": "SBS_MALFUNCTION"}


class CameraFaultPopup:
  """The camera's faults as the radar relays them: each on CRZ_CTRL for CAMERA_FAULT_POPUP_FRAMES from the CAM_LANEINFO
  frame it comes on in (or the first one seen), and again only after the camera has cleared it"""
  def __init__(self):
    self.on = dict.fromkeys(CAMERA_FAULTS, False)
    self.left = dict.fromkeys(CAMERA_FAULTS, 0)

  def update(self, cam_laneinfo: dict | None) -> dict | None:
    """Once per CRZ_CTRL frame. Returns cam_laneinfo with the faults as the radar would send them"""
    if cam_laneinfo is None:
      return None
    out = dict(cam_laneinfo)
    for name in CAMERA_FAULTS:
      on = bool(cam_laneinfo[name])
      if on and not self.on[name]:
        self.left[name] = CAMERA_FAULT_POPUP_FRAMES
      self.on[name] = on
      out[name] = int(on and self.left[name] > 0)
      self.left[name] = max(self.left[name] - 1, 0) if on else 0
    return out


def create_crz_ctrl(packer, bus: int, engaged: bool, armed: bool, body_holding: bool, distance_bars: int,
                    lead_distance: int, cam_laneinfo: dict | None, hands_on_warning: bool, sbs_off: bool = False):
  """CRZ_CTRL in place of the radar. lead_distance: the cluster's gap to the lead, 0 none, 1 farthest ... 5 nearest.
  cam_laneinfo: the camera's CAM_LANEINFO, None before one came. sbs_off: the driver switched SBS off, which the radar
  shows the cluster as SBS_SCBS_OFF (its SBS/SCBS OFF lamp)"""
  # the radar relays the camera's LAS state (bits 1-0), lane status (bits 10-8) and HBC lamp (bits 14-13) to the
  # cluster, which shows them from here and not from CAM_LANEINFO (route 8a): these bits and no others (fleet). Its
  # camera faults too, at the same bits (route 8f): LAS_FAULT (40) as FSC_MALFUNCTION and CAMERA_BLINDED (42) as
  # SBS_MALFUNCTION with the HBC warning, which the cluster shows only from here, as a pop-up: pass cam_laneinfo
  # through CameraFaultPopup. Without the camera's msg, its usual standby: LAS 2, lanes 1, no fault
  if cam_laneinfo is None:
    cam_laneinfo = {"LINE_VISIBLE": 0, "LINE_NOT_VISIBLE": 1, "LANE_STATUS": 1, "BIT2": 0, "NO_ERR_BIT": 0,
                    "LAS_FAULT": 0, "CAMERA_BLINDED": 0}
  values = {
    "MSG_1": cam_laneinfo["LINE_VISIBLE"],
    "MSG_1_INV": cam_laneinfo["LINE_NOT_VISIBLE"],
    "LANE_STATUS": cam_laneinfo["LANE_STATUS"],
    "NEW_SIGNAL_3": cam_laneinfo["BIT2"],
    "NO_ERR_BIT": cam_laneinfo["NO_ERR_BIT"],
    **{msg: cam_laneinfo[fault] for fault, msg in CRZ_CTRL_FAULT_MSG.items()},
    "SBS_SCBS_OFF": sbs_off,
    "NEW_SIGNAL_8": 1,
    "CRZ_ACTIVE": engaged,
    "CRZ_AVAILABLE": engaged or armed,
    # 1 is four bars, 4 is one bar
    "DISTANCE_SETTING": 5 - (distance_bars or 2) if (engaged or armed) else 0,
    "ACC_ACTIVE_2": engaged and not body_holding,
    "RADAR_HAS_LEAD": lead_distance > 0,
    "RADAR_LEAD_RELATIVE_DISTANCE": lead_distance,
    # the radar mirrors the hands on wheel warning for the cluster
    "HANDS_OFF_STEERING": hands_on_warning,
    "HANDS_ON_STEER_WARN": 9 if hands_on_warning else 0,
  }
  return packer.make_can_msg("CRZ_CTRL", bus, values)


# the radar's static and track msgs with nothing in view. Tracks count in the low nibble of byte 7
EMPTY_FIXED_FRAME = (0x499, bytes.fromhex("0008C00000000000"))
EMPTY_TRACK_SLOTS = (
  (0x361, bytes.fromhex("FFF7FEFE1FC00080")),
  (0x362, bytes.fromhex("FFF7FEFE1FC78C80")),
  (0x363, bytes.fromhex("FFF7FEFE1FC00000")),
  (0x364, bytes.fromhex("FFF7FEFE1FC00000")),
  (0x365, bytes.fromhex("FFF7FE7FFBFF3FC0")),
  (0x366, bytes.fromhex("FFF7FE7FFBFF3FC0")),
)


def create_radar_msgs(bus: int, counter: int):
  # never an object in a track, not even the vision lead: the camera only needs the msgs to be there
  # each slot's captured counter nibble is zero, so the counter is simply added to the frame read as an integer
  msgs = [(*EMPTY_FIXED_FRAME, bus)]
  for addr, dat in EMPTY_TRACK_SLOTS:
    msgs.append((addr, (int.from_bytes(dat, "big") + counter % 16).to_bytes(8, "big"), bus))
  return msgs


def mazda_checksum(address: int, sig, d: bytearray) -> int:
  # ENGINE_DATA: 0x93 minus the bytes of RPM (13 bits), SPEED and PEDAL_GAS (10 bits)
  rpm = ((d[0] << 8) | d[1]) >> 3
  speed = (d[2] << 8) | d[3]
  gas = (d[4] << 2) | (d[5] >> 6)
  return (0x93 - sum((v >> 8) + (v & 0xFF) for v in (rpm, speed, gas))) & 0xFF

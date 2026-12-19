"""Developer only: replay the radar's candidate AEB pulse from openpilot's own CRZ_INFO and CRZ_CTRL, to see whether
the PCM brakes on it.

The candidate is one logged event (commaCarSegments 066b8ed7a80184fb/000014f3--ea70ef1578/26 at 22.33 s, mazda_aeb/README.md):
with stock cruise off, a closing target at 9.4 m and no pedal pressed, the radar's standby CRZ_INFO changed for 15 frames
and the car braked to -5.4 m/s^2. Against the standby frames around it, only these bits changed:
  CRZ_INFO byte 0     0x01 -> 0x8D, all 15 frames
  CRZ_INFO bit 53     byte 6 mask 0x20, all 15 frames (above the counter nibble)
  CRZ_INFO bit 44     byte 5 mask 0x10, the first 10 frames
  ACC_SET_ALLOWED     cleared from the second frame on
  CRZ_CTRL byte 5     0x18, and byte 6 low three bits 7, for 20 frames from the first
ACCEL_CMD stayed at the standby 3.998 throughout: if this is the AEB request, it isn't an acceleration.

It only runs while openpilot owns the radar's msgs (the radar is silenced), with openpilot and cruise disengaged, as
in the logged event. Each such frame is openpilot's standby frame with those bits laid over it, its own counter
and the checksum recomputed. Nothing else is touched, so the bits of the main switch stay as openpilot reads them.

In route 72 the panda's safety mode rejected every one of these CRZ_INFO frames (their echoes came back from source
0xC0 + bus): it read ACCEL_CMD's no-command raw 8190 as +4.0 m/s^2. Only CRZ_CTRL's code 7 got out, and the cluster
warned from that. The safety mode now lets 8190 with cruise off through as no command, so the pulse reaches the PCM.
The tracks below are still blocked there, which allows only the empty captured frames.

The radar's other msgs go along too:
its six track slots (0x361 to 0x366) and its fixed frame (0x499), as logged every 0.1 s from 2 s before the pulse to
0.7 s after, when the logged car stopped braking. Slot 0x362 holds the target, closing from 17.6 m to 9.4 m at the
pulse and 5.3 m at the end. These are the radar's only msgs on bus 0 of the 2022 CX-5: with it silenced, nothing else
of its goes quiet. Each frame is sent as logged but for its counter, openpilot's own in the low nibble of byte 7; 0x499
has none. The tracks carry no checksum.

A CANCEL press starts the tracks, and the bits begin at the first CRZ cycle after the last tracks before the pulse,
about 20 ms later where the log had 9 ms. It stops at once, back to plain standby and empty tracks, when the replay is
no longer allowed. The route's sendcan and CRZ_EVENTS, TRACTION.BRAKE and the brake pressure show what came of it.
"""
from dataclasses import dataclass
from opendbc.car.mazda.mazdacan import crz_info_inverted_sum

AEB_INFO_FRAMES = 15        # CRZ_INFO cycles (50 Hz) of the pulse
AEB_INFO_BIT44_FRAMES = 10  # of them with bit 44
AEB_CTRL_FRAMES = 20        # CRZ_CTRL cycles with the code
AEB_ERROR_STATUS = 0x8D
AEB_TRACK_ADDRS = (0x361, 0x362, 0x363, 0x364, 0x365, 0x366, 0x499)
# the logged frames of AEB_TRACK_ADDRS every 0.1 s, the tracks' counter nibble cleared. The time is the tracks'; 0x499
# went 50 ms after them
AEB_TRACKS = (
  ("284EB9FBFCCF3580", "12DFE1F85C080180", "44FFC3F8BD500000", "FFF7FEFE1FC00000", "4B60B032C87019C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.32 s
  ("27FEB5FBDCCF3680", "127FDBF81C080180", "44AFC1F89D500000", "FFF7FEFE1FC00000", "4A20B432387119C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.42 s
  ("27BEABFBBCCF3780", "122FDDF7FC080180", "444FC1F87D500000", "FFF7FEFE1FC00000", "48D0BA31A07219C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.52 s
  ("278EA1FB9CCF3980", "11DFD9F7FC07FD80", "43EFB7F87D500000", "FFF7FEFE1FC00000", "4770C030F87319C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.62 s
  ("274E9BFB9CCF3A80", "116FDFF7DC07FD80", "436FB1F85D400000", "FFF7FEFE1FC00000", "4640C630587519C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.72 s
  ("26FE93FB9CCF3C80", "10EFE1F7BC07F980", "42FFADF83D500000", "FFF7FEFE1FC00000", "4500CA2FC07719C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.82 s
  ("26BE91FB9CCF3E80", "107FDDF7BC07FD80", "428FB3F85D500000", "FFF7FEFE1FC00000", "43C0D47FFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 20.92 s
  ("268E8DFBBCCF4080", "0FFFDBF79C07FD80", "421FB3F87D500000", "FFF7FEFE1FC00000", "4290DA7FFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.02 s
  ("265E89FBDCCF4280", "0F8FDDF79C07F980", "41BFADF89D500000", "FFF7FEFE1FC00000", "4150DE7FFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.12 s
  ("261E87FBFCCF4480", "0F1FEBF77C07FD80", "415FB1F8DD500000", "FFF7FEFE1FC00000", "4010EC7FFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.22 s
  ("25EE7FFBFCCF4680", "0EBFF5F75C07F980", "410FAFF91D500000", "FFF7FEFE1FC00000", "3EE0F6FFFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.32 s
  ("25AE6DFC1CCF4880", "0E4FF1F71C07ED80", "40AFA1F95D500000", "FFF7FEFE1FC00000", "3DA0FEFFFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.42 s
  ("259E67FC1CCF4A80", "0DDFF7F6FC07E580", "405F9BF99D500000", "FFF7FEFE1FC00000", "3C8104FFFBFF1BC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.52 s
  ("258E6FFC3CCF4B80", "0D6001F6BC07E180", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.62 s
  ("255E69FC5CCF4D80", "0CE00FF67C07D580", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.72 s
  ("252E61FC7CCF4D80", "0C601DF63C07C580", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.82 s
  ("24EE65FC5CCF4C80", "0BE043F5DC07B580", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 21.92 s
  ("24AE6DFC7CCF4D80", "0B507BF57C07B580", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.02 s
  ("24AE7BFC5CCF4D80", "0AB0AFF51C07B980", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.12 s
  ("248E81FC3CCF4D80", "0A00F9F47C07B580", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.22 s
  ("244E71FC1CCF4C80", "096147F3FC079980", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "431F327FFBFF13C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.32 s
  ("23FE79FBDCCF4B80", "08C1A1F33C079580", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "423F3C7FFBFF13C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.42 s
  ("23CE95FBDCCF4C80", "0851F5F2DC07A180", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "417F467FFBFF13C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.52 s
  ("238EBDFC1CCF4F80", "07C251F2BC07BC80", "FFF7FEFE1FC00000", "FFF7FEFE1FC00000", "40BF527FFBFF13C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.62 s
  ("234ED9FC3CCF5480", "0732ABF2BC07E200", "38FFCFF45C600000", "FFF7FEFE1FC00000", "3FFF5E7FFBFF13C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.72 s
  ("230EB5FC5CCF5680", "06930FF2BC07CA80", "38AFDFF49C600000", "3F1F6BF21D000000", "3F1F6A7FFBFF13C0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.82 s
  ("22DE9BFC7CCF5780", "05F38FF29C17A280", "FFF7FEFE1FC00000", "3E7F3DF2BD000000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 22.92 s
  ("22BE8DFC5CCF5580", "054419F29C177100", "FFF7FEFE1FC00000", "3E0F91F3DD200000", "FFF7FE7FFBFF3FC0", "FFF7FE7FFBFF3FC0", "0008C00000000000"),  # 23.02 s
)
AEB_TRACK_ONSET = 20  # the row of the last tracks before the pulse (22.32 s; the first 0x8D frame was at 22.329 s)
REPLAY_MAX_SPEED = 20 / 3.6  # m/s: a parking lot, as the logged event (vEgo ~6 m/s)
REPLAY_COOLDOWN_FRAMES = 500  # control frames (5 s) from one start to the next
REPLAY_PRE_DELAY_FRAMES = 200  # 2.0 s @ 100 Hz control frames (matches AEB_TRACK_ONSET * 0.1 s)

@dataclass(frozen=True)
class AebTestCase:
  test_id: str
  set_error_status: bool = False       # out[0] = status
  status: int = AEB_ERROR_STATUS       # CRZ_INFO byte 0 while set_error_status
  clear_acc_set_allowed: bool = False  # out[4] &= ~0x04 when cycle > 0
  bit44_frames: int = 0                # out[5] |= 0x10 while cycle < bit44_frames
  set_bit53: bool = False              # out[6] |= 0x20 for entire AEB_INFO_FRAMES window
  set_crz_ctrl: bool = False           # out[5] |= 0x18, out[6] |= 0x07 for AEB_CTRL_FRAMES
  with_tracks: bool = False            # replay AEB_TRACKS before pulse


# route 82's suite (reports/mazda-aeb-ablation-82.md): status 0x8D and bit 53 together brake, each alone does not
AEB_ABLATION_SUITE_82 = (
  AebTestCase("ERR_ONLY", set_error_status=True),
  AebTestCase("ACC_LOCKOUT_ONLY", clear_acc_set_allowed=True),
  AebTestCase("BIT44_ONLY", bit44_frames=AEB_INFO_BIT44_FRAMES),
  AebTestCase("BIT53_ONLY", set_bit53=True),
  AebTestCase("CTRL_ONLY", set_crz_ctrl=True),
  AebTestCase("ERR_PLUS_BIT44", set_error_status=True, clear_acc_set_allowed=True,
              bit44_frames=AEB_INFO_BIT44_FRAMES),
  AebTestCase("ERR_PLUS_BIT53", set_error_status=True, clear_acc_set_allowed=True,
              set_bit53=True),
  AebTestCase("FULL_NO_TRACKS", set_error_status=True, clear_acc_set_allowed=True,
              bit44_frames=AEB_INFO_BIT44_FRAMES, set_bit53=True, set_crz_ctrl=True),
  AebTestCase("FULL_WITH_TRACKS", set_error_status=True, clear_acc_set_allowed=True,
              bit44_frames=AEB_INFO_BIT44_FRAMES, set_bit53=True, set_crz_ctrl=True,
              with_tracks=True),
)

# SBS gentle vs main brake (service manual: the radar asks the DSC HU/CM for a gentle or a main brake, each with a
# deceleration level, and may go straight to main). ACCEL_CMD stays at no command, so the level must ride on the
# request: the status byte's three bits above the radar's 0x01 (0x80, 0x08, 0x04) have only ever come together, as
# 0x8D. Each case is route 82's ERR_PLUS_BIT53 (which braked as the full pulse did) with another status byte, the
# reference at both ends to catch drift (speed, brakes warming). A different deceleration than 0x8D's marks a level,
# none marks a required bit. No CRZ_CTRL display, so no chime to tell the cases apart by ear
SBS_STATUS_SUITE = tuple(
  AebTestCase(f"STATUS_{status:02X}" + suffix, set_error_status=True, status=status, clear_acc_set_allowed=True,
              set_bit53=True)
  for status, suffix in ((0x8D, "_REF"), (0x85, ""), (0x89, ""), (0x81, ""), (0x0D, ""), (0x8C, ""), (0x8D, "_END"))
)
AEB_ABLATION_SUITE = SBS_STATUS_SUITE  # the suite CANCEL plays


def aeb_crz_info(dat: bytes, cycle: int, tc: AebTestCase | None = None) -> bytes:
  """openpilot's standby CRZ_INFO with the AEB bits of the given pulse cycle and test case"""
  out = bytearray(dat)
  if tc is None:
    # legacy full reference behavior
    out[0] = AEB_ERROR_STATUS
    if cycle > 0:
      out[4] &= ~0x04 & 0xFF
    if cycle < AEB_INFO_BIT44_FRAMES:
      out[5] |= 0x10
    out[6] |= 0x20
  else:
    if tc.set_error_status:
      out[0] = tc.status
    if tc.clear_acc_set_allowed and cycle > 0:
      out[4] &= ~0x04 & 0xFF  # ACC_SET_ALLOWED
    if cycle < tc.bit44_frames:
      out[5] |= 0x10          # bit 44 (byte 5, mask 0x10)
    if tc.set_bit53:
      out[6] |= 0x20          # bit 53 (byte 6, mask 0x20)
  out[7] = crz_info_inverted_sum(out)
  return bytes(out)


def aeb_crz_ctrl(dat: bytes) -> bytes:
  out = bytearray(dat)
  out[5] |= 0x18
  out[6] |= 0x07
  return bytes(out)


def aeb_radar_msgs(msgs: list, row: int, counter: int) -> list:
  """openpilot's radar msgs with the logged frames of the given row in place of its empty ones"""
  out = []
  for addr, dat, bus in msgs:
    if addr in AEB_TRACK_ADDRS:
      dat = bytearray.fromhex(AEB_TRACKS[row][AEB_TRACK_ADDRS.index(addr)])
      if addr != 0x499:
        dat[7] |= counter % 16
      dat = bytes(dat)
    out.append((addr, dat, bus))
  return out


@dataclass(frozen=True)
class CrzCtrlCombo:
  """A CRZ_CTRL display combination: DISPLAY_MSG (byte 5 bits 6-3), DISPLAY_CODE (byte 6 bits 3-0), HANDS_ON_STEER_WARN
  (byte 7 bits 3-0) and other bits set, as an integer of the frame read little endian (bit n = byte n // 8, n % 8)"""
  name: str
  seconds: float
  msg: int = 0
  code: int = 0
  hands: int = 0
  flags: int = 0
  cam_flags: int = 0  # bits set on openpilot's CAM_LANEINFO (0x440) instead, the same way
  cam_clear: int = 0  # and bits cleared there first, so a field can be given an exact value
  lkas_ldw: bool = False  # and CAM_LKAS's LDW (0x243 bit 23) set: the EPS's lane departure vibration

  @property
  def on_crz_ctrl(self) -> bool:
    return bool(self.msg or self.code or self.hands or self.flags)


SBS_SCBS_OFF_BIT = 1 << 7          # b7: the radar's SBS/SCBS off, the cluster's lamp
DISTANCE_BUTTON_ACK_BIT = 1 << 22  # b22: 0.3 s after a distance button press with cruise main on
# b42: only ever with the camera's LAS fault (fleet, 6 runs): 4.4-5.4 s from power-on when the camera starts in a fault
# (route 87, 'System disabled due to poor outdoor visibility' for those first seconds), and with b32 at the radar's
# own shutdown (routes 80, 81)
RADAR_UNAVAILABLE_MSG_BIT = 1 << 42

# CAM_LANEINFO (0x440), which openpilot sends in the camera's place every 0.5 s. Fleet meanings: b40 LAS fault, b42
# with b52-55 the camera blinded (fog, frost), b56 the LDWS buzzer with b57 / b58 LDW left / right (1.1 s); b25-b27
# and b61 are on 4.6-36% of the time, meaning unknown
CAM_LAS_FAULT = 1 << 40
CAM_BLINDED = (1 << 42) | (0xF << 52)
CAM_LDW_BUZZER, CAM_LDW_LEFT, CAM_LDW_RIGHT = 1 << 56, 1 << 57, 1 << 58
# a lane departure as the camera sends it (route 8f, 8 of them): b56 with b57 / b58, and the warning by the LDWS
# setting. Sound: HANDS_WARN_3_BITS (b51-49) 5 too, and the cluster sounds. Vibration: CAM_LKAS's LDW instead, and the
# EPS shakes the wheel. b56 with b57 / b58 alone only shows the lane on the display (route 8f, CANCEL's first two)
CAM_HANDS_WARN = 0b111 << 49
CAM_LDW_SOUND = 0b101 << 49
# fields given an exact value: LAS_STATE (bits 1-0), LANE_STATUS (bits 10-8), HBC_INDICATOR (bits 14-13). Never bit 6,
# the high beam request to the body
CAM_LAS_STATE, CAM_LANE_STATUS, CAM_HBC = 0b11, 0b111 << 8, 0b11 << 13
CAM_NIBBLE_52 = 0xF << 52


def cam_value(name: str, mask: int, value: int, seconds: float = 5.0) -> "CrzCtrlCombo":
  """A combination giving one CAM_LANEINFO field (mask, low bit first) an exact value"""
  shift = (mask & -mask).bit_length() - 1
  return CrzCtrlCombo(name, seconds, cam_flags=(value << shift) & mask, cam_clear=mask)

# A curated set for the cluster test, from mazda_aeb/find_display_events.py over 3,093 commaCarSegments logs and the
# 2022 CX-5's own drives: what the radar sends together, and the parts of it alone, each held about as long as the
# radar holds it. DISPLAY_CODE is 4 bits: the radar's stop-hold code is 14 (b51 + 6), never 6 alone. What each goes
# with is what the logs show, not a documented meaning
CRZ_CTRL_COMBOS = (
  CrzCtrlCombo("hands-on 9 alone", 5.0, hands=9),                     # byte 7 alone: is it the warning?
  CrzCtrlCombo("hands-on b56 only", 5.0, hands=1),                    # the radar only ever sends 0x00 or 0x09
  CrzCtrlCombo("hands-on b59 only", 5.0, hands=8),
  CrzCtrlCombo("hands-on stage 1", 5.0, msg=0, code=1, hands=9),      # 257 of 263 MSG 0/1 runs come with hands 9
  CrzCtrlCombo("hands-on stage 2", 6.0, msg=0, code=14, hands=9),     # follows stage 1 every time, mostly stopped
  CrzCtrlCombo("code 14 alone", 6.0, msg=0, code=14),
  CrzCtrlCombo("stage 2, cruise ends", 0.4, msg=7, code=14, hands=9),
  CrzCtrlCombo("lead moving off", 0.7, msg=11, code=14, hands=9),     # stopped in stage 2, a lead moving (61, 70)
  CrzCtrlCombo("CRUISE CONTROL OFF", 3.0, msg=7, code=1),             # shown in route 79; chime?
  CrzCtrlCombo("brake", 0.5, msg=4, code=2),                          # shown in route 79; chime?
  CrzCtrlCombo("BRAKE!", 0.4, msg=3, code=7),                         # shown with a chime (routes 79, 82)
  CrzCtrlCombo("SBS/SCBS off (b7)", 3.0, flags=SBS_SCBS_OFF_BIT),
  CrzCtrlCombo("distance ack (b22)", 0.3, flags=DISTANCE_BUTTON_ACK_BIT),
  CrzCtrlCombo("b42 alone", 5.0, flags=RADAR_UNAVAILABLE_MSG_BIT),  # the visibility msg, but not at power-on?
  CrzCtrlCombo("b7 held 15 s", 15.0, flags=SBS_SCBS_OFF_BIT),        # 3 s didn't light the lamp (route 87)
  # the camera's side, on openpilot's CAM_LANEINFO; held at least 1.5 s, as it goes out every 0.5 s
  CrzCtrlCombo("cam LAS fault (b40)", 5.0, cam_flags=CAM_LAS_FAULT),  # LKAS malfunction, or the SBS/SCBS lamp?
  CrzCtrlCombo("cam blinded (b42, b52-55)", 5.0, cam_flags=CAM_BLINDED),
  CrzCtrlCombo("cam b25", 5.0, cam_flags=1 << 25),
  CrzCtrlCombo("cam b26", 5.0, cam_flags=1 << 26),
  CrzCtrlCombo("cam b27", 5.0, cam_flags=1 << 27),
  CrzCtrlCombo("cam b61", 5.0, cam_flags=1 << 61),
  CrzCtrlCombo("cam LDW left + buzzer", 1.5, cam_flags=CAM_LDW_LEFT | CAM_LDW_BUZZER),
  CrzCtrlCombo("cam LDW right + buzzer", 1.5, cam_flags=CAM_LDW_RIGHT | CAM_LDW_BUZZER),
  CrzCtrlCombo("cam buzzer alone (b56)", 1.5, cam_flags=CAM_LDW_BUZZER),  # what openpilot sets with steer required
  CrzCtrlCombo("cam b59 alone", 5.0, cam_flags=1 << 59),               # openpilot's HANDS_ON_STEER_WARN_2
  CrzCtrlCombo("cam b51-49 = 7", 5.0, cam_flags=0b111 << 49),          # openpilot's HANDS_WARN_3_BITS
  # which msg the cluster's lane, LAS and HBC display follows: in openpilot-only mode openpilot's CRZ_CTRL keeps its
  # fixed relay (LAS 2, lanes 1, HBC 0), so a change here alone shows whether the cluster reads CAM_LANEINFO
  cam_value("cam LAS 3 cancelled", CAM_LAS_STATE, 3),                 # LAS/LDWS OFF lamp?
  cam_value("cam LAS 1 active", CAM_LAS_STATE, 1),
  cam_value("cam LAS 0 off", CAM_LAS_STATE, 0),
  cam_value("cam lanes 2 both", CAM_LANE_STATUS, 2),
  cam_value("cam lanes 3 left only", CAM_LANE_STATUS, 3),
  cam_value("cam lanes 4 right only", CAM_LANE_STATUS, 4),
  cam_value("cam lanes 0 none", CAM_LANE_STATUS, 0),
  cam_value("cam HBC 1 green", CAM_HBC, 1),
  cam_value("cam HBC 3 orange", CAM_HBC, 3),
  # the lane departure display without its buzzer, and the blinded group in its two parts
  CrzCtrlCombo("cam LDW left alone", 1.5, cam_flags=CAM_LDW_LEFT, cam_clear=CAM_LDW_BUZZER),
  CrzCtrlCombo("cam LDW right alone", 1.5, cam_flags=CAM_LDW_RIGHT, cam_clear=CAM_LDW_BUZZER),
  CrzCtrlCombo("cam b42 alone", 5.0, cam_flags=1 << 42, cam_clear=CAM_NIBBLE_52),
  CrzCtrlCombo("cam b52-55 alone", 5.0, cam_flags=CAM_NIBBLE_52, cam_clear=1 << 42),
  # a whole lane departure warning, as the camera sends one with LDWS set to sound or to vibration
  CrzCtrlCombo("LDW left, sound", 1.5, cam_flags=CAM_LDW_LEFT | CAM_LDW_BUZZER | CAM_LDW_SOUND, cam_clear=CAM_HANDS_WARN),
  CrzCtrlCombo("LDW right, sound", 1.5, cam_flags=CAM_LDW_RIGHT | CAM_LDW_BUZZER | CAM_LDW_SOUND, cam_clear=CAM_HANDS_WARN),
  CrzCtrlCombo("LDW left, vibration", 1.5, cam_flags=CAM_LDW_LEFT | CAM_LDW_BUZZER, cam_clear=CAM_HANDS_WARN,
               lkas_ldw=True),
  CrzCtrlCombo("LDW right, vibration", 1.5, cam_flags=CAM_LDW_RIGHT | CAM_LDW_BUZZER, cam_clear=CAM_HANDS_WARN,
               lkas_ldw=True),
  # between the LAS fault (b40) and the blinded camera (b42), never seen: 0 of 382,200 CCS frames and 0 of 40,447 of
  # our own, nor b41 in the radar's CRZ_CTRL. Route 91: the cluster shows 'System disabled due to poor outdoor
  # visibility', from the radar's copy in its CRZ_CTRL b41 (FSC_POOR_VISIBILITY)
  CrzCtrlCombo("cam b41 poor visibility", 5.0, cam_flags=1 << 41),
)
# what CANCEL plays in turn while moving (MazdaCancelMoving): the CAM_LANEINFO bits the car may only act on at speed
# and with the radar alive, which reads CAM_LANEINFO. Never CRZ_INFO or CRZ_CTRL, so nothing that brakes or ends the
# cruise. The whole lane departure warnings first, then the display alone, then the bits still unknown. The camera
# fault and blinded ones are found (route 8f: the radar relays b40 and b42 to CRZ_CTRL's same bits, the cluster shows
# 'FSC malfunction' and 'SBS/SCBS malfunction' with the HBC warning) and left out: they may make the radar treat the
# camera as down (SBS reduced, MRCC off), in routes 80 and 81 until a restart. b41, between them, last for that reason
MOVING_COMBOS = tuple(next(c for c in CRZ_CTRL_COMBOS if c.name == name) for name in (
  "LDW left, sound", "LDW right, sound", "LDW left, vibration", "LDW right, vibration", "cam LDW left + buzzer",
  "cam b59 alone", "cam b51-49 = 7", "cam b25", "cam b26", "cam b27", "cam b61", "cam b41 poor visibility"))
CRZ_CTRL_BYTE5_MASK = 0x78  # DISPLAY_MSG, bits 3 to 6
CRZ_CTRL_CODE_MASK = 0x0F   # DISPLAY_CODE, bits 0 to 3
CRZ_CTRL_HANDS_MASK = 0x0F  # HANDS_ON_STEER_WARN, byte 7 bits 0 to 3


def combo_crz_ctrl(dat: bytes, combo: CrzCtrlCombo) -> bytes:
  """openpilot's CRZ_CTRL with a combination's display msg, code and hands-on warning in place of its own, and its
  flags set"""
  out = bytearray(dat)
  out[5] = (out[5] & ~CRZ_CTRL_BYTE5_MASK & 0xFF) | (combo.msg << 3)
  out[6] = (out[6] & ~CRZ_CTRL_CODE_MASK & 0xFF) | combo.code
  out[7] = (out[7] & ~CRZ_CTRL_HANDS_MASK & 0xFF) | combo.hands
  return (int.from_bytes(out, "little") | combo.flags).to_bytes(len(out), "little")


class CrzCtrlReplay:
  """Developer only: one of CRZ_CTRL_COMBOS on openpilot's CRZ_CTRL or CAM_LANEINFO for as long as the radar or the
  camera held it, asked for by a request (sequence, index) that changes with each press, or by CANCEL while moving
  (play). CRZ_INFO is untouched. The request param is cleared at every start, so the first one seen is a new press"""
  def __init__(self):
    self.combo: CrzCtrlCombo | None = None  # going out
    self.cycles_left = 0
    self.moving = False  # started by CANCEL while moving
    self.last_seq: int | None = None
    self.played = 0

  @property
  def active(self) -> bool:
    return self.combo is not None

  def update(self, request: tuple[int, int] | None, allowed: bool, cam_allowed: bool | None = None,
             moving_allowed: bool = False) -> None:
    """Every control frame. allowed: as the AEB replay, and that replay not under way. cam_allowed: for a combination
    on CAM_LANEINFO only, which openpilot sends whoever has the radar's msgs (default: as allowed). moving_allowed: for
    one CANCEL started while moving; a tap never gets it"""
    cam_allowed = allowed if cam_allowed is None else cam_allowed
    if self.combo is not None:
      keep = allowed if self.combo.on_crz_ctrl else (moving_allowed if self.moving else cam_allowed)
      if not keep:
        self.combo = None
    if request is None:
      return
    seq, index = request
    if seq == self.last_seq:
      return
    self.last_seq = seq
    if not self.active and 0 <= index < len(CRZ_CTRL_COMBOS):
      combo = CRZ_CTRL_COMBOS[index]
      if allowed if combo.on_crz_ctrl else cam_allowed:
        self.play(combo)

  def play(self, combo: CrzCtrlCombo, moving: bool = False) -> None:
    """moving: started by CANCEL while moving, and kept going on moving_allowed"""
    self.combo = combo
    self.moving = moving
    self.cycles_left = max(round(combo.seconds * 50), 1)  # 50 Hz cycles
    self.played += 1

  def crz_ctrl(self, dat: bytes) -> bytes:
    return combo_crz_ctrl(dat, self.combo) if self.combo is not None and self.combo.on_crz_ctrl else dat

  @property
  def lkas_ldw(self) -> bool:
    """openpilot's CAM_LKAS asks for the lane departure vibration"""
    return self.combo is not None and self.combo.lkas_ldw

  def cam_laneinfo(self, dat: bytes) -> bytes:
    """openpilot's CAM_LANEINFO with the combination's camera bits set"""
    if self.combo is None or not (self.combo.cam_flags or self.combo.cam_clear):
      return dat
    raw = int.from_bytes(dat, "little") & ~self.combo.cam_clear
    return (raw | self.combo.cam_flags).to_bytes(len(dat), "little")

  def next_cycle(self) -> None:
    """Every 20 ms, whoever has the radar's msgs"""
    if self.combo is not None:
      self.cycles_left -= 1
      if self.cycles_left <= 0:
        self.combo = None


class AebReplay:
  def __init__(self, suite: tuple[AebTestCase, ...] = AEB_ABLATION_SUITE, auto_advance: bool = True):
    self.suite = suite
    self.auto_advance = auto_advance
    self.test_idx = 0
    self.active_case: AebTestCase | None = None  # pinned for the duration of one run
    self.delay = 0                               # pre-actuation countdown (trackless cases)
    self.cycle: int | None = None                # CRZ cycle of the pulse under way
    self.row: int | None = None                  # AEB_TRACKS row going out next
    self.cooldown = 0
    self.cancel_last = False
    self.started = 0
    self.aborted = False

  @property
  def active(self) -> bool:
    return self.delay > 0 or self.cycle is not None or self.row is not None

  @property
  def current_case(self) -> AebTestCase:
    return self.active_case if self.active_case is not None else self.suite[self.test_idx]

  def update(self, enabled: bool, allowed: bool, cancel_pressed: bool) -> None:
    """Every control frame. enabled: the developer switch; allowed: openpilot owns the radar's msgs, nothing is
    engaged, slow enough and no gas"""
    pressed = cancel_pressed and not self.cancel_last
    self.cancel_last = cancel_pressed
    self.cooldown = max(self.cooldown - 1, 0)

    if not (enabled and allowed):
      if self.active:
        self.aborted = True
      self.delay = 0
      self.cycle = self.row = None
      self.active_case = None
      return

    if self.delay > 0:
      self.delay -= 1
      if self.delay == 0:
        self.cycle = 0  # start pulse after the 2 s delay
      return

    if pressed and not self.active and self.cooldown == 0:
      tc = self.suite[self.test_idx]
      self.active_case = tc
      self.aborted = False
      if tc.with_tracks:
        self.row = 0
        self.delay = 0
        self.cycle = None
      else:
        self.row = None
        self.delay = REPLAY_PRE_DELAY_FRAMES
        self.cycle = None
      self.cooldown = REPLAY_COOLDOWN_FRAMES
      self.started += 1

  def _finish_if_done(self) -> None:
    """Advance to the next test case only when delay, pulse, and tracks complete cleanly."""
    if self.delay == 0 and self.cycle is None and self.row is None and self.active_case is not None:
      if self.auto_advance and not self.aborted:
        self.test_idx = (self.test_idx + 1) % len(self.suite)
      self.active_case = None

  def crz_info(self, dat: bytes) -> bytes:
    if self.cycle is None or self.cycle >= AEB_INFO_FRAMES or self.active_case is None:
      return dat
    return aeb_crz_info(dat, self.cycle, self.active_case)

  def crz_ctrl(self, dat: bytes) -> bytes:
    if self.cycle is None or self.active_case is None or not self.active_case.set_crz_ctrl:
      return dat
    return aeb_crz_ctrl(dat)

  def radar_msgs(self, msgs: list, counter: int) -> list:
    """openpilot's radar msgs (mazdacan.create_radar_msgs) of one cycle, with the logged ones while the tracks play"""
    return msgs if self.row is None else aeb_radar_msgs(msgs, self.row, counter)

  def next_cycle(self) -> None:
    """After each CRZ cycle sent"""
    if self.cycle is not None:
      self.cycle += 1
      if self.cycle >= max(AEB_INFO_FRAMES, AEB_CTRL_FRAMES):
        self.cycle = None
        self._finish_if_done()

  def next_row(self) -> None:
    """After each cycle of the radar's other msgs sent (10 Hz)"""
    if self.row is not None:
      if self.row == AEB_TRACK_ONSET:
        self.cycle = 0  # the pulse, from the next CRZ cycle
      self.row += 1
      if self.row >= len(AEB_TRACKS):
        self.row = None
        self._finish_if_done()

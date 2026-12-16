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
A CANCEL press starts the pulse. It stops at once, back to plain standby frames, when the replay is no longer allowed.
The route's sendcan and CRZ_EVENTS, TRACTION.BRAKE and the brake pressure show what came of it.
"""
from opendbc.car.mazda.mazdacan import crz_info_inverted_sum

AEB_INFO_FRAMES = 15        # CRZ_INFO cycles (50 Hz) of the pulse
AEB_INFO_BIT44_FRAMES = 10  # of them with bit 44
AEB_CTRL_FRAMES = 20        # CRZ_CTRL cycles with the code
AEB_ERROR_STATUS = 0x8D
REPLAY_MAX_SPEED = 20 / 3.6  # m/s: a parking lot, as the logged event (vEgo ~6 m/s)
REPLAY_COOLDOWN_FRAMES = 500  # control frames (5 s) from one start to the next


def aeb_crz_info(dat: bytes, cycle: int) -> bytes:
  """openpilot's standby CRZ_INFO with the AEB bits of the given pulse cycle"""
  out = bytearray(dat)
  out[0] = AEB_ERROR_STATUS
  if cycle > 0:
    out[4] &= ~0x04 & 0xFF  # ACC_SET_ALLOWED
  if cycle < AEB_INFO_BIT44_FRAMES:
    out[5] |= 0x10
  out[6] |= 0x20
  out[7] = crz_info_inverted_sum(out)
  return bytes(out)


def aeb_crz_ctrl(dat: bytes) -> bytes:
  out = bytearray(dat)
  out[5] |= 0x18
  out[6] |= 0x07
  return bytes(out)


class AebReplay:
  def __init__(self):
    self.cycle: int | None = None  # CRZ cycle of the pulse under way
    self.cooldown = 0
    self.cancel_last = False
    self.started = 0

  @property
  def active(self) -> bool:
    return self.cycle is not None

  def update(self, enabled: bool, allowed: bool, cancel_pressed: bool) -> None:
    """Every control frame. enabled: the developer switch; allowed: openpilot owns the radar's msgs, nothing is
    engaged, slow enough and no gas"""
    pressed = cancel_pressed and not self.cancel_last
    self.cancel_last = cancel_pressed
    self.cooldown = max(self.cooldown - 1, 0)
    if not (enabled and allowed):
      self.cycle = None
    elif pressed and self.cycle is None and self.cooldown == 0:
      self.cycle = 0
      self.cooldown = REPLAY_COOLDOWN_FRAMES
      self.started += 1

  def crz_info(self, dat: bytes) -> bytes:
    if self.cycle is None or self.cycle >= AEB_INFO_FRAMES:
      return dat
    return aeb_crz_info(dat, self.cycle)

  def crz_ctrl(self, dat: bytes) -> bytes:
    return dat if self.cycle is None else aeb_crz_ctrl(dat)

  def next_cycle(self) -> None:
    """After each CRZ cycle sent"""
    if self.cycle is not None:
      self.cycle += 1
      if self.cycle >= max(AEB_INFO_FRAMES, AEB_CTRL_FRAMES):
        self.cycle = None

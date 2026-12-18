"""
Developer only: why stock+OP stops never get the body's hold. Run in openpilot-only mode, where openpilot's stops get
it (HOLD_STATE 3 in 3.3 to 4.2 s, routes 32 to 62), this puts the radar's frames of stock+OP back on the bus.

In stock+OP every 20 ms carries two CRZ_INFO: openpilot's copy, counter k+1, and 15 to 17 ms later the radar's own
next frame with the same counter, STOPPING clear and its own command. The PCM drops the radar's as a repeat
(reports/mazda-pcm-crz-info.md); the hold never came in 13 s (drive 8c seg 8, reports/mazda-stop-glide-8c-8e.md).
Here, while openpilot holds a stop with its stop bits, a second CRZ_INFO goes out on the control frame between two
of openpilot's: a copy of openpilot's last one, same counter, so the PCM drops it too. Variants:

  STOP_CLEARED  STOPPING and STOPPING_2 cleared, the command openpilot's: what the radar's frame says, less its +1.9
  DUPLICATE     unchanged, an exact repeat

If only STOP_CLEARED loses the hold, what decides it reads every frame and the radar's STOPPING 0 is the cause. If
both lose it, repeated counters are. If neither does, the radar's frames aren't the cause. The command stays
openpilot's in both, so a PCM that took one would still brake as asked.

It runs from the first frame openpilot sends its stop bits at a standstill until it stops sending them (the body
took the hold, or the stop was let go) or for at most MAX_FRAMES, then not again until the car has moved.
"""
from opendbc.car.mazda.mazdacan import crz_info_inverted_sum

OFF, STOP_CLEARED, DUPLICATE = 0, 1, 2
MAX_FRAMES = 1000  # control frames, 10 s


def interleaved_frame(dat: bytes, variant: int) -> bytes:
  """openpilot's CRZ_INFO as the variant has it: STOP_CLEARED without STOPPING (bit 42) and STOPPING_2 (bit 52)"""
  if variant != STOP_CLEARED:
    return dat
  out = bytearray(dat)
  out[5] &= 0xFB
  out[6] &= 0xEF
  out[7] = crz_info_inverted_sum(out)
  return bytes(out)


class StopInterleave:
  def __init__(self):
    self.last: dict[int, bytes] = {}  # openpilot's last CRZ_INFO per bus
    self.frames = 0  # control frames of this stop the test has run
    self.done = False  # this stop's run is over: wait for the car to move

  def sent(self, bus: int, dat: bytes) -> None:
    """openpilot's own CRZ_INFO, as it went out"""
    self.last[bus] = dat

  def update(self, variant: int, stop_bits: bool, standstill: bool) -> dict[int, bytes]:
    """Every control frame. stop_bits: openpilot sends STOPPING. Returns the frames to send, by bus, while the test
    runs: the car controller sends them on the frames between openpilot's own CRZ_INFO"""
    if not standstill:
      self.frames, self.done = 0, False
    if variant not in (STOP_CLEARED, DUPLICATE) or not (stop_bits and standstill) or self.done:
      if self.frames:
        self.done = True  # its stop bits ended: the hold came, or the stop was let go
      return {}
    self.frames += 1
    if self.frames > MAX_FRAMES:
      self.done = True
      return {}
    # behind openpilot's frames with its stop bits only: the first control frame of a stop follows one without
    return {bus: interleaved_frame(dat, variant) for bus, dat in self.last.items() if dat[5] & 0x04}

  @property
  def active(self) -> bool:
    return 0 < self.frames <= MAX_FRAMES and not self.done

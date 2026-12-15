"""Probing the PCM's counter rule on CRZ_INFO while the stock radar drives.

zoompilot's counter race rests on an inference: the PCM drops a CRZ_INFO whose counter repeats the one it last
accepted and takes any other value. Their race only proves k+1. This sends single probe frames, copies of the radar's
own CRZ_INFO with the counter under test and ACCEL_CMD shifted by PROBE_ACCEL_DELTA, while the driver's MRCC drives,
and the PCM shows what it accepted in CRZ_EVENTS.ACCEL_REQUEST, which echoes the ACCEL_CMD it acts on (drive 31:
equal on 80 % of 50 ms rows one row later). Nothing is read back here; the route's log is scored offline.

Each probe goes out on the control frame the radar's frame arrived in, 3 to 16 ms after it hit the wire (route 45:
pandad polls every 10 ms, card sends 2.6 ms after the batch), so it lands before the radar's next frame. An accepted
probe moves the PCM's command by PROBE_ACCEL_DELTA for one 20 ms cycle, and under the rule a k+1 probe also costs the
radar's next frame, 40 ms in all. 0.05 m/s^2 is a tenth of a light brake.

PROBE_OFFSETS are tried in turn, one a second: the radar's own counter (a repeat), the next (the race's), the
previous, +4 and +8 (the opposite value).
"""
from dataclasses import dataclass

from opendbc.car.mazda.mazdacan import crz_info_inverted_sum

CRZ_INFO_ADDR = 0x21b
PROBE_OFFSETS = (0, 1, -1, 4, 8)  # added to the radar's counter
PROBE_PERIOD_FRAMES = 100         # one probe a second
PROBE_ACCEL_DELTA = 0.05          # m/s^2 over the radar's ACCEL_CMD: shows in CRZ_EVENTS, not in the seat
PROBE_MIN_SPEED = 10.             # m/s: cruising, above any moving takeover and well off a stop


def crz_info_probe(stock: bytes, counter: int, accel_delta: float) -> bytes | None:
  """A copy of the radar's engaged CRZ_INFO with the counter given and ACCEL_CMD shifted by accel_delta (m/s^2).
  None for anything but the radar's engaged frame with a checksum we reproduce: never send a guess"""
  if len(stock) != 8 or not (stock[4] & 0x02) or crz_info_inverted_sum(stock) != stock[7]:  # ACC_ACTIVE is bit 33
    return None
  dat = bytearray(stock)
  raw = ((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)  # ACCEL_CMD, 13 bits from bit 17, 1/1024 m/s^2
  raw = min(max(raw + round(accel_delta * 1024), 0), 0x1FFF)
  dat[2] = (dat[2] & 0xFC) | (raw >> 11)
  dat[3] = (raw >> 3) & 0xFF
  dat[4] = (dat[4] & 0x1F) | ((raw & 0x07) << 5)
  dat[6] = (dat[6] & 0xF0) | (counter % 16)  # CTR, the low nibble
  dat[7] = crz_info_inverted_sum(dat)
  return bytes(dat)


@dataclass(frozen=True)
class ProbeSent:
  frame: int
  offset: int
  radar_counter: int
  counter: int  # as sent


class RadarProbe:
  def __init__(self):
    self.frames_since = PROBE_PERIOD_FRAMES  # the first allowed frame probes
    self.next = 0  # into PROBE_OFFSETS
    self.last: ProbeSent | None = None
    self.sent = 0

  def update(self, enabled: bool, allowed: bool, stock_frame: bytes | None, frame: int) -> bytes | None:
    """One control frame. stock_frame: the radar's CRZ_INFO received this frame, None when none came. Returns the
    probe to send on bus 0, or None"""
    self.frames_since += 1
    if not (enabled and allowed) or stock_frame is None or self.frames_since < PROBE_PERIOD_FRAMES:
      return None
    offset = PROBE_OFFSETS[self.next]
    radar_counter = stock_frame[6] & 0x0F
    dat = crz_info_probe(stock_frame, radar_counter + offset, PROBE_ACCEL_DELTA)
    if dat is None:
      return None
    self.next = (self.next + 1) % len(PROBE_OFFSETS)
    self.frames_since = 0
    self.last = ProbeSent(frame, offset, radar_counter, (radar_counter + offset) % 16)
    self.sent += 1
    return dat

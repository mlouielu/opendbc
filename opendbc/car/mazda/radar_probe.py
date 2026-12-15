"""Probing the PCM's counter rule on CRZ_INFO while the stock radar drives.

zoompilot's counter race rests on an inference: the PCM drops a CRZ_INFO whose counter repeats the one it last
accepted and takes any other value. Their race only proves k+1. This sends probe frames, copies of the radar's own
CRZ_INFO with the counter under test and ACCEL_CMD shifted by PROBE_ACCEL_DELTA, while the driver's MRCC drives, and
the PCM shows what it accepted in CRZ_EVENTS.ACCEL_REQUEST, which echoes the ACCEL_CMD it acts on (drive 31: equal on
80 % of 50 ms rows one row later). Nothing is read back here; the route's log is scored offline (probe_scan.py).

PROBE_TESTS run in turn, PROBE_PERIOD_FRAMES apart so each starts from the radar's own frame as the last accepted:
  single, offset  one copy with the radar's counter + offset: 0 a repeat, +1 the race's, -1, +4, +8 the opposite value
  race, n         for n radar frames, a copy with its counter + 1 right after each: the race itself, held n cycles
  dup, n          for n control frames (100 Hz), a copy of the latest radar frame with its counter + 1 every frame:
                  two copies per 20 ms window, the second a repeat of the first (the scheme that needs no phase lock)
Each copy goes out on the control frame the radar's frame arrived in, 3 to 16 ms after it hit the wire (route 45:
pandad polls every 10 ms, card sends 2.6 ms after the batch), so it lands before the radar's next frame. An accepted
copy moves the PCM's command by PROBE_ACCEL_DELTA for one 20 ms cycle, a sequence for its length. 0.05 m/s^2 is a
tenth of a light brake. A sequence stops at once when the probe is no longer allowed.
"""
from dataclasses import dataclass

from opendbc.car.mazda.mazdacan import crz_info_inverted_sum

CRZ_INFO_ADDR = 0x21b
PROBE_TESTS = (("single", 0), ("single", 1), ("single", -1), ("single", 4), ("single", 8), ("race", 5), ("dup", 10))
PROBE_PERIOD_FRAMES = 100         # one test a second, from the end of the last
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
  test: str
  offset: int
  radar_counter: int
  counter: int  # as sent


class RadarProbe:
  def __init__(self):
    self.frames_since = PROBE_PERIOD_FRAMES  # the first allowed frame probes
    self.next = 0           # into PROBE_TESTS
    self.remaining = 0      # of the sequence under way: radar frames (race) or control frames (dup)
    self.template: bytes | None = None  # the latest radar frame, for dup
    self.last: ProbeSent | None = None
    self.sent = 0

  @property
  def active(self) -> bool:
    return self.remaining > 0

  def _copy(self, stock: bytes, test: str, offset: int, frame: int) -> bytes | None:
    radar_counter = stock[6] & 0x0F
    dat = crz_info_probe(stock, radar_counter + offset, PROBE_ACCEL_DELTA)
    if dat is not None:
      self.last = ProbeSent(frame, test, offset, radar_counter, (radar_counter + offset) % 16)
      self.sent += 1
    return dat

  def _done(self):
    self.remaining = 0
    self.frames_since = 0
    self.next = (self.next + 1) % len(PROBE_TESTS)

  def update(self, enabled: bool, allowed: bool, stock_frame: bytes | None, frame: int) -> bytes | None:
    """One control frame. stock_frame: the radar's CRZ_INFO received this frame, None when none came. Returns the
    copy to send on bus 0, or None"""
    if stock_frame is not None:
      self.template = stock_frame
    if not (enabled and allowed):
      if self.active:
        self._done()  # cut short: on to the next test, after the usual gap
      self.frames_since = min(self.frames_since + 1, PROBE_PERIOD_FRAMES)
      return None

    test, n = PROBE_TESTS[self.next]
    if self.active:
      if test == "race":
        if stock_frame is None:
          return None
        dat = self._copy(stock_frame, test, 1, frame)
      else:  # dup: every control frame, the latest radar frame's counter + 1
        dat = self._copy(self.template, test, 1, frame) if self.template is not None else None
      self.remaining -= 1
      if self.remaining == 0:
        self._done()
      return dat

    self.frames_since += 1
    if stock_frame is None or self.frames_since < PROBE_PERIOD_FRAMES:
      return None  # every test starts on the frame a radar frame came in
    if test == "single":
      dat = self._copy(stock_frame, test, n, frame)
      if dat is not None:
        self._done()
      return dat
    # a sequence: the first copy now, the rest on the frames to come
    dat = self._copy(stock_frame, test, 1, frame)
    if dat is None:
      return None
    self.remaining = n - 1
    if self.remaining == 0:
      self._done()
    return dat

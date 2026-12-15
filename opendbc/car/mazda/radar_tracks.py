"""The stock radar's track slots (0x361 to 0x364, 10 Hz on bus 0) as radar points.

Each slot carries one object: DIST_OBJ (range), ANG_OBJ (bearing, positive to the right) and RELV_OBJ (range rate).
An empty slot reads DIST_OBJ 255.9375. The slots are only there while the radar is alive: silenced for the takeover
it sends nothing, the points go stale and none are reported, which is not a fault.

A slot keeps its object from one msg to the next, but now and then it is given another (14 jumps of over 3 m in
8,584 msgs of slot 0x361, drives 0-a). radard runs one Kalman filter per track id, so a new object needs a new id.
Validation gate, Bar-Shalom & Fortmann, Tracking and Data Association (1988): a measurement further than a gate from
where the track was predicted to be isn't that track. The prediction is the last range plus its range rate over the
time since. HEURISTIC: the gate's size, NEW_TRACK_GATE, is a fixed 3 m and not scaled by a measurement covariance,
which the radar doesn't give.
"""
import math
from dataclasses import dataclass

TRACK_ADDRS = (0x361, 0x362, 0x363, 0x364)  # 0x365 and 0x366 aren't decoded
EMPTY_DIST = 255.     # m, at or over it the slot is empty
STALE_FRAMES = 30     # control frames (0.3 s, three track periods) without the slot's msg before its point is dropped
NEW_TRACK_GATE = 3.   # m off the predicted range: another object
DT_FRAME = 0.01       # s, a control frame


@dataclass
class Track:
  track_id: int
  dist: float   # m, range
  angle: float  # deg, positive to the right
  relv: float   # m/s, range rate
  age: int = 0  # control frames since its msg

  @property
  def d_rel(self) -> float:
    return self.dist * math.cos(math.radians(self.angle))

  @property
  def y_rel(self) -> float:
    # the car frame's y is positive to the left
    return -self.dist * math.sin(math.radians(self.angle))


class TrackSlots:
  def __init__(self):
    self.slots: dict[int, Track] = {}
    self.next_id = 0

  def measure(self, slot: int, dist: float, angle: float, relv: float) -> None:
    """A slot's msg"""
    if dist >= EMPTY_DIST:
      self.slots.pop(slot, None)
      return
    track = self.slots.get(slot)
    if track is None or abs(dist - (track.dist + track.relv * track.age * DT_FRAME)) > NEW_TRACK_GATE:
      track = self.slots[slot] = Track(self.next_id, dist, angle, relv)
      self.next_id += 1
    track.dist, track.angle, track.relv, track.age = dist, angle, relv, 0

  def tick(self) -> None:
    """One control frame, after its msgs"""
    for slot, track in list(self.slots.items()):
      track.age += 1
      if track.age > STALE_FRAMES:
        del self.slots[slot]

  @property
  def tracks(self) -> list[Track]:
    return [self.slots[s] for s in sorted(self.slots)]

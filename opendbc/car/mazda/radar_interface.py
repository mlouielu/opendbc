from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.mazda.radar_tracks import TRACK_ADDRS, TrackSlots
from opendbc.car.mazda.values import DBC

RADAR_BUS = 0
PUBLISH_FRAMES = 5  # radar points at 20 Hz, as radarTracks is declared, from tracks that come at 10 Hz


class RadarInterface(RadarInterfaceBase):
  """The stock radar's tracks (radar_tracks.py). They are there while the radar is alive, stock MRCC or the radar
  shadow, and gone while openpilot has silenced it: then the points are empty, without an error, and the lead is
  vision's alone"""
  def __init__(self, CP):
    super().__init__(CP)
    self.slots = TrackSlots()
    if not CP.radarUnavailable and Bus.radar in DBC[CP.carFingerprint]:
      # no frequency to check: the radar goes quiet on purpose
      messages = [(addr, float('nan')) for addr in TRACK_ADDRS]
      self.rcp = CANParser(DBC[CP.carFingerprint][Bus.radar], messages, RADAR_BUS)

  def update(self, can_strings):
    # on the control frames, not on a trigger msg: with the radar silenced none would ever come
    self.frame += 1
    if self.rcp is not None:
      for addr in sorted(self.rcp.update(can_strings)):
        if addr in TRACK_ADDRS:
          msg = self.rcp.vl[addr]
          self.slots.measure(addr, msg["DIST_OBJ"], msg["ANG_OBJ"], msg["RELV_OBJ"])
      self.slots.tick()
    if self.frame % PUBLISH_FRAMES != 0:
      return None

    ret = structs.RadarData()
    points = []
    for track in self.slots.tracks:
      pt = structs.RadarData.RadarPoint()
      pt.trackId = track.track_id
      pt.dRel = track.d_rel
      pt.yRel = track.y_rel
      pt.vRel = track.relv
      points.append(pt)
    ret.points = points
    return ret

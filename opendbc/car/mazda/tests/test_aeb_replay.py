import unittest

from opendbc.car.mazda.aeb_replay import (AEB_CTRL_FRAMES, AEB_INFO_FRAMES, AEB_TRACK_ADDRS, AEB_TRACK_ONSET, AEB_TRACKS,
                                          CRZ_CTRL_COMBOS, REPLAY_COOLDOWN_FRAMES, AebReplay, CrzCtrlReplay,
                                          aeb_crz_ctrl, aeb_crz_info, combo_crz_ctrl)
from opendbc.car.mazda.mazdacan import create_radar_msgs, crz_info_inverted_sum

# the logged event's frames (mazda_aeb/results/incident_frames.csv): its first AEB frame has counter 15
CRZ_CTRL_STANDBY = bytes.fromhex("036087a000000000")
CRZ_CTRL_AEB = bytes.fromhex("036087a000180700")
LOGGED_AEB = {  # pulse cycle: the radar's frame
  0: bytes.fromhex("8dffe3ffc4902f0e"),
  1: bytes.fromhex("8dffe3ffc0902021"),
  9: bytes.fromhex("8dffe3ffc0902819"),  # bit 44's last frame
  10: bytes.fromhex("8dffe3ffc0802928"),
  14: bytes.fromhex("8dffe3ffc0802d24"),
}


def standby(counter: int) -> bytes:
  """the radar's standby frame with main on and ACC_SET_ALLOWED, as just before the event"""
  dat = bytes.fromhex("01ffe3ffc480") + bytes([counter % 16])
  return dat + bytes([crz_info_inverted_sum(dat)])


class TestAebFrames(unittest.TestCase):
  def test_reproduces_the_logged_frames(self):
    for cycle, logged in LOGGED_AEB.items():
      self.assertEqual(logged, aeb_crz_info(standby(15 + cycle), cycle), cycle)
    self.assertEqual(CRZ_CTRL_AEB, aeb_crz_ctrl(CRZ_CTRL_STANDBY))


# the logged track and fixed frames around the pulse (mazda_aeb/results/incident_frames.csv), with their counters
LOGGED_TRACKS = {
  (0x362, 22.320): bytes.fromhex("096147f3fc079986"),  # the target at 9.38 m, +5.1 deg, closing 6.06 m/s
  (0x361, 22.320): bytes.fromhex("244e71fc1ccf4c86"),
  (0x499, 22.320): bytes.fromhex("0008c00000000000"),
}
ROW = {22.320: AEB_TRACK_ONSET}


class TestAebTracks(unittest.TestCase):
  def test_reproduces_the_logged_frames(self):
    for (addr, t), logged in LOGGED_TRACKS.items():
      replay = AebReplay()
      replay.row = ROW[t]
      out = {a: d for a, d, _ in replay.radar_msgs(create_radar_msgs(0, logged[7] & 0x0F), logged[7] & 0x0F)}
      self.assertEqual(logged, out[addr], hex(addr))

  def test_every_radar_msg_and_only_those(self):
    replay = AebReplay()
    replay.row = 0
    empty = create_radar_msgs(2, 5)
    out = replay.radar_msgs(empty, 5)
    self.assertEqual(sorted(AEB_TRACK_ADDRS), sorted(a for a, _, _ in empty))
    self.assertEqual([(a, b) for a, _, b in empty], [(a, b) for a, _, b in out])
    for (addr, dat, _), row in zip(out, (AEB_TRACKS[0][AEB_TRACK_ADDRS.index(a)] for a, _, _ in out), strict=True):
      if addr != 0x499:
        self.assertEqual(5, dat[7] & 0x0F)  # openpilot's counter
      self.assertEqual(bytes.fromhex(row)[:7], dat[:7])

  def test_the_target_closes_in_slot_0x362(self):
    dist = [int(r[AEB_TRACK_ADDRS.index(0x362)][:3], 16) / 16 for r in AEB_TRACKS]
    self.assertTrue(all(b < a for a, b in zip(dist, dist[1:], strict=False)))
    self.assertEqual(9.375, dist[AEB_TRACK_ONSET])


class TestAebReplay(unittest.TestCase):
  def run_replay(self, replay, frames, enabled=True, allowed=True, cancel=None):
    """frames control frames, a CRZ cycle every other one and the other radar msgs every tenth, as the car
    controller sends them. Returns the CRZ_INFO and CRZ_CTRL sent per cycle, and the radar msgs per 10 Hz cycle"""
    out, tracks = [], []
    for f in range(frames):
      replay.update(enabled, allowed, cancel(f) if cancel else False)
      if f % 2 == 0:
        out.append((replay.crz_info(standby(f // 2)), replay.crz_ctrl(CRZ_CTRL_STANDBY)))
        replay.next_cycle()
      if f % 10 == 0:
        tracks.append(replay.radar_msgs(create_radar_msgs(0, f // 10), f // 10))
        replay.next_row()
    self.tracks = tracks
    return out

  def replayed_rows(self):
    """the 10 Hz cycles that carried the logged frames"""
    empty = {a: d[:7] for a, d, _ in create_radar_msgs(0, 0)}
    return [i for i, msgs in enumerate(self.tracks) if any(a == 0x362 and d[:7] != empty[a] for a, d, _ in msgs)]

  def aeb_cycles(self, out):
    return [i for i, (info, _) in enumerate(out) if info[0] == 0x8D], [i for i, (_, ctrl) in enumerate(out) if ctrl[6] & 0x07]

  def test_one_pulse_per_press(self):
    replay = AebReplay()
    out = self.run_replay(replay, 400, cancel=lambda f: 10 <= f < 40)  # held 0.3 s
    # the tracks from the press's own 10 Hz cycle (frame 10), every row once
    self.assertEqual(list(range(1, 1 + len(AEB_TRACKS))), self.replayed_rows())
    # the bits from the CRZ cycle after the onset row, 20 ms later
    onset = (1 + AEB_TRACK_ONSET) * 5 + 1
    info, ctrl = self.aeb_cycles(out)
    self.assertEqual(list(range(onset, onset + AEB_INFO_FRAMES)), info)
    self.assertEqual(list(range(onset, onset + AEB_CTRL_FRAMES)), ctrl)
    self.assertEqual(1, replay.started)
    self.assertFalse(replay.active)
    for i, (dat, _) in enumerate(out):
      self.assertEqual(crz_info_inverted_sum(dat), dat[7], i)
      self.assertEqual((i % 16), dat[6] & 0x0F)  # openpilot's own counter throughout

  def test_nothing_unless_enabled_and_allowed(self):
    for enabled, allowed in ((False, True), (True, False)):
      out = self.run_replay(AebReplay(), 400, enabled, allowed, cancel=lambda f: f == 10)
      self.assertEqual(([], []), self.aeb_cycles(out))
      self.assertEqual([], self.replayed_rows())

  def test_stops_at_once_when_no_longer_allowed(self):
    for stop_at in (5, (AEB_TRACK_ONSET + 3) * 10):  # while the tracks lead up, and in the pulse
      replay = AebReplay()
      self.run_replay(replay, stop_at, cancel=lambda f: f == 0)
      self.assertTrue(replay.active)
      replay.update(True, False, False)
      self.assertFalse(replay.active)
      self.assertEqual(standby(3), replay.crz_info(standby(3)))
      self.assertEqual(create_radar_msgs(0, 3), replay.radar_msgs(create_radar_msgs(0, 3), 3))

  def test_cooldown_between_presses(self):
    replay = AebReplay()
    self.run_replay(replay, REPLAY_COOLDOWN_FRAMES - 10, cancel=lambda f: f in (0, 100))  # second press too soon
    self.assertEqual(1, replay.started)
    self.run_replay(replay, 20, cancel=lambda f: f == 15)
    self.assertEqual(2, replay.started)


class TestCrzCtrlReplay(unittest.TestCase):
  def run_combo(self, replay, frames, request=None, allowed=True):
    """frames control frames, a CRZ cycle every other one. Returns the CRZ_CTRL sent per cycle"""
    out = []
    for f in range(frames):
      replay.update(request(f) if request else None, allowed)
      if f % 2 == 0:
        out.append(replay.crz_ctrl(CRZ_CTRL_STANDBY))
        replay.next_cycle()
    return out

  def test_the_logged_collision_warning(self):
    self.assertEqual(CRZ_CTRL_AEB, combo_crz_ctrl(CRZ_CTRL_STANDBY, 0x18, 7))

  def test_combos(self):
    for byte5, code, seconds, name in CRZ_CTRL_COMBOS:
      dat = combo_crz_ctrl(CRZ_CTRL_STANDBY, byte5, code)
      self.assertEqual((byte5, code), (dat[5] & 0x78, dat[6] & 0x07), name)
      self.assertEqual((CRZ_CTRL_STANDBY[5] & 0x87, CRZ_CTRL_STANDBY[6] & 0xF8), (dat[5] & 0x87, dat[6] & 0xF8))
      self.assertEqual(CRZ_CTRL_STANDBY[:5] + CRZ_CTRL_STANDBY[7:], dat[:5] + dat[7:])
      self.assertTrue(0.2 <= seconds <= 5.0)
    self.assertNotIn((0x04, 0), [(b, c) for b, c, _, _ in CRZ_CTRL_COMBOS])
    self.assertNotIn((0x01, 0), [(b, c) for b, c, _, _ in CRZ_CTRL_COMBOS])

  def test_plays_each_press_for_its_length(self):
    for index, (byte5, code, seconds, _) in enumerate(CRZ_CTRL_COMBOS):
      replay = CrzCtrlReplay()
      out = self.run_combo(replay, 800, request=lambda f, i=index: (1 if f >= 10 else 0, i))
      played = [i for i, d in enumerate(out) if (d[5] & 0x78, d[6] & 0x07) == (byte5, code)]
      self.assertEqual(round(seconds * 50), len(played), index)
      self.assertEqual(list(range(played[0], played[0] + len(played))), played)
      self.assertEqual(1, replay.played)
      self.assertFalse(replay.active)

  def test_a_request_from_before_doesnt_play(self):
    replay = CrzCtrlReplay()
    out = self.run_combo(replay, 100, request=lambda f: (7, 4))
    self.assertEqual(0, replay.played)
    self.assertTrue(all(d == CRZ_CTRL_STANDBY for d in out))

  def test_nothing_unless_allowed(self):
    replay = CrzCtrlReplay()
    out = self.run_combo(replay, 100, request=lambda f: (1 if f >= 10 else 0, 0), allowed=False)
    self.assertEqual(0, replay.played)
    self.assertTrue(all(d == CRZ_CTRL_STANDBY for d in out))

  def test_stops_at_once_when_no_longer_allowed(self):
    replay = CrzCtrlReplay()
    self.run_combo(replay, 20, request=lambda f: (1 if f >= 2 else 0, 0))
    self.assertTrue(replay.active)
    replay.update((1, 0), False)
    self.assertFalse(replay.active)
    self.assertEqual(CRZ_CTRL_STANDBY, replay.crz_ctrl(CRZ_CTRL_STANDBY))

  def test_a_press_while_playing_is_dropped(self):
    replay = CrzCtrlReplay()
    self.run_combo(replay, 600, request=lambda f: (0 if f < 2 else 1 if f < 50 else 2, 0))  # second press mid-play
    self.assertEqual(1, replay.played)


if __name__ == "__main__":
  unittest.main()

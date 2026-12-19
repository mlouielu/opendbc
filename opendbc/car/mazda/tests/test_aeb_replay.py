import unittest

from opendbc.car.mazda.aeb_replay import (AEB_ABLATION_SUITE, AEB_ABLATION_SUITE_82, SBS_STATUS_SUITE, AEB_CTRL_FRAMES, AEB_INFO_FRAMES, AEB_TRACK_ADDRS,
                                          AEB_TRACK_ONSET, AEB_TRACKS, CRZ_CTRL_COMBOS, MOVING_COMBOS, REPLAY_COOLDOWN_FRAMES,
                                          REPLAY_PRE_DELAY_FRAMES, AebReplay, CrzCtrlCombo, CrzCtrlReplay,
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
    full_idx = next(i for i, tc in enumerate(AEB_ABLATION_SUITE_82) if tc.test_id == "FULL_WITH_TRACKS")
    replay = AebReplay(AEB_ABLATION_SUITE_82)
    replay.test_idx = full_idx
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
    self.assertEqual((full_idx + 1) % len(AEB_ABLATION_SUITE_82), replay.test_idx)
    for i, (dat, _) in enumerate(out):
      self.assertEqual(crz_info_inverted_sum(dat), dat[7], i)
      self.assertEqual((i % 16), dat[6] & 0x0F)  # openpilot's own counter throughout

  def test_auto_advances_through_suite(self):
    replay = AebReplay(AEB_ABLATION_SUITE_82)
    self.assertEqual(0, replay.test_idx)
    # press at frame 10 -> 2 s delay (REPLAY_PRE_DELAY_FRAMES = 200) -> pulse at cycle (10 + 200) // 2 = 105
    out = self.run_replay(replay, 300, cancel=lambda f: f == 10)
    self.assertEqual([], self.replayed_rows())
    info, ctrl = self.aeb_cycles(out)
    self.assertEqual(list(range(105, 105 + AEB_INFO_FRAMES)), info)  # ERR_ONLY sets byte 0 to 0x8D
    self.assertEqual([], ctrl)
    self.assertEqual(1, replay.started)
    self.assertEqual(1, replay.test_idx)

    # wait out cooldown and verify the next case runs automatically
    replay.cooldown = 0
    out2 = self.run_replay(replay, 300, cancel=lambda f: f == 10)
    info2, ctrl2 = self.aeb_cycles(out2)
    self.assertEqual([], info2)  # ACC_LOCKOUT_ONLY leaves byte 0 at standby
    self.assertEqual([], ctrl2)
    self.assertEqual(2, replay.started)
    self.assertEqual(2, replay.test_idx)

  def test_abort_does_not_advance(self):
    replay = AebReplay(AEB_ABLATION_SUITE_82)
    self.run_replay(replay, 50, cancel=lambda f: f == 0)  # inside the 2 s delay
    self.assertTrue(replay.active)
    self.assertEqual(0, replay.test_idx)
    replay.update(True, False, False)
    self.assertFalse(replay.active)
    self.assertTrue(replay.aborted)
    self.assertEqual(0, replay.test_idx)  # stays on aborted case

  def test_nothing_unless_enabled_and_allowed(self):
    for enabled, allowed in ((False, True), (True, False)):
      out = self.run_replay(AebReplay(AEB_ABLATION_SUITE_82), 400, enabled, allowed, cancel=lambda f: f == 10)
      self.assertEqual(([], []), self.aeb_cycles(out))
      self.assertEqual([], self.replayed_rows())

  def test_stops_at_once_when_no_longer_allowed(self):
    full_idx = next(i for i, tc in enumerate(AEB_ABLATION_SUITE_82) if tc.test_id == "FULL_WITH_TRACKS")
    for stop_at in (5, (AEB_TRACK_ONSET + 3) * 10):  # while the tracks lead up, and in the pulse
      replay = AebReplay(AEB_ABLATION_SUITE_82)
      replay.test_idx = full_idx
      self.run_replay(replay, stop_at, cancel=lambda f: f == 0)
      self.assertTrue(replay.active)
      replay.update(True, False, False)
      self.assertFalse(replay.active)
      self.assertEqual(standby(3), replay.crz_info(standby(3)))
      self.assertEqual(create_radar_msgs(0, 3), replay.radar_msgs(create_radar_msgs(0, 3), 3))

  def test_cooldown_between_presses(self):
    replay = AebReplay(AEB_ABLATION_SUITE_82)
    self.run_replay(replay, REPLAY_COOLDOWN_FRAMES - 10, cancel=lambda f: f in (0, 100))  # second press too soon
    self.assertEqual(1, replay.started)
    self.run_replay(replay, 20, cancel=lambda f: f == 15)
    self.assertEqual(2, replay.started)

  def test_auto_advances_through_suite(self):
    replay = AebReplay(AEB_ABLATION_SUITE_82)
    self.assertEqual(0, replay.test_idx)
    # press at frame 10 -> 2 s delay (REPLAY_PRE_DELAY_FRAMES = 200) -> pulse at cycle (10 + 200) // 2 = 105
    onset = (10 + REPLAY_PRE_DELAY_FRAMES) // 2
    out = self.run_replay(replay, 300, cancel=lambda f: f == 10)
    self.assertEqual([], self.replayed_rows())
    info, ctrl = self.aeb_cycles(out)
    self.assertEqual(list(range(onset, onset + AEB_INFO_FRAMES)), info)  # ERR_ONLY sets byte 0 to 0x8D
    self.assertEqual([], ctrl)
    self.assertEqual(1, replay.started)
    self.assertEqual(1, replay.test_idx)

    # wait out cooldown and verify the next case runs automatically
    replay.cooldown = 0
    out2 = self.run_replay(replay, 300, cancel=lambda f: f == 10)
    info2, ctrl2 = self.aeb_cycles(out2)
    self.assertEqual([], info2)  # ACC_LOCKOUT_ONLY leaves byte 0 at standby
    self.assertEqual([], ctrl2)
    self.assertEqual(2, replay.started)
    self.assertEqual(2, replay.test_idx)

  def test_sbs_status_suite_varies_only_the_status_byte(self):
    self.assertIs(SBS_STATUS_SUITE, AEB_ABLATION_SUITE)
    self.assertEqual([0x8D, 0x85, 0x89, 0x81, 0x0D, 0x8C, 0x8D], [tc.status for tc in SBS_STATUS_SUITE])
    for idx, tc in enumerate(SBS_STATUS_SUITE):
      replay = AebReplay()
      replay.test_idx = idx
      out = self.run_replay(replay, 400, cancel=lambda f: f == 10)
      pulse = [info for info, _ in out if info[6] & 0x20]  # bit 53
      self.assertEqual(AEB_INFO_FRAMES, len(pulse), tc.test_id)
      for k, info in enumerate(pulse):
        self.assertEqual(tc.status, info[0], tc.test_id)
        self.assertEqual(0, info[5] & 0x10, tc.test_id)  # no bit 44
        self.assertEqual(0 if k else 0x04, info[4] & 0x04, tc.test_id)  # ACC_SET_ALLOWED cleared after the first
        self.assertEqual(crz_info_inverted_sum(info), info[7], tc.test_id)
      self.assertEqual(([], []), ([], [i for i, (_, ctrl) in enumerate(out) if ctrl[6] & 0x07]), tc.test_id)
      self.assertEqual([], self.replayed_rows(), tc.test_id)

  def test_every_ablation_case_matches_its_flags(self):
    for idx, tc in enumerate(AEB_ABLATION_SUITE_82):
      replay = AebReplay(AEB_ABLATION_SUITE_82)
      replay.test_idx = idx
      out = self.run_replay(replay, 400, cancel=lambda f: f == 10)
      info_hits, ctrl_hits = self.aeb_cycles(out)
      # byte 0 == 0x8D only when set_error_status is True
      self.assertEqual(AEB_INFO_FRAMES if tc.set_error_status else 0, len(info_hits), tc.test_id)
      # CRZ_CTRL code 7 only when set_crz_ctrl is True
      self.assertEqual(AEB_CTRL_FRAMES if tc.set_crz_ctrl else 0, len(ctrl_hits), tc.test_id)
      # tracks only when with_tracks is True
      self.assertEqual(len(AEB_TRACKS) if tc.with_tracks else 0, len(self.replayed_rows()), tc.test_id)
      # index wraps cleanly after the last case
      self.assertEqual((idx + 1) % len(AEB_ABLATION_SUITE_82), replay.test_idx, tc.test_id)


class TestCrzCtrlCombos(unittest.TestCase):
  def test_fields_land_in_their_bits(self):
    # openpilot's frame with ACC_ACTIVE_2 (b52) and a hands-on warning of its own (code 1, byte 7 = 9)
    dat = bytes.fromhex("0201070000001109")
    out = combo_crz_ctrl(dat, CrzCtrlCombo("x", 1.0, msg=11, code=14, hands=1, flags=1 << 7 | 1 << 22))
    self.assertEqual(0x58, out[5])              # DISPLAY_MSG 11
    self.assertEqual(0x1E, out[6])              # DISPLAY_CODE 14, b52 kept
    self.assertEqual(0x01, out[7])              # HANDS_ON_STEER_WARN replaced
    self.assertEqual(0x82, out[0])              # b7 set, LAS_STATE kept
    self.assertEqual(0x47, out[2])              # b22 set, the rest of byte 2 kept

  def test_a_plain_combo_clears_openpilots_own_warning(self):
    out = combo_crz_ctrl(bytes.fromhex("0201070000001109"), CrzCtrlCombo("x", 1.0, msg=3, code=7))
    self.assertEqual(bytes.fromhex("0201070000181700"), out)

  def test_every_combo_fits_and_is_named_once(self):
    names = [c.name for c in CRZ_CTRL_COMBOS]
    self.assertEqual(len(names), len(set(names)))
    for c in CRZ_CTRL_COMBOS:
      self.assertTrue(0 <= c.msg < 16 and 0 <= c.code < 16 and 0 <= c.hands < 16, c.name)
      self.assertNotEqual(6, c.code, c.name)  # the radar's stop-hold code is 14, never 6 alone
      self.assertGreater(c.seconds, 0, c.name)

  def test_plays_once_per_new_request_for_its_seconds(self):
    replay = CrzCtrlReplay()
    combo = CRZ_CTRL_COMBOS[3]
    replay.update((6, 3), True)  # the first press after start plays (route 8a: it was taken as one left from before)
    self.assertIs(combo, replay.combo)
    cycles = 0
    while replay.active:
      self.assertEqual(combo_crz_ctrl(CRZ_CTRL_STANDBY, combo), replay.crz_ctrl(CRZ_CTRL_STANDBY))
      replay.next_cycle()
      replay.update((6, 3), True)  # the same request again: nothing new
      cycles += 1
    self.assertEqual(round(combo.seconds * 50), cycles)
    self.assertEqual(CRZ_CTRL_STANDBY, replay.crz_ctrl(CRZ_CTRL_STANDBY))

  def test_camera_combos_set_cam_laneinfo_only(self):
    laneinfo = bytes.fromhex("4201000000001060")
    for index, combo in enumerate(CRZ_CTRL_COMBOS):
      replay = CrzCtrlReplay()
      replay.update((2, index), True)
      self.assertIs(combo, replay.combo)
      out = int.from_bytes(replay.cam_laneinfo(laneinfo), "little")
      expected = (int.from_bytes(laneinfo, "little") & ~combo.cam_clear) | combo.cam_flags
      self.assertEqual(expected, out, combo.name)
      self.assertFalse((combo.cam_flags | combo.cam_clear) & (1 << 6), combo.name)  # never the high beam request
      if combo.cam_flags or combo.cam_clear:
        self.assertFalse(combo.on_crz_ctrl, combo.name)
        self.assertEqual(CRZ_CTRL_STANDBY, replay.crz_ctrl(CRZ_CTRL_STANDBY), combo.name)  # CRZ_CTRL untouched
        self.assertGreaterEqual(combo.seconds, 1.5, combo.name)  # CAM_LANEINFO goes out every 0.5 s

  def test_camera_values_are_exact(self):
    laneinfo = bytes.fromhex("4201000000001060")  # LAS 2, lanes 1, HBC 0
    for name, field in (("cam LAS 1 active", (0, 0b11, 1)), ("cam LAS 0 off", (0, 0b11, 0)),
                        ("cam lanes 4 right only", (8, 0b111, 4)), ("cam HBC 3 orange", (13, 0b11, 3))):
      combo = next(c for c in CRZ_CTRL_COMBOS if c.name == name)
      replay = CrzCtrlReplay()
      replay.update((2, CRZ_CTRL_COMBOS.index(combo)), True)
      out = int.from_bytes(replay.cam_laneinfo(laneinfo), "little")
      shift, mask, value = field
      self.assertEqual(value, (out >> shift) & mask, name)

  def test_stops_when_no_longer_allowed(self):
    replay = CrzCtrlReplay()
    replay.update((2, 4), True)
    self.assertTrue(replay.active)
    replay.update((2, 4), False)
    self.assertFalse(replay.active)

  def test_only_cancel_plays_while_moving(self):
    cam = next(i for i, c in enumerate(CRZ_CTRL_COMBOS) if c.cam_flags)
    # a tap: parked only, never on the moving permission
    replay = CrzCtrlReplay()
    replay.update((1, cam), False, False, True)
    self.assertFalse(replay.active)
    replay.update((2, cam), False, True, False)
    self.assertTrue(replay.active)
    replay.update((2, cam), False, False, True)  # driving off: it stops
    self.assertFalse(replay.active)
    # CANCEL while moving: kept on the moving permission, ended without it
    replay.play(MOVING_COMBOS[0], moving=True)
    replay.update(None, False, False, True)
    self.assertTrue(replay.active)
    replay.update(None, False, False, False)  # openpilot engaged
    self.assertFalse(replay.active)

  def test_camera_combos_play_where_only_the_camera_side_is_allowed(self):
    cam = next(i for i, c in enumerate(CRZ_CTRL_COMBOS) if c.cam_flags)
    crz = next(i for i, c in enumerate(CRZ_CTRL_COMBOS) if c.on_crz_ctrl)
    replay = CrzCtrlReplay()
    replay.update((1, crz), False, True)  # radar alive: no CRZ_CTRL combination
    self.assertFalse(replay.active)
    replay.update((2, cam), False, True)  # but CAM_LANEINFO's
    self.assertIs(CRZ_CTRL_COMBOS[cam], replay.combo)
    replay.update((2, cam), False, False)
    self.assertFalse(replay.active)

  def test_moving_combos_are_on_cam_laneinfo_only(self):
    self.assertEqual(12, len(MOVING_COMBOS))
    self.assertEqual("cam b41 poor visibility", MOVING_COMBOS[-1].name)  # the one that may be a camera fault, last
    for combo in MOVING_COMBOS:
      self.assertFalse(combo.on_crz_ctrl, combo.name)  # nothing on CRZ_CTRL, let alone CRZ_INFO
      self.assertTrue(combo.cam_flags, combo.name)
      self.assertFalse((combo.cam_flags | combo.cam_clear) & (1 << 6), combo.name)  # never the high beam request
      self.assertFalse((combo.cam_flags | combo.cam_clear) & ((1 << 40) | (1 << 42)), combo.name)  # no camera fault
    self.assertEqual(["LDW left, sound", "LDW right, sound", "LDW left, vibration", "LDW right, vibration"],
                     [c.name for c in MOVING_COMBOS[:4]])  # the whole lane departure warnings first
    replay = CrzCtrlReplay()
    replay.play(MOVING_COMBOS[0])
    for _ in range(round(MOVING_COMBOS[0].seconds * 50)):
      self.assertTrue(replay.active)
      replay.next_cycle()
    self.assertFalse(replay.active)


class TestLaneDepartureCombos(unittest.TestCase):
  # the camera's CAM_LANEINFO in route 8f outside a lane departure, and openpilot's with steer required (b51-49 = 7)
  QUIET = bytes.fromhex("4102000000004040")
  STEER_REQUIRED = bytes.fromhex("4102000000004E40")

  def combo(self, name):
    return next(c for c in CRZ_CTRL_COMBOS if c.name == name)

  def test_sound_is_the_cameras_whole_warning(self):
    # route 8f seg 23 +6.1, LDWS set to sound: byte 6 0x4a (b51-49 = 5 with b54), byte 7 0x43 (b56, b57)
    replay = CrzCtrlReplay()
    for frame in (self.QUIET, self.STEER_REQUIRED):
      replay.play(self.combo("LDW left, sound"))
      self.assertEqual("410200000000" + "4a43", replay.cam_laneinfo(frame).hex())
      replay.play(self.combo("LDW right, sound"))
      self.assertEqual("410200000000" + "4a45", replay.cam_laneinfo(frame).hex())
    self.assertFalse(replay.lkas_ldw)

  def test_vibration_is_cam_lkas_with_no_sound(self):
    # route 8f seg 24 +21.2, LDWS set to vibration: byte 6 without b51-49, byte 7 0x43, CAM_LKAS LDW
    replay = CrzCtrlReplay()
    self.assertFalse(replay.lkas_ldw)
    combo = self.combo("LDW left, vibration")
    replay.play(combo)
    self.assertEqual("410200000000" + "4043", replay.cam_laneinfo(self.STEER_REQUIRED).hex())
    for _ in range(round(combo.seconds * 50)):
      self.assertTrue(replay.lkas_ldw)
      replay.next_cycle()
    self.assertFalse(replay.lkas_ldw)

  def test_the_car_controller_sends_the_vibration(self):
    from opendbc.car.mazda.tests.test_mazda_long import MazdaCar
    car = MazdaCar()
    car.step(10)
    car.CI.CC.cancel_moving_enabled = True
    start = car.frame
    car.CI.CC.crz_ctrl_replay.play(self.combo("LDW right, vibration"), moving=True)
    car.step(200)
    ldw = [bool(dat[2] & 0x80) for f, _, dat, _ in car.sent(0x243, bus=0, since=start)]
    self.assertTrue(all(ldw[1:145]))  # from the frame after it starts, for its 1.5 s (150 control frames)
    self.assertFalse(any(ldw[155:]))


if __name__ == "__main__":
  unittest.main()

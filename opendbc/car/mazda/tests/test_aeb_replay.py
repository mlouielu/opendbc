import unittest

from opendbc.car.mazda.aeb_replay import (AEB_CTRL_FRAMES, AEB_INFO_FRAMES, REPLAY_COOLDOWN_FRAMES, AebReplay,
                                          aeb_crz_ctrl, aeb_crz_info)
from opendbc.car.mazda.mazdacan import crz_info_inverted_sum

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


class TestAebReplay(unittest.TestCase):
  def run_replay(self, replay, frames, enabled=True, allowed=True, cancel=None):
    """frames control frames, a CRZ cycle every other one. Returns the CRZ_INFO and CRZ_CTRL sent per cycle"""
    out = []
    for f in range(frames):
      replay.update(enabled, allowed, cancel(f) if cancel else False)
      if f % 2 == 0:
        out.append((replay.crz_info(standby(f // 2)), replay.crz_ctrl(CRZ_CTRL_STANDBY)))
        replay.next_cycle()
    return out

  def aeb_cycles(self, out):
    return [i for i, (info, _) in enumerate(out) if info[0] == 0x8D], [i for i, (_, ctrl) in enumerate(out) if ctrl[6] & 0x07]

  def test_one_pulse_per_press(self):
    replay = AebReplay()
    out = self.run_replay(replay, 100, cancel=lambda f: 10 <= f < 40)  # held 0.3 s
    info, ctrl = self.aeb_cycles(out)
    self.assertEqual(list(range(5, 5 + AEB_INFO_FRAMES)), info)
    self.assertEqual(list(range(5, 5 + AEB_CTRL_FRAMES)), ctrl)
    self.assertEqual(1, replay.started)
    for i, (dat, _) in enumerate(out):
      self.assertEqual(crz_info_inverted_sum(dat), dat[7], i)
      self.assertEqual((i % 16), dat[6] & 0x0F)  # openpilot's own counter throughout

  def test_nothing_unless_enabled_and_allowed(self):
    for enabled, allowed in ((False, True), (True, False)):
      out = self.run_replay(AebReplay(), 100, enabled, allowed, cancel=lambda f: f == 10)
      self.assertEqual(([], []), self.aeb_cycles(out))

  def test_stops_at_once_when_no_longer_allowed(self):
    replay = AebReplay()
    for f in range(4):
      replay.update(True, True, f == 0)
      replay.next_cycle()
    self.assertTrue(replay.active)
    replay.update(True, False, False)
    self.assertFalse(replay.active)
    self.assertEqual(standby(3), replay.crz_info(standby(3)))

  def test_cooldown_between_presses(self):
    replay = AebReplay()
    self.run_replay(replay, REPLAY_COOLDOWN_FRAMES - 10, cancel=lambda f: f in (0, 100))  # second press too soon
    self.assertEqual(1, replay.started)
    self.run_replay(replay, 20, cancel=lambda f: f == 15)
    self.assertEqual(2, replay.started)


if __name__ == "__main__":
  unittest.main()

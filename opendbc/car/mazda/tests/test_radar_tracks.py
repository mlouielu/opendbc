import unittest

from opendbc.car.mazda.radar_tracks import NEW_TRACK_GATE, STALE_FRAMES, TrackSlots

EMPTY = (255.9375, 31.96875, -0.0625)  # an empty slot, as the radar sends it


class TestTrackSlots(unittest.TestCase):
  def drive(self, slots, slot, measurements, period=10):
    """a msg every period control frames"""
    for m in measurements:
      slots.measure(slot, *m)
      for _ in range(period):
        slots.tick()

  def test_geometry(self):
    slots = TrackSlots()
    slots.measure(0x361, 50., 0., -2.)
    slots.measure(0x362, 40., 30., 1.)   # to the right
    slots.measure(0x363, 40., -30., 0.)  # to the left
    ahead, right, left = slots.tracks
    self.assertAlmostEqual(50., ahead.d_rel)
    self.assertAlmostEqual(0., ahead.y_rel)
    self.assertEqual(-2., ahead.relv)
    self.assertAlmostEqual(34.641, right.d_rel, places=3)
    self.assertAlmostEqual(-20., right.y_rel, places=3)  # the car frame's y is positive to the left
    self.assertAlmostEqual(20., left.y_rel, places=3)

  def test_an_empty_slot_is_no_track(self):
    slots = TrackSlots()
    slots.measure(0x361, *EMPTY)
    self.assertEqual([], slots.tracks)
    slots.measure(0x361, 50., 0., 0.)
    slots.measure(0x361, *EMPTY)
    self.assertEqual([], slots.tracks)

  def test_a_followed_object_keeps_its_id(self):
    slots = TrackSlots()
    # closing in at 5 m/s: 0.5 m per msg
    self.drive(slots, 0x361, [(60. - 0.5 * i, 1., -5.) for i in range(50)])
    self.assertEqual([0], [t.track_id for t in slots.tracks])
    self.assertAlmostEqual(35.5, slots.tracks[0].dist)

  def test_a_fast_closing_object_keeps_its_id(self):
    # 40 m/s closing is 4 m per msg, over the gate on distance alone: the range rate predicts it
    slots = TrackSlots()
    self.drive(slots, 0x361, [(200. - 4. * i, 0., -40.) for i in range(30)])
    self.assertEqual([0], [t.track_id for t in slots.tracks])

  def test_another_object_in_the_slot_is_a_new_track(self):
    slots = TrackSlots()
    self.drive(slots, 0x361, [(60., 0., 0.)] * 5)
    self.drive(slots, 0x361, [(60. + NEW_TRACK_GATE + 0.5, 0., 0.)] * 5)
    self.assertEqual([1], [t.track_id for t in slots.tracks])
    # and after the slot was empty
    self.drive(slots, 0x361, [EMPTY, (60. + NEW_TRACK_GATE + 0.5, 0., 0.)])
    self.assertEqual([2], [t.track_id for t in slots.tracks])

  def test_ids_are_never_shared(self):
    slots = TrackSlots()
    for slot in (0x361, 0x362, 0x363, 0x364):
      slots.measure(slot, 30. + slot % 16, 0., 0.)
    self.assertEqual([0, 1, 2, 3], [t.track_id for t in slots.tracks])

  def test_a_silent_radar_leaves_no_points(self):
    slots = TrackSlots()
    slots.measure(0x361, 50., 0., 0.)
    for _ in range(STALE_FRAMES):
      slots.tick()
    self.assertEqual(1, len(slots.tracks))  # a late msg or two is ridden out
    slots.tick()
    self.assertEqual([], slots.tracks)


if __name__ == "__main__":
  unittest.main()

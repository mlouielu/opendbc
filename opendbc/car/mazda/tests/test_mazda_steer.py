import unittest

from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.mazda.values import CarControllerParams


def settle(request: int, driver_torque: float, frames: int = 100) -> int:
  """The torque sent after holding a request for a while"""
  torque = 0
  for _ in range(frames):
    torque = apply_driver_steer_torque_limits(request, torque, driver_torque, CarControllerParams)
  return torque


class TestMazdaSteer(unittest.TestCase):
  def test_hands_resting_dont_limit(self):
    for driver in (-15, 0, 15):
      self.assertEqual(800, settle(800, driver))
      self.assertEqual(-800, settle(-800, driver))

  def test_driver_against_openpilot(self):
    # the turn that started this: the driver turns right, openpilot asks for full left
    self.assertEqual(0, settle(800, -35))
    self.assertEqual(200, settle(800, -30))
    self.assertEqual(560, settle(800, -21))
    self.assertEqual(-200, settle(-800, 30))

  def test_driver_with_openpilot(self):
    self.assertEqual(800, settle(800, 50))
    self.assertEqual(-800, settle(-800, -50))

  def test_gives_way_quickly(self):
    torque = settle(800, 0)
    frames = 0
    while torque > 0:
      torque = apply_driver_steer_torque_limits(800, torque, -40, CarControllerParams)
      frames += 1
    self.assertLessEqual(frames, 32)  # 0.32 s at STEER_DELTA_DOWN


if __name__ == "__main__":
  unittest.main()

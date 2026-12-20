import unittest

from opendbc.can import CANPacker
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.longcontrol import BITS_ONLY_FRAMES, PULSE_FRAMES
from opendbc.car.mazda.radar_race import (EARLY_RETURN_SPEED, EARLY_SILENCE_ACCEL, EARLY_SILENCE_SPEED,
                                          HOLD_SILENCE, LAUNCH_FIRST, OWN_CRUISE, POWER_ON_FRAMES, RACE, RADAR_FIRST, RADAR_UP_FRAMES,
                                          REJOIN, STANDBY_HOLD, WINDOW_GAP_FRAMES, REJOIN_DROP_FRAMES, REJOIN_PRESS_FRAMES, REJOIN_WAIT_FRAMES, Rejoin,
                                          RESUME_MAX_PRESSES, RESUME_PRESS_FRAMES, RESUME_RETRY_FRAMES, SILENCE_AFTER_FRAMES,
                                          SILENCING_MODES, STOP_BITS_KEPT, STOP_BITS_RADAR_ON, AutoResume, Engagement, HoldSilence,
                                          RaceFrames)
from opendbc.car.mazda.radar_takeover import UDS_DEFAULT_SESSION, UDS_MIN_GAP_FRAMES, UDS_PROGRAMMING_SESSION
from opendbc.car.mazda.carcontroller import HEADLESS_FRAMES, HEADLESS_PERIOD
from opendbc.car.mazda.tests.test_mazda_long import MazdaCar, accel_raw

PACKER = CANPacker("mazda_2017")


def radar_frame(counter=0, engaged=False, accel=0., status=0x01, set_allowed=True, stopping=False) -> bytes:
  dat = bytearray(mazdacan.create_crz_info(PACKER, 0, counter, engaged, set_allowed, False, accel, stopping, False)[1])
  dat[0] = status
  dat[7] = mazdacan.crz_info_inverted_sum(dat)
  return bytes(dat)


class TestEngagement(unittest.TestCase):
  def run_frames(self, e, n=1, **kw):
    args = dict(on=True, cruise_enabled=True, op_enabled=True, brake_pressed=False, cancel_pressed=False,
                stock_frame=radar_frame(engaged=True), radar_alive=True)
    args.update(kw)
    for _ in range(n):
      e.update(**args)
    return e.active

  def test_begins_with_the_pcms_cruise(self):
    e = Engagement()
    self.assertFalse(self.run_frames(e, cruise_enabled=False))
    self.assertTrue(self.run_frames(e))
    self.assertFalse(self.run_frames(e, on=False))

  def test_the_brake_and_cancel_end_it_until_the_next_engagement(self):
    for kw in (dict(brake_pressed=True), dict(cancel_pressed=True), dict(op_enabled=False)):
      e = Engagement()
      self.run_frames(e, 10)
      self.assertFalse(self.run_frames(e, **kw), kw)
      self.assertFalse(self.run_frames(e, 100), kw)  # the PCM's cruise still engaged: not openpilot's again
      self.run_frames(e, cruise_enabled=False)
      self.assertTrue(self.run_frames(e), kw)

  def test_the_radar_ending_its_cruise_ends_it(self):
    e = Engagement()
    self.run_frames(e, 10)
    self.assertTrue(self.run_frames(e, stock_frame=None))
    self.assertFalse(self.run_frames(e, stock_frame=radar_frame()))
    self.assertFalse(self.run_frames(e, 100, stock_frame=radar_frame()))

  def test_a_radar_never_engaged_ends_nothing(self):
    e = Engagement()
    self.assertTrue(self.run_frames(e, 100, stock_frame=radar_frame()))

  def test_a_silenced_radar_back_in_standby_ends_nothing(self):
    e = Engagement()
    self.run_frames(e, 10)
    self.assertTrue(self.run_frames(e, 100, stock_frame=None, radar_alive=False))
    self.assertTrue(self.run_frames(e, 13, stock_frame=radar_frame(status=0x03)))
    self.assertTrue(self.run_frames(e, 100, stock_frame=radar_frame()))


class TestRaceFrames(unittest.TestCase):
  def test_one_further_than_the_radars_counter(self):
    race = RaceFrames()
    for c in (3, 4, 15):
      self.assertEqual([(c + 1) % 16], race.update(radar_frame(c)))
      self.assertEqual([(c + 1) % 16], race.update(radar_frame(c, engaged=True)))
    self.assertEqual([], race.update(None))

  def test_nothing_behind_a_frame_that_isnt_plain_cruise(self):
    race = RaceFrames()
    race.update(radar_frame(1))
    self.assertEqual([], race.update(radar_frame(2, status=0x8D)))
    self.assertEqual(0, race.cycles)
    bit53 = bytearray(radar_frame(3))
    bit53[6] |= 0x20
    self.assertEqual([], race.update(bytes(bit53)))
    bit44 = bytearray(radar_frame(3))
    bit44[5] |= 0x10
    self.assertEqual([], race.update(bytes(bit44)))

  def test_the_restart_leaves_the_pcm_on_the_radars_next_counter(self):
    race = RaceFrames()
    for _ in range(POWER_ON_FRAMES - 1):
      self.assertEqual([1, 0], race.update(radar_frame(0, status=0x03)))  # the next power-on frame (0) is a repeat
      self.assertFalse(race.settled)
    self.assertEqual([1], race.update(radar_frame(0, status=0x03)))  # and so is the first running frame (1)
    for c in (1, 2, 3):
      self.assertEqual([c + 1], race.update(radar_frame(c)))
    self.assertTrue(race.settled)

  def test_two_power_on_frames_in_one_control_frame_count_as_two(self):
    race = RaceFrames()
    for _ in range(6):
      race.update(radar_frame(0, status=0x03), frames=2)
    self.assertEqual([1], race.update(radar_frame(0, status=0x03)))

  def test_the_engaged_radars_hard_brake_has_priority(self):
    race = RaceFrames()
    race.arbitrate(radar_frame(engaged=True, accel=-0.5))
    self.assertEqual(0.5, race.limit(0.5))
    race.arbitrate(radar_frame(engaged=True, accel=-2.))
    self.assertAlmostEqual(-2., race.limit(0.5), delta=0.002)
    self.assertEqual(-3., race.limit(-3.))
    race.arbitrate(radar_frame(engaged=True, accel=-1.2))  # still under the way out
    self.assertAlmostEqual(-1.2, race.limit(0.5), delta=0.002)
    race.arbitrate(radar_frame(engaged=True, accel=-0.9))
    self.assertEqual(0.5, race.limit(0.5))
    # a radar in standby commands nothing
    race.arbitrate(radar_frame(engaged=True, accel=-2.))
    race.arbitrate(radar_frame())
    self.assertEqual(0.5, race.limit(0.5))


class TestHoldSilence(unittest.TestCase):
  def hold(self, h, n=1, **kw):
    args = dict(on=True, standstill=True, holding=True, radar_stop=False, radar_alive=True, race_settled=True, plan=-0.5,
                gas_pressed=False)
    args.update(kw)
    args.setdefault("radar_stock", args["radar_alive"])  # a silent radar: a takeover or its release is under way
    for _ in range(n):
      h.update(**args)

  def driving(self):
    """Moving, with a radar that has talked for long"""
    h = HoldSilence()
    self.hold(h, RADAR_UP_FRAMES, standstill=False, holding=False)
    return h

  def silenced(self):
    h = self.driving()
    self.hold(h, SILENCE_AFTER_FRAMES)
    self.assertTrue(h.want_silence)
    return h

  def rolling(self, h, n=1, **kw):
    self.hold(h, n, **{"standstill": False, "holding": False, **kw})

  def test_early_silenced_on_the_way_into_a_stop(self):
    for early in (True, False):
      h = self.driving()
      h.early = early
      self.rolling(h, 50, v_ego=EARLY_SILENCE_SPEED, plan=-1.)  # not yet
      self.rolling(h, 50, v_ego=EARLY_SILENCE_SPEED - 0.1, plan=EARLY_SILENCE_ACCEL)  # a crawl, no stop
      self.rolling(h, 50, v_ego=EARLY_SILENCE_SPEED - 0.1, plan=-1., gas_pressed=True)
      self.assertFalse(h.active)
      self.rolling(h, v_ego=EARLY_SILENCE_SPEED - 0.1, plan=-1.)
      self.assertEqual(early, h.want_silence)

  def test_early_not_a_radar_starting_up(self):
    h = HoldSilence()
    h.early = True
    self.rolling(h, RADAR_UP_FRAMES - 1, v_ego=5.)
    self.rolling(h, v_ego=0.5, plan=-1., radar_alive=False)
    self.rolling(h, 100, v_ego=0.5, plan=-1.)
    self.assertFalse(h.active)

  def test_early_back_once_the_car_rolls_from_the_stop(self):
    h = self.driving()
    h.early = True
    self.rolling(h, v_ego=0.9, plan=-1.)
    self.rolling(h, 100, radar_alive=False, plan=-1., v_ego=0.4)  # still on the way in
    self.assertTrue(h.want_silence)
    self.hold(h, 500, radar_alive=False)  # the stop
    self.hold(h, 100, radar_alive=False, plan=1.)  # the launch is openpilot's
    self.assertTrue(h.want_silence)
    self.rolling(h, radar_alive=False, plan=1., v_ego=0.1)
    self.assertTrue(h.returning)
    self.rolling(h, 5, plan=1., v_ego=0.5)
    self.assertFalse(h.active)

  def test_early_back_above_the_return_speed_when_no_stop_came(self):
    h = self.driving()
    h.early = True
    self.rolling(h, v_ego=0.9, plan=-1.)
    self.rolling(h, 300, radar_alive=False, plan=0.3, v_ego=EARLY_RETURN_SPEED - 0.05)  # a crawl
    self.assertTrue(h.want_silence)
    self.rolling(h, radar_alive=False, plan=0.3, v_ego=EARLY_RETURN_SPEED)
    self.assertTrue(h.returning)

  def test_silenced_once_openpilot_has_held_a_standstill(self):
    h = self.driving()
    self.hold(h, SILENCE_AFTER_FRAMES - 1)
    self.assertFalse(h.active)
    self.hold(h)
    self.assertTrue(h.want_silence)

  def test_not_moving_not_without_a_hold_and_not_when_off(self):
    for kw in (dict(standstill=False), dict(holding=False), dict(on=False)):
      h = self.driving()
      self.hold(h, 5 * SILENCE_AFTER_FRAMES, **kw)
      self.assertFalse(h.active, kw)

  def test_not_a_radar_that_just_started(self):
    h = HoldSilence()
    self.hold(h, RADAR_UP_FRAMES - 1)
    self.assertFalse(h.active)
    self.hold(h)
    self.assertTrue(h.want_silence)

  def test_the_radars_own_stop_is_left_to_it(self):
    h = self.driving()
    self.hold(h, 5, radar_stop=True)
    self.hold(h, 5 * SILENCE_AFTER_FRAMES)  # for the rest of this standstill
    self.assertFalse(h.active)
    self.hold(h, 1, standstill=False, holding=False)
    self.hold(h, SILENCE_AFTER_FRAMES)
    self.assertTrue(h.want_silence)

  def test_given_back_when_the_plan_asks_to_go(self):
    h = self.silenced()
    self.hold(h, 500, radar_alive=False, race_settled=False)
    self.assertTrue(h.want_silence)
    self.hold(h, 19, radar_alive=False, race_settled=False, plan=0.1)
    self.assertTrue(h.want_silence)
    self.hold(h, 1, radar_alive=False, race_settled=False, plan=0.1)
    self.assertTrue(h.returning)
    # and the launch is the race's again once openpilot's frames run behind the radar's
    self.hold(h, 50, radar_alive=False, race_settled=False, plan=0.5)
    self.assertTrue(h.returning)
    self.hold(h, 1, radar_alive=True, race_settled=False, plan=0.5)
    self.assertTrue(h.returning)
    self.hold(h, 1, plan=0.5)
    self.assertFalse(h.active)

  def test_a_firm_plan_is_given_back_sooner(self):
    h = self.silenced()
    self.hold(h, 200, radar_alive=False)
    self.hold(h, 5, radar_alive=False, plan=0.5)
    self.assertTrue(h.returning)

  def test_given_back_for_the_gas_and_when_the_car_rolls(self):
    for kw in (dict(gas_pressed=True), dict(standstill=False)):
      h = self.silenced()
      self.hold(h, 1, radar_alive=False, **kw)
      self.assertTrue(h.returning, kw)

  def test_a_count_of_one_gives_it_back_on_the_first_frame(self):
    h = self.silenced()
    h.launch_intent_count = 1
    self.hold(h, 200, radar_alive=False)
    self.hold(h, 1, radar_alive=False, plan=0.)
    self.assertTrue(h.want_silence)
    self.hold(h, 1, radar_alive=False, plan=0.01)
    self.assertTrue(h.returning)

  def test_the_first_second_still_needs_a_firm_plan(self):
    h = self.silenced()
    h.launch_intent_count = 1
    self.hold(h, 60, radar_alive=False, plan=0.2)  # as the car settles the plan creeps positive
    self.assertTrue(h.want_silence)
    self.hold(h, 1, radar_alive=False, plan=0.26)
    self.assertTrue(h.returning)

  def test_launch_first_gives_it_back_only_once_the_car_rolls(self):
    h = self.silenced()
    h.launch_intent_count, h.launch_first = 1, True
    self.hold(h, 200, radar_alive=False)
    self.hold(h, 100, radar_alive=False, plan=0.5)
    self.hold(h, 100, radar_alive=False, plan=0.5, gas_pressed=True)
    self.assertTrue(h.want_silence)
    self.hold(h, 1, radar_alive=False, plan=0.5, standstill=False)
    self.assertTrue(h.returning)

  def test_disengaging_ends_it(self):
    h = self.silenced()
    self.hold(h, 1, on=False)
    self.assertFalse(h.active)

  def test_a_launch_called_off_is_silenced_again_once_the_radar_has_started_up(self):
    h = self.silenced()
    self.hold(h, 200, radar_alive=False)
    self.hold(h, 20, radar_alive=False, plan=0.1)
    self.hold(h, 1, plan=0.1)
    self.assertFalse(h.active)
    self.hold(h, RADAR_UP_FRAMES - 2)  # route 98: silenced again 0.36 s after its return, the radar came back faulted
    self.assertFalse(h.active)
    self.hold(h)
    self.assertTrue(h.want_silence)

  def test_the_return_isnt_over_while_the_radar_asked_to_go_quiet_still_talks(self):
    # route 98: the car rolled as the radar was being silenced, its last frames counted as its return
    h = self.silenced()
    self.hold(h, 3, radar_stock=False)  # the session request is out, the radar's frames still come
    self.hold(h, 1, radar_stock=False, standstill=False)
    self.assertTrue(h.returning)
    self.hold(h, 5, radar_stock=False, standstill=False)
    self.assertTrue(h.returning)
    self.hold(h, 100, radar_alive=False, standstill=False)
    self.hold(h, 1, standstill=False)
    self.assertFalse(h.active)


class TestAutoResume(unittest.TestCase):
  def test_res_once_the_radar_takes_it(self):
    r = AutoResume()
    self.assertFalse(r.update(True, radar_frame(set_allowed=False)))
    pressed = [r.update(True, radar_frame()) for _ in range(RESUME_RETRY_FRAMES)]
    self.assertEqual(RESUME_PRESS_FRAMES, sum(pressed))
    self.assertTrue(all(pressed[:RESUME_PRESS_FRAMES]))

  def test_a_frame_without_the_radars_goes_on_with_the_press(self):
    r = AutoResume()
    self.assertTrue(r.update(True, radar_frame()))
    self.assertTrue(r.update(True, None))

  def test_done_when_the_radar_engages(self):
    r = AutoResume()
    self.assertTrue(r.update(True, radar_frame()))
    self.assertFalse(r.update(True, radar_frame(engaged=True)))
    self.assertEqual(0, r.presses)

  def test_a_few_presses_at_most(self):
    r = AutoResume()
    pressed = [r.update(True, radar_frame()) for _ in range(10 * RESUME_RETRY_FRAMES)]
    self.assertEqual(RESUME_MAX_PRESSES * RESUME_PRESS_FRAMES, sum(pressed))

  def test_not_while_off(self):
    r = AutoResume()
    self.assertFalse(r.update(False, radar_frame()))


class RaceCar(MazdaCar):
  """The car with a radar that restarts as logged (13 power-on frames with the counter at 0, then running from 1, in
  standby), and a PCM that takes a CRZ_INFO when its counter differs from the last it took"""
  def __init__(self, mode):
    super().__init__()
    self.CI.CC.race_test_mode = mode
    self.CI.CC.radar_release_requested = True  # as card sets it until a held distance+: the radar keeps the bus
    self.acc_active = True
    self.radar_engaged = True
    self.radar_stopping = False  # the radar's own stop bits
    self.radar_set_allowed = True  # in standby. A restarted radar withholds it for 12 s and more
    self.radar_counter = 0
    self.power_on_left = 0
    self.pcm_counter: int | None = None
    self.pcm_took: list[tuple[int, bytes, bool]] = []  # (frame, dat, the radar's)
    # the worst PCM for getting out: its cruise ends only on a frame it takes without ACC_ACTIVE, never by itself
    self.sticky_pcm = False
    self.cancel = False  # the driver's CANCEL held
    self.enabled: list[bool] = []

  def radar_long_up(self):
    """As after RADAR_UP_FRAMES of the radar talking"""
    self.step(25, accel=-0.5, stopping=True)  # heard talking: the takeover is in STOCK
    self.CI.CC.hold_silence.radar_up = RADAR_UP_FRAMES
    return self

  def rx_msgs(self):
    was_talking = self.radar_talking
    msgs = super().rx_msgs()
    if self.radar_talking and not was_talking:
      self.power_on_left, self.radar_counter, self.radar_engaged = POWER_ON_FRAMES, 0, False
    self.radar_now = None
    for i, (addr, _, bus) in enumerate(msgs):
      if addr == 0x9d and bus == 0 and self.cancel:
        msgs[i] = self.packer.make_can_msg("CRZ_BTNS", 0, {"CAN_OFF": 1})
      if addr == 0x21b and bus == 0:
        if self.power_on_left:
          self.power_on_left -= 1
          self.radar_now = radar_frame(0, status=0x03, set_allowed=False)
        else:
          self.radar_counter = (self.radar_counter + 1) % 16
          self.radar_now = radar_frame(self.radar_counter, self.radar_engaged, self.radar_accel, set_allowed=self.radar_set_allowed,
                                       stopping=self.radar_stopping)
        msgs[i] = (addr, self.radar_now, bus)
    return msgs

  def step(self, n=1, **cc):
    for _ in range(n):
      frame = self.frame
      super().step(1, **cc)
      own = [dat for f, addr, dat, bus in self.sends if f == frame and addr == 0x21b and bus == 0]
      for dat, radar in ([(self.radar_now, True)] if self.radar_now is not None else []) + [(d, False) for d in own]:
        if dat[6] & 0x0F != self.pcm_counter:
          self.pcm_counter = dat[6] & 0x0F
          self.pcm_took.append((frame, dat, radar))
          if self.sticky_pcm and not dat[4] & 0x02:
            self.acc_active = False
      self.enabled.append(self.CS.cruiseState.enabled)
    return self.CS

  def took_radars(self, since=0):
    return [f for f, _, radar in self.pcm_took if radar and f >= since]


class TestRace(unittest.TestCase):
  """RACE on the car: openpilot's own engaged frame behind each of the radar's"""
  def test_own_frame_behind_each_radar_frame(self):
    car = RaceCar(RACE)
    car.speed_kph = 60.
    car.step(400, accel=0.5)
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))
    own = car.sent(0x21b, bus=0)
    self.assertGreater(len(own), 150)
    self.assertEqual([], car.sent(0x21b, bus=2))
    self.assertEqual([], car.sent(0x21c))
    for _, _, dat, _ in own:
      self.assertTrue(dat[4] & 0x02)  # ACC_ACTIVE
      self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])
    self.assertAlmostEqual(4096 + 512, accel_raw(own[-1][2]), delta=1)
    self.assertAlmostEqual(0.5, car.actuators.accel, delta=0.002)
    self.assertEqual([], car.took_radars(since=own[0][0] + 1))

  def test_behind_a_radar_in_standby_too(self):
    car = RaceCar(RACE)
    car.speed_kph = 60.
    car.radar_engaged = False  # the PCM's cruise is engaged, the radar's isn't
    car.step(400, accel=0.5)
    own = car.sent(0x21b, bus=0)
    self.assertGreater(len(own), 150)
    self.assertTrue(own[-1][2][4] & 0x02)
    self.assertAlmostEqual(4096 + 512, accel_raw(own[-1][2]), delta=1)
    self.assertEqual([], car.took_radars(since=own[0][0] + 1))

  def test_openpilots_stop_bits_at_its_stop(self):
    car = RaceCar(RACE)
    car.speed_kph = 0.
    car.step(300, accel=-0.5, stopping=True)
    dat = car.sent(0x21b, bus=0)[-1][2]
    self.assertTrue(dat[5] & 0x04 and dat[6] & 0x10)  # STOPPING, STOPPING_2
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))  # the radar is never silenced in this mode

  def test_the_radars_hard_brake_wins(self):
    car = RaceCar(RACE)
    car.speed_kph = 60.
    car.step(400, accel=0.5)
    car.radar_accel = -3.0
    car.step(4, accel=0.5)
    self.assertAlmostEqual(4096 - 3072, accel_raw(car.sent(0x21b, bus=0)[-1][2]), delta=1)

  def test_nothing_with_the_brake_stock_aeb_or_disengaged(self):
    for change in ("brake", "stock_aeb", "disable"):
      car = RaceCar(RACE)
      car.speed_kph = 60.
      car.step(300, accel=0.5)
      sent = len(car.sent(0x21b))
      if change == "disable":
        car.step(50, enabled=False)
      else:
        setattr(car, change, True)
        car.step(50, accel=0.5)
      self.assertEqual(sent, len(car.sent(0x21b)), change)

  def test_ended_by_the_brake_until_the_next_engagement(self):
    car = RaceCar(RACE)
    car.speed_kph = 60.
    car.step(300, accel=0.5)
    car.brake = True
    car.step(10, accel=0.5)
    car.brake = False
    sent = len(car.sent(0x21b))
    car.step(100, accel=0.5)  # were the PCM's cruise still engaged
    self.assertEqual(sent, len(car.sent(0x21b)))
    car.acc_active = False
    car.step(10)
    car.acc_active = True
    car.step(50, accel=0.5)
    self.assertGreater(len(car.sent(0x21b)), sent)

  def test_ended_when_the_radar_ends_its_cruise(self):
    car = RaceCar(RACE)
    car.speed_kph = 60.
    car.step(300, accel=0.5)
    car.radar_engaged = False
    car.step(4, accel=0.5)
    sent = len(car.sent(0x21b))
    car.step(100, accel=0.5)
    self.assertEqual(sent, len(car.sent(0x21b)))
    self.assertGreater(len(car.took_radars(since=car.frame - 90)), 40)  # the PCM is on the radar's standby frames

  def test_off_by_default_and_while_openpilot_is_to_own_the_radar(self):
    car = RaceCar(0)
    car.speed_kph = 60.
    car.step(300, accel=0.5)
    self.assertEqual([], car.sent(0x21b))
    car = RaceCar(RACE)
    car.CI.CC.radar_release_requested = False
    car.speed_kph = 60.
    car.step(300, accel=0.5)
    self.assertEqual([], car.sent(0x21b))


class TestHoldSilenceOnTheCar(unittest.TestCase):
  """HOLD_SILENCE on the car: the radar silenced for openpilot's hold and given back for the launch, the cruise
  engaged throughout"""
  def held(self):
    car = RaceCar(HOLD_SILENCE).radar_long_up()
    car.speed_kph = 0.
    car.step(400, accel=-0.5, stopping=True)
    return car

  def silencings(self, car):
    return len(car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))

  def test_the_radar_is_silenced_for_the_hold_with_cruise_engaged(self):
    car = self.held()
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_PROGRAMMING_SESSION)))
    self.assertFalse(car.radar_talking)
    self.assertTrue(car.radar.owned)
    self.assertTrue(all(car.enabled[150:]))
    self.assertEqual([], car.sent(0x9d))  # no CANCEL
    for bus in (0, 2):
      dat = car.sent(0x21b, bus=bus)[-1][2]
      self.assertTrue(dat[4] & 0x02)
      self.assertTrue(dat[5] & 0x04 and dat[6] & 0x10)
    # the PCM saw openpilot's engaged frames without a break longer than the radar's own period
    frames = [f for f, _, radar in car.pcm_took if not radar]
    self.assertLessEqual(max(b - a for a, b in zip(frames, frames[1:], strict=False)), 4)
    self.assertEqual([], car.took_radars(since=frames[0] + 1))

  def test_given_back_for_the_launch_and_the_pcm_takes_none_of_the_radars_frames(self):
    car = self.held()
    start = car.frame
    car.step(300, accel=0.5)
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=start)))
    self.assertTrue(car.radar_talking)
    self.assertFalse(car.radar_engaged)
    self.assertTrue(all(car.enabled[start:]))
    self.assertEqual([], car.sent(0x9d))
    self.assertEqual([], car.took_radars(since=start))
    self.assertFalse(car.CI.CC.hold_silence.active)
    # the launch followed, behind the radar's standby frames
    dat = car.sent(0x21b, bus=0)[-1][2]
    self.assertTrue(dat[4] & 0x02)
    self.assertFalse(dat[5] & 0x04)
    self.assertGreater(accel_raw(dat), 4096)
    self.assertEqual([], [s for s in car.sent(0x21b, bus=2) if s[0] > car.frame - 100])

  def test_no_launch_before_the_radar_is_back(self):
    car = self.held()
    start = car.frame
    car.step(300, accel=0.5)
    back = next(f for f, _, dat, bus in car.sent(0x21b, bus=0, since=start) if not dat[5] & 0x04)
    talk = car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=start)[0][0] + 9
    self.assertGreater(back, talk + 2 * POWER_ON_FRAMES)

  def test_res_for_the_radar_once_moving(self):
    car = self.held()
    car.step(300, accel=0.5)
    self.assertEqual([], car.sent(0x9d))
    car.speed_kph = 20.
    car.step(100, accel=0.5)
    res = car.sent(0x9d)
    self.assertGreater(len(res), 0)
    self.assertTrue(all(dat[0] & 0x04 for _, _, dat, _ in res))  # RES, never CANCEL
    car.radar_engaged = True
    sent = len(res)
    car.step(300, accel=0.5)
    self.assertLessEqual(len(car.sent(0x9d)) - sent, 1)

  def test_the_brake_ends_it_and_the_radar_returns(self):
    car = self.held()
    car.brake, car.acc_active = True, False
    car.step(300, enabled=False)
    self.assertTrue(car.radar_talking)
    self.assertFalse(car.CI.CC.hold_silence.active)

  def test_switched_off_while_silenced_is_an_ordinary_hand_back(self):
    car = self.held()
    car.CI.CC.race_test_mode = 0
    car.step(30, accel=-0.5, stopping=True)
    self.assertGreater(len(car.sent(0x9d)), 0)  # CANCEL first
    self.assertTrue(all(dat[0] & 0x01 for _, _, dat, _ in car.sent(0x9d)))

  def test_the_radars_own_stop_isnt_silenced(self):
    car = RaceCar(HOLD_SILENCE).radar_long_up()
    car.speed_kph = 0.
    car.radar_stopping = True
    car.step(400, accel=-0.5, stopping=True)
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))

  def test_a_radar_that_just_started_isnt_silenced(self):
    car = RaceCar(HOLD_SILENCE)
    car.speed_kph = 0.
    car.step(RADAR_UP_FRAMES, accel=-0.5, stopping=True)
    self.assertEqual(0, self.silencings(car))
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)  # held as in RACE meanwhile
    car.step(40, accel=-0.5, stopping=True)
    self.assertEqual(1, self.silencings(car))

  def test_a_stop_soon_after_a_launch_is_held_behind_the_radar(self):
    # route 98: silenced again 0.36 s after its return, the radar came back with its faults set
    car = self.held()
    car.step(300, accel=0.5)
    back = [f for f, e in car.events if e == "talk"][-1]
    car.step(back + RADAR_UP_FRAMES - car.frame, accel=-0.5, stopping=True)
    self.assertEqual(1, self.silencings(car))
    self.assertTrue(car.radar_talking)
    car.step(SILENCE_AFTER_FRAMES + POWER_ON_FRAMES * 2, accel=-0.5, stopping=True)
    self.assertEqual(2, self.silencings(car))

  def test_the_gas_as_the_radar_is_asked_to_go_quiet(self):
    # route 98: the radar's last frames counted as its return, and the cruise dropped for 0.55 s
    car = RaceCar(HOLD_SILENCE).radar_long_up()
    car.speed_kph = 0.
    while not self.silencings(car):
      car.step(1, accel=-0.5, stopping=True)
    car.gas = True
    car.step(1, accel=-0.5, stopping=True)  # the radar still talks
    self.assertTrue(car.radar_talking)
    car.gas = False
    start = car.frame
    car.step(600, accel=-0.5, stopping=True)
    self.assertEqual(1, self.silencings(car))
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=start)))
    self.assertTrue(car.radar_talking)
    self.assertTrue(all(car.enabled[start:]))
    self.assertEqual([], car.took_radars(since=start))


class TestLaunchOrder(unittest.TestCase):
  """From the plan's first frame asking to go, at a stop the body holds with the radar silenced: who does what, in
  which order and how long after, for each silencing mode. The body lets go 0.15 s after the pulse begins and the car
  rolls 0.47 s after it (routes 60 to 62)"""
  BODY_LETS_GO, ROLLS = 15, 47

  def launch(self, mode, phase, accel):
    """phase: of the tester present's period the go falls in"""
    car = RaceCar(mode).radar_long_up()
    car.speed_kph = 0.
    car.step(400 + phase, accel=-0.5, stopping=True)
    car.body_hold = True
    car.step(100, accel=-0.5, stopping=True)
    self.assertTrue(car.radar.owned)
    self.assertFalse(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)  # the body holds: no stop bits
    go = car.frame
    pulse = None
    for _ in range(400):
      car.step(1, accel=accel)
      if pulse is None and any(dat[6] & 0x40 for _, _, dat, _ in car.sent(0x21b, bus=0, since=car.frame - 1)):
        pulse = car.frame - 1
      if pulse is not None and car.frame - pulse == self.BODY_LETS_GO:
        car.body_hold = False
      if pulse is not None and car.frame - pulse == self.ROLLS:
        car.speed_kph = 3.
    self.assertIsNotNone(pulse)
    default = [f - go for f, _, _, _ in car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=go)]
    talk = [f - go for f, e in car.events if e == "talk" and f >= go]
    pulses = {f for f, _, dat, _ in car.sent(0x21b, bus=0, since=go) if dat[6] & 0x40}
    # whichever the mode: one pulse, one session request, the cruise never drops and the PCM takes none of the
    # restarted radar's frames
    self.assertEqual(PULSE_FRAMES // 2, len(pulses))
    self.assertEqual(1, len(default))
    self.assertEqual(1, len(talk))
    self.assertTrue(all(car.enabled[go:]))
    self.assertEqual([], car.took_radars(since=go))
    self.assertFalse(car.CI.CC.hold_silence.active)
    self.assertEqual([], [dat for _, _, dat, _ in car.sent(0x21b, bus=0, since=go) if dat[6] & 0x40 and dat[5] & 0x04])
    return default[0], talk[0], pulse - go

  def launches(self, mode):
    return [self.launch(mode, phase, accel) for accel in (0.2, 0.5) for phase in (0, 14, 28, 42)]

  def test_hold_silence_counts_waits_out_the_period_and_counts_again(self):
    for default, talk, pulse in self.launches(HOLD_SILENCE):
      self.assertLess(default, talk)
      self.assertLess(talk + 2 * POWER_ON_FRAMES, pulse)
      self.assertGreaterEqual(pulse, 57)   # 0.57 s at best: a firm plan, the request due as the count ends
      self.assertLessEqual(pulse, 128)  # 0.2 s + 0.5 s + the restart + 0.2 s

  def test_radar_first_asks_at_once_and_launches_once_the_radar_is_back(self):
    for default, talk, pulse in self.launches(RADAR_FIRST):
      self.assertLessEqual(default, UDS_MIN_GAP_FRAMES)
      self.assertLess(talk + 2 * POWER_ON_FRAMES, pulse)
      self.assertLessEqual(pulse, 43)

  def test_launch_first_launches_at_once_and_asks_once_the_car_rolls(self):
    for default, talk, pulse in self.launches(LAUNCH_FIRST):
      self.assertLessEqual(pulse, 1)
      self.assertGreaterEqual(default, pulse + self.ROLLS)
      self.assertLessEqual(default, pulse + self.ROLLS + UDS_MIN_GAP_FRAMES)
      self.assertLess(default, talk)

  def test_launch_first_called_off_is_a_hold_again_with_the_radar_still_silent(self):
    car = RaceCar(LAUNCH_FIRST).radar_long_up()
    car.speed_kph = 0.
    car.step(500, accel=-0.5, stopping=True)
    start = car.frame
    car.step(10, accel=0.3)
    self.assertFalse(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)
    car.step(100, accel=-0.5, stopping=True)
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)
    self.assertEqual([], car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=start))
    self.assertFalse(car.radar_talking)
    self.assertTrue(all(car.enabled[start:]))

  def test_launch_first_under_the_gas(self):
    car = RaceCar(LAUNCH_FIRST).radar_long_up()
    car.speed_kph = 0.
    car.step(500, accel=-0.5, stopping=True)
    start = car.frame
    car.gas = True
    car.step(30, accel=-0.5, stopping=True)
    self.assertEqual([], car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=start))
    car.speed_kph = 5.
    car.step(100, accel=0.5)
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=start)))
    self.assertTrue(car.radar_talking)
    self.assertEqual([], [dat for _, _, dat, _ in car.sent(0x21b, bus=0, since=start) if dat[6] & 0x40])
    self.assertEqual([], car.took_radars(since=start))


class TestStopBitsKept(unittest.TestCase):
  """STOP_BITS_KEPT on the car: openpilot's frames keep their stop bits and command on a hold the body has latched,
  the release drops them first and pulses only if the body still holds, the radar comes back once the car rolls"""
  BITS_LET_GO, ROLLS = 14, 47

  def held(self):
    car = RaceCar(STOP_BITS_KEPT).radar_long_up()
    car.speed_kph = 0.
    car.step(400, accel=-0.5, stopping=True)
    before = car.sent(0x21b, bus=0)[-1][2]
    car.body_hold = True
    car.step(300, accel=-0.5, stopping=True)
    self.assertTrue(car.radar.owned)
    return car, before

  def launch(self, car, lets_go_on_the_bits):
    go = car.frame
    left = None
    for _ in range(400):
      car.step(1, accel=0.3)
      pulses = [f for f, _, dat, _ in car.sent(0x21b, bus=0, since=go) if dat[6] & 0x40]
      if left is None and car.body_hold and (pulses and car.frame - pulses[0] >= TestLaunchOrder.BODY_LETS_GO or
                                             lets_go_on_the_bits and car.frame - go >= self.BITS_LET_GO):
        car.body_hold, left = False, car.frame
      if left is not None and car.frame - left == self.ROLLS:
        car.speed_kph = 3.
    return go, left

  def test_the_frame_stays_when_the_body_latches(self):
    car, before = self.held()
    frames = [dat for _, _, dat, _ in car.sent(0x21b, bus=0, since=car.frame - 200)]
    self.assertTrue(all(dat[5] & 0x04 and not dat[6] & 0x40 for dat in frames))
    self.assertEqual({accel_raw(before)}, {accel_raw(dat) for dat in frames})
    self.assertEqual(4096 - 512, accel_raw(before))  # -0.5, not the raw -1 of stock's body hold
    self.assertFalse(car.radar_talking)
    self.assertTrue(all(car.enabled[-300:]))

  def test_the_bits_dropped_let_the_body_go(self):
    car, _ = self.held()
    go, left = self.launch(car, True)
    own = car.sent(0x21b, bus=0, since=go)
    self.assertFalse(any(dat[5] & 0x04 or dat[6] & 0x40 for _, _, dat, _ in own))  # dropped at once, no pulse
    default = car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=go)
    self.assertEqual(1, len(default))
    self.assertGreaterEqual(default[0][0], left + self.ROLLS)  # the radar once the car rolls
    self.assertTrue(car.radar_talking)
    self.assertTrue(all(car.enabled[go:]))
    self.assertEqual([], car.took_radars(since=go))

  def test_the_pulse_when_the_body_still_holds(self):
    car, _ = self.held()
    go, left = self.launch(car, False)
    own = car.sent(0x21b, bus=0, since=go)
    pulses = [f for f, _, dat, _ in own if dat[6] & 0x40]
    self.assertEqual(PULSE_FRAMES // 2, len(pulses))
    self.assertAlmostEqual(go + BITS_ONLY_FRAMES, pulses[0], delta=2)
    self.assertFalse(any(dat[5] & 0x04 for _, _, dat, _ in own))
    self.assertEqual(1, len(car.sent(0x764, dat=UDS_DEFAULT_SESSION, since=go)))
    self.assertTrue(car.radar_talking)
    self.assertTrue(all(car.enabled[go:]))
    self.assertEqual([], car.took_radars(since=go))

  def test_only_at_the_stop_the_radar_is_silenced_for(self):
    # the radar's own stop: its frames drop the stop bits at the latch, and so do openpilot's behind them
    car = RaceCar(STOP_BITS_KEPT).radar_long_up()
    car.speed_kph = 0.
    car.radar_stopping = True
    car.step(400, accel=-0.5, stopping=True)
    car.body_hold = True
    car.step(100, accel=-0.5, stopping=True)
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))
    self.assertFalse(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)


class TestStopBitsRadarOn(unittest.TestCase):
  """STOP_BITS_RADAR_ON on the car: RACE with openpilot's stop bits and command kept on a hold the body has latched,
  STOP_BITS_KEPT's release on the plan's first frame asking to go, and never a word to the radar"""
  BITS_LET_GO, ROLLS = TestStopBitsKept.BITS_LET_GO, TestStopBitsKept.ROLLS
  launch = TestStopBitsKept.launch

  def held(self, mode=STOP_BITS_RADAR_ON):
    car = RaceCar(mode)
    car.speed_kph = 0.
    car.step(400, accel=-0.5, stopping=True)
    car.body_hold = True
    car.step(300, accel=-0.5, stopping=True)
    return car

  def test_the_frame_stays_when_the_body_latches(self):
    car = self.held()
    frames = [dat for _, _, dat, _ in car.sent(0x21b, bus=0, since=car.frame - 200)]
    self.assertGreater(len(frames), 90)  # behind each of the radar's
    self.assertTrue(all(dat[5] & 0x04 and dat[6] & 0x10 and not dat[6] & 0x40 for dat in frames))
    self.assertEqual({4096 - 512}, {accel_raw(dat) for dat in frames})
    self.assertTrue(all(car.enabled[-300:]))
    self.assertEqual([], car.took_radars(since=car.frame - 200))

  def test_race_drops_them_there(self):
    car = self.held(RACE)
    frames = [dat for _, _, dat, _ in car.sent(0x21b, bus=0, since=car.frame - 200)]
    self.assertFalse(any(dat[5] & 0x04 for dat in frames))

  def test_the_bits_dropped_let_the_body_go(self):
    car = self.held()
    go, _ = self.launch(car, True)
    own = car.sent(0x21b, bus=0, since=go + 2)  # on the plan's first frame asking to go
    self.assertFalse(any(dat[5] & 0x04 or dat[6] & 0x40 for _, _, dat, _ in own))
    self.assertTrue(all(car.enabled[go:]))
    self.assertEqual([], car.took_radars(since=go))

  def test_the_pulse_when_the_body_still_holds(self):
    car = self.held()
    go, _ = self.launch(car, False)
    own = car.sent(0x21b, bus=0, since=go + 2)
    pulses = [f for f, _, dat, _ in own if dat[6] & 0x40]
    self.assertEqual(PULSE_FRAMES // 2, len(pulses))
    self.assertAlmostEqual(go + BITS_ONLY_FRAMES, pulses[0], delta=2)
    self.assertFalse(any(dat[5] & 0x04 for _, _, dat, _ in own))
    self.assertTrue(all(car.enabled[go:]))

  def test_at_the_radars_own_stop_too(self):
    car = RaceCar(STOP_BITS_RADAR_ON)
    car.speed_kph = 0.
    car.radar_stopping = True
    car.step(400, accel=-0.5, stopping=True)
    car.body_hold = True
    car.radar_stopping = False  # stock drops its bits at the latch
    car.step(100, accel=-0.5, stopping=True)
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)

  def test_never_a_word_to_the_radar(self):
    car = self.held()
    self.launch(car, False)
    self.assertEqual([], car.sent(0x764, since=1))  # after the release every start sends on its first frame
    self.assertTrue(car.radar_talking)
    self.assertFalse(car.radar.owned)


class TestOwnCruise(unittest.TestCase):
  """OWN_CRUISE on the car: over a radar in standby, openpilot's CRZ_CTRL while its cruise is engaged and its standby
  frame while the radar takes no SET"""
  def standby(self, mode=OWN_CRUISE, set_allowed=False):
    car = RaceCar(mode)
    car.speed_kph = 60.
    car.acc_active = car.radar_engaged = False
    car.radar_set_allowed = set_allowed
    return car

  def wheel(self, car, since=0):
    """CAM_LANEINFO bits 27-26 in openpilot's copies"""
    return [dat[3] >> 2 & 0x3 for _, _, dat, _ in car.sent(0x440, bus=0, since=since)]

  def test_the_orange_wheel_over_a_radar_in_standby(self):
    car = RaceCar(OWN_CRUISE)
    car.speed_kph = 60.
    car.radar_engaged = False  # the PCM's cruise is engaged, the radar's isn't
    car.step(400, accel=0.5)
    self.assertEqual({2}, set(self.wheel(car, since=100)))
    self.assertEqual([], car.sent(0x21c))  # no CRZ_CTRL beside the radar's: the cluster shows both
    car.brake = True
    car.step(100, accel=0.5)
    self.assertEqual(0, self.wheel(car)[-1])

  def test_silenced_on_the_way_into_the_stop_and_back_once_it_rolls(self):
    for mode, early in ((OWN_CRUISE, True), (REJOIN, True), (LAUNCH_FIRST, False)):
      with self.subTest(mode=mode):
        car = RaceCar(mode).radar_long_up()
        car.speed_kph = 3.  # 0.83 m/s, braking for the stop
        car.step(100, accel=-1.)
        self.assertEqual(early, not car.radar_talking)
        self.assertTrue(car.sent(0x21b, bus=0, since=car.frame - 4) and car.acc_active)  # openpilot's alone, when early
        if not early:
          continue
        car.speed_kph = 0.
        car.step(500, accel=-0.5, stopping=True)
        car.step(100, accel=0.5)  # the launch is openpilot's
        self.assertFalse(car.radar_talking)
        car.speed_kph = 1.
        car.step(100, accel=0.5)
        self.assertTrue(car.radar_talking)
        self.assertTrue(car.acc_active)

  def cancels(self, car, since=0):
    return [f for f, _, dat, _ in car.sent(0x9d, since=since) if dat[0] & 0x01]

  def test_a_headless_cruise_is_cancelled(self):
    # route a9: openpilot disengaged over a radar in standby, and the PCM's cruise went on alone
    car = RaceCar(OWN_CRUISE)
    car.speed_kph = 20.
    car.radar_engaged = False
    car.step(300, accel=0.5)
    self.assertEqual([], self.cancels(car))
    start = car.frame  # the PCM keeps its cruise on the radar's standby frames
    car.step(100, enabled=False)
    sent = self.cancels(car, since=start)
    self.assertEqual([start + HEADLESS_FRAMES + HEADLESS_PERIOD * i for i in range(len(sent))], sent)
    self.assertGreaterEqual(len(sent), 4)
    car.acc_active = False  # the PCM takes it
    car.step(5, enabled=False)
    start = car.frame
    car.step(100, enabled=False)
    self.assertEqual([], self.cancels(car, since=start))

  def test_no_cancel_while_someone_commands_the_cruise(self):
    for radar_engaged in (True, False):  # the radar's own cruise openpilot left, and openpilot's over a radar in standby
      car = RaceCar(OWN_CRUISE)
      car.speed_kph = 20.
      car.radar_engaged = radar_engaged
      car.step(300, accel=0.5)
      if radar_engaged:
        car.step(200, enabled=False)
      self.assertEqual([], self.cancels(car))

  def test_the_orange_wheel_through_a_silenced_hold(self):
    for mode, wheel in ((OWN_CRUISE, 2), (LAUNCH_FIRST, 0)):
      with self.subTest(mode=mode):
        car = RaceCar(mode).radar_long_up()
        car.speed_kph = 0.
        car.step(600, accel=-0.5, stopping=True)
        self.assertFalse(car.radar_talking)
        self.assertEqual({wheel}, set(self.wheel(car, since=car.frame - 150)))

  def test_none_over_an_engaged_radar_nor_in_launch_first(self):
    car = RaceCar(OWN_CRUISE)
    car.speed_kph = 60.
    car.step(400, accel=0.5)
    self.assertGreater(len(car.sent(0x21b, bus=0)), 150)
    self.assertEqual({0}, set(self.wheel(car)))
    car = RaceCar(LAUNCH_FIRST)
    car.speed_kph = 60.
    car.radar_engaged = False
    car.step(400, accel=0.5)
    self.assertEqual({0}, set(self.wheel(car)))
    self.assertEqual([], car.sent(0x21c))

  def test_own_standby_frame_while_the_radar_takes_no_set(self):
    car = self.standby()
    car.step(100)
    own = car.sent(0x21b, bus=0)
    self.assertGreater(len(own), 40)
    for _, _, dat, _ in own:
      self.assertFalse(dat[4] & 0x02)  # ACC_ACTIVE
      self.assertTrue(dat[4] & 0x04)   # ACC_SET_ALLOWED
      self.assertEqual(mazdacan.crz_info_inverted_sum(dat), dat[7])
    self.assertEqual([], car.took_radars(since=own[0][0] + 1))
    self.assertEqual([], car.sent(0x21b, bus=2))
    self.assertEqual([], car.sent(0x21c))
    self.assertEqual([], car.sent(0x764, dat=UDS_PROGRAMMING_SESSION))

  def test_none_behind_a_radar_that_takes_one_with_the_brake_main_off_or_in_launch_first(self):
    for kw, mode in ((dict(set_allowed=True), OWN_CRUISE), (dict(), LAUNCH_FIRST)):
      car = self.standby(mode, **kw)
      car.step(100)
      self.assertEqual([], car.sent(0x21b))
    for attr, value in (("brake", True), ("main_on", False)):
      car = self.standby()
      setattr(car, attr, value)
      car.step(100)
      self.assertEqual([], car.sent(0x21b))

  def test_the_race_follows_the_set(self):
    car = self.standby()
    car.step(100)
    car.acc_active = True  # the PCM took the SET on openpilot's frame
    start = car.frame
    car.step(200, accel=0.5)
    own = car.sent(0x21b, bus=0, since=start + 10)
    self.assertTrue(all(dat[4] & 0x02 for _, _, dat, _ in own))
    self.assertAlmostEqual(4096 + 512, accel_raw(own[-1][2]), delta=1)
    frames = [f for f, _, radar in car.pcm_took if not radar]
    self.assertLessEqual(max(b - a for a, b in zip(frames, frames[1:], strict=False)), 4)
    self.assertEqual([], car.took_radars(since=frames[0] + 1))
    self.assertEqual(2, self.wheel(car)[-1])

  def test_a_starting_radar_that_ends_its_cruise_doesnt_end_openpilots(self):
    # route a4: engaged for a frame behind the PCM, then standby again
    for up, kept in ((100, True), (RADAR_UP_FRAMES, False)):
      with self.subTest(radar_up=up):
        car = RaceCar(OWN_CRUISE)
        car.speed_kph = 60.
        car.step(300, accel=0.5)
        car.CI.CC.hold_silence.radar_up = up
        car.sticky_pcm = True
        car.radar_engaged = False
        car.step(100, accel=0.5)
        self.assertEqual(kept, car.acc_active)
        self.assertEqual(kept, bool(car.sent(0x21b, bus=0, since=car.frame - 4)))

  def test_none_while_a_cruise_openpilot_left_goes_on(self):
    car = RaceCar(OWN_CRUISE)
    car.speed_kph = 60.
    car.radar_engaged, car.radar_set_allowed = False, False
    car.step(300, accel=0.5)
    car.brake = True
    car.step(10, accel=0.5)
    car.brake = False
    start = car.frame
    car.step(200, accel=0.5)  # the PCM's cruise still on: the radar's standby frames are to end it
    self.assertEqual([], car.sent(0x21b, since=start))
    self.assertEqual([], car.sent(0x21c, since=start))
    car.acc_active = False
    car.step(100)
    self.assertFalse(car.sent(0x21b, bus=0)[-1][2][4] & 0x02)
    self.assertGreater(len(car.sent(0x21b, bus=0, since=start + 200)), 40)


class TestRejoin(unittest.TestCase):
  def run_it(self, rejoin, frames, pcm_off_at=2, pcm_on_at=None, allowed_at=None):
    out = []
    for i in range(frames):
      pcm = i < pcm_off_at or (pcm_on_at is not None and i >= pcm_on_at)
      frame = radar_frame(i % 16, set_allowed=allowed_at is not None and i >= allowed_at)
      out.append((rejoin.update(True, i == 0, True, pcm, frame), rejoin.active, rejoin.standby))
    return out

  def test_res_once_the_cruise_ended_and_the_radar_takes_it(self):
    out = self.run_it(Rejoin(), 20, pcm_off_at=3, pcm_on_at=10, allowed_at=6)
    self.assertEqual([False] * 6 + [True] * 4 + [False] * 10, [press for press, _, _ in out])
    self.assertEqual([True] * 10 + [False] * 10, [active for _, active, _ in out])
    self.assertFalse(any(standby for _, _, standby in out))

  def test_res_and_the_own_standby_frame_for_a_radar_that_doesnt(self):
    out = self.run_it(Rejoin(), REJOIN_PRESS_FRAMES + 40, pcm_off_at=3)
    first = 3 + REJOIN_WAIT_FRAMES + 1
    last = 3 + REJOIN_PRESS_FRAMES + 1
    self.assertEqual(list(range(first, last)), [i for i, (press, _, _) in enumerate(out) if press])
    self.assertEqual(list(range(first, last)), [i for i, (_, _, standby) in enumerate(out) if standby])
    self.assertEqual(list(range(last)), [i for i, (_, active, _) in enumerate(out) if active])

  def test_the_race_goes_on_when_the_cruise_doesnt_end(self):
    out = self.run_it(Rejoin(), 80, pcm_off_at=1000)
    self.assertFalse(any(press for press, _, _ in out))
    self.assertEqual(list(range(REJOIN_DROP_FRAMES + 1)), [i for i, (_, active, _) in enumerate(out) if active])

  def test_once_per_return_of_the_radar(self):
    rejoin = Rejoin()
    self.run_it(rejoin, 20, pcm_off_at=3, pcm_on_at=10, allowed_at=6)
    self.assertFalse(any(active for _, active, _ in self.run_it(rejoin, 20)))
    rejoin.update(True, False, False, True, None)  # silenced for the next hold
    self.assertTrue(self.run_it(rejoin, 20)[0][1])

  def test_off_ends_it(self):
    rejoin = Rejoin()
    self.run_it(rejoin, 5, pcm_off_at=3)
    self.assertTrue(rejoin.active)
    self.assertFalse(rejoin.update(False, False, True, False, radar_frame(set_allowed=True)))
    self.assertFalse(rejoin.active)


class RejoinCar(RaceCar):
  """The car after the silenced radar's return: the PCM's cruise on under openpilot's frames, the radar in standby
  and long enough up. The PCM ends its cruise on a frame it takes without ACC_ACTIVE and takes a RES while the last
  frame it took has ACC_SET_ALLOWED. The radar allows a SET only with the PCM's cruise off, and engages with it"""
  def __init__(self, mode=REJOIN, radar_ready=True, pcm_takes_res=True, pcm_ends_itself=True):
    """pcm_ends_itself False: as on route a9, the PCM keeps its cruise on the radar's standby frames, and ends it 7
    frames after a CANCEL"""
    super().__init__(mode)
    self.pcm_ends_itself = pcm_ends_itself
    self.cancel_at: int | None = None
    self.radar_ready = radar_ready
    self.pcm_takes_res = pcm_takes_res
    self.radar_engaged = False
    self.speed_kph = 60.
    self.torque = 0.
    self.acc_at: list[bool] = []  # the PCM's cruise as the car state read it, by frame
    self.step(300, accel=0.5)
    self.sticky_pcm = pcm_ends_itself
    self.CI.CC.hold_silence.radar_up = RADAR_UP_FRAMES

  def cc(self, **kw):
    CC = super().cc(**kw).as_builder()
    CC.latActive = CC.enabled
    CC.actuators.torque = self.torque
    return CC.as_reader()

  def step(self, n=1, **cc):
    for _ in range(n):
      self.radar_set_allowed = self.radar_ready and not self.acc_active
      frame = self.frame
      super().step(1, **cc)
      self.acc_at.append(self.radar.obs.stock_cruise_engaged)
      if self.cancel_at is None and any(f == frame and addr == 0x9d and dat[0] & 0x01 for f, addr, dat, _ in self.sends[-8:]):
        self.cancel_at = frame + 7
      if self.cancel_at is not None and frame >= self.cancel_at:
        self.acc_active, self.cancel_at = False, None
      res = [dat for f, addr, dat, _ in self.sends if f == frame and addr == 0x9d and dat[0] & 0x04]
      if res and self.pcm_takes_res and not self.acc_active and self.pcm_took[-1][1][4] & 0x04:
        self.acc_active = True
        self.radar_engaged = self.radar_ready
    return self.CS


class TestRejoinOnTheCar(unittest.TestCase):
  def test_the_radar_joins_and_openpilot_stays_engaged(self):
    car = RejoinCar()
    start = car.frame
    car.step(200, accel=0.5)
    self.assertTrue(car.acc_active and car.radar_engaged)
    self.assertTrue(all(car.enabled[start:]))
    self.assertTrue(car.sent(0x9d, since=start))
    self.assertTrue(all(dat[0] == 0x04 for _, _, dat, _ in car.sent(0x9d, since=start)))
    off = [f for f, dat, radar in car.pcm_took if f >= start and radar and not dat[4] & 0x02]
    self.assertTrue(off)
    # none of openpilot's frames while the cruise is off: the radar allows the SET itself
    on_again = car.sent(0x21b, bus=0, since=off[0])[0][0]
    self.assertLess(on_again - off[0], REJOIN_WAIT_FRAMES + 10)
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][4] & 0x02)
    self.assertAlmostEqual(4096 + 512, accel_raw(car.sent(0x21b, bus=0)[-1][2]), delta=1)
    self.assertEqual(0, car.sent(0x440, bus=0)[-1][2][3] >> 2 & 0x3)  # the radar's own CRZ_CTRL is right again

  def test_the_radar_joins_a_pcm_that_keeps_its_cruise_after_a_cancel(self):
    # route a9: the PCM's cruise went on with openpilot's frames stopped, the rejoin's 0.3 s ran out
    car = RejoinCar(pcm_ends_itself=False)
    start = car.frame
    car.step(200, accel=0.5)
    self.assertTrue(car.acc_active and car.radar_engaged)
    self.assertTrue(all(car.enabled[start:]))
    btns = [dat[0] for _, _, dat, _ in car.sent(0x9d, since=start)]
    self.assertEqual([0x01], btns[:1])  # one CANCEL
    self.assertTrue(len(btns) > 1 and all(b == 0x04 for b in btns[1:]))  # then RES
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][4] & 0x02)

  def test_only_once(self):
    car = RejoinCar(radar_ready=False)  # it doesn't join: still in standby after
    car.step(200, accel=0.5)
    self.assertTrue(car.sent(0x9d))
    start = car.frame
    car.step(600, accel=0.5)
    self.assertEqual([], car.sent(0x9d, since=start))
    self.assertTrue(car.acc_active)

  def test_a_radar_that_still_refuses_leaves_the_cruise_openpilots(self):
    car = RejoinCar(radar_ready=False)
    start = car.frame
    car.step(200, accel=0.5)
    self.assertTrue(car.acc_active)
    self.assertFalse(car.radar_engaged)
    self.assertTrue(all(car.enabled[start:]))
    standby = [f for f, _, dat, _ in car.sent(0x21b, bus=0, since=start) if not dat[4] & 0x02]
    self.assertTrue(standby)
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][4] & 0x02)
    self.assertEqual(2, car.sent(0x440, bus=0)[-1][2][3] >> 2 & 0x3)

  def test_a_res_the_pcm_doesnt_take_is_a_disengagement(self):
    car = RejoinCar(pcm_takes_res=False)
    start = car.frame
    car.step(200, accel=0.5)
    self.assertFalse(car.acc_active)
    self.assertFalse(car.enabled[-1])
    gap = car.enabled[start:].index(False)
    self.assertLess(gap, REJOIN_DROP_FRAMES + REJOIN_PRESS_FRAMES)
    self.assertEqual([], [f for f, _, dat, _ in car.sent(0x21b, since=start + gap) if dat[4] & 0x02])

  def test_no_torque_while_the_cruise_is_off(self):
    car = RejoinCar()
    car.torque = -0.1  # the simulated driver's torque reads -127, which keeps a positive command at 0
    car.step(300, accel=0.5)
    self.assertTrue(car.radar_engaged)
    off = [f for f in range(300, car.frame) if not car.acc_at[f]]
    self.assertTrue(off)
    by_frame = {f: ((dat[0] & 0x0F) << 8 | dat[1]) - 2048 for f, _, dat, _ in car.sent(0x243)}
    self.assertTrue(all(by_frame[f] == 0 for f in off))
    self.assertLess(by_frame[off[0] - 1], 0)
    self.assertEqual(-80, by_frame[car.frame - 1])

  def test_not_before_the_radar_is_up_braking_slow_or_in_own_cruise(self):
    for what in ("radar_up", "braking", "slow", "mode"):
      with self.subTest(what=what):
        car = RejoinCar(OWN_CRUISE if what == "mode" else REJOIN)
        if what == "radar_up":
          car.CI.CC.hold_silence.radar_up = 100
          car.step(200, accel=0.5)
        else:
          if what == "slow":
            car.speed_kph = 5.
          car.step(200, accel=-1. if what == "braking" else 0.5)
        self.assertEqual([], car.sent(0x9d))
        self.assertTrue(car.acc_active)
        self.assertFalse(car.radar_engaged)

  def test_the_brake_in_the_gap_ends_it(self):
    car = RejoinCar()
    start = car.frame
    while car.acc_active:
      car.step(1, accel=0.5)
    car.brake = True
    car.step(100, accel=0.5)
    self.assertFalse(car.acc_active)
    self.assertFalse(car.enabled[-1])
    self.assertEqual([], [f for f, _, dat, _ in car.sent(0x21b, since=start + 5) if dat[4] & 0x02 and f > car.frame - 90])


class TestWayOut(unittest.TestCase):
  """Every state that has openpilot's ACC_ACTIVE at the PCM is left by the brake, CANCEL and openpilot disengaging,
  with a PCM that would never end its cruise by itself"""
  def racing(self, mode):
    car = RaceCar(mode)
    car.speed_kph = 60.
    car.step(300, accel=0.5)
    return car

  def racing_a_standby_radar(self, mode):
    car = RaceCar(mode)
    car.speed_kph = 60.
    car.radar_engaged = False
    car.step(300, accel=0.5)
    return car

  def silenced(self, mode):
    car = RaceCar(mode).radar_long_up()
    car.speed_kph = 0.
    car.step(400, accel=-0.5, stopping=True)
    self.assertTrue(car.radar.owned)
    return car

  def holding_the_bits(self, mode):
    car = RaceCar(mode)
    car.speed_kph = 0.
    car.step(400, accel=-0.5, stopping=True)
    car.body_hold = True
    car.step(100, accel=-0.5, stopping=True)
    self.assertTrue(car.sent(0x21b, bus=0)[-1][2][5] & 0x04)
    return car

  def returned(self, mode):
    car = self.silenced(mode)
    car.step(100, accel=0.5)
    car.speed_kph = 20.  # LAUNCH_FIRST gives the radar back once the car rolls
    car.step(200, accel=0.5)
    self.assertTrue(car.radar_talking)
    return car

  def test_every_state_and_every_way(self):
    states = [(self.racing, RACE), (self.racing_a_standby_radar, RACE)]
    states += [(state, mode) for mode in SILENCING_MODES for state in (self.racing, self.silenced, self.returned)]
    states += [(state, STOP_BITS_RADAR_ON) for state in (self.racing, self.racing_a_standby_radar, self.holding_the_bits)]
    for state, mode in states:
      for way in ("brake", "cancel", "disengage"):
        with self.subTest(state=state.__name__, mode=mode, way=way):
          car = state(mode)
          self.assertTrue(car.sent(0x21b, bus=0, since=car.frame - 4)[-1][2][4] & 0x02)
          car.sticky_pcm = True
          car.radar_engaged = False  # the radar ends its own cruise on the brake and CANCEL, as stock
          kw = dict(accel=0.5)
          if way == "brake":
            car.brake = True
          elif way == "cancel":
            car.cancel = True
          else:
            kw = dict(enabled=False)
          car.step(10, **kw)
          car.brake = car.cancel = False
          start = car.frame
          car.step(600, accel=0.5)  # openpilot enabled for as long as the PCM's cruise is
          self.assertFalse(car.acc_active)
          self.assertEqual([], [f for f, _, dat, _ in car.sent(0x21b, since=start) if dat[4] & 0x02])
          self.assertTrue(car.radar_talking)  # and the radar has the bus again
          self.assertFalse(car.CI.CC.hold_silence.active)


if __name__ == "__main__":
  unittest.main()


class SplitCar(RaceCar):
  """STANDBY_HOLD's car: CANCEL ends the PCM's cruise and the radar's MRCC 7 frames later, the radar allows a SET
  radar_delay frames after that and engages on a RES from then, and the PCM takes a RES while the last frame it took
  has ACC_SET_ALLOWED"""
  def __init__(self, radar_delay=9, pcm_takes_res=True):
    super().__init__(STANDBY_HOLD)
    self.radar_delay = radar_delay
    self.pcm_takes_res = pcm_takes_res
    self.cancel_at: int | None = None
    self.ended_at = 0
    self.torque = 0.
    self.speed_kph = 20.
    self.step(300, accel=0.5)
    self.CI.CC.hold_silence.radar_up = RADAR_UP_FRAMES

  def cc(self, **kw):
    CC = super().cc(**kw).as_builder()
    CC.latActive = CC.enabled
    CC.actuators.torque = self.torque
    return CC.as_reader()

  def step(self, n=1, **cc):
    for _ in range(n):
      frame = self.frame
      self.radar_set_allowed = not self.acc_active and frame >= self.ended_at + self.radar_delay
      super().step(1, **cc)
      btns = [dat[0] for f, addr, dat, _ in self.sends[-8:] if f == frame and addr == 0x9d]
      if self.cancel_at is None and self.acc_active and any(b & 0x01 for b in btns):
        self.cancel_at = frame + 7
      if self.cancel_at is not None and frame >= self.cancel_at:
        self.acc_active = self.radar_engaged = False
        self.cancel_at, self.ended_at = None, frame
      if any(b & 0x04 for b in btns) and not self.acc_active and self.pcm_takes_res and self.pcm_took[-1][1][4] & 0x04:
        self.acc_active = True
        self.radar_engaged = self.radar_set_allowed
    return self.CS

  def into_the_stop(self):
    self.speed_kph = 3.
    self.step(100, accel=-1.)
    self.speed_kph = 0.
    self.step(500, accel=-0.5, stopping=True)

  def presses(self, bit, since=0):
    return [f for f, _, dat, _ in self.sent(0x9d, since=since) if dat[0] & bit]


class TestStandbyHoldOnTheCar(unittest.TestCase):
  def test_the_radars_mrcc_is_off_for_the_stop_and_on_again_after(self):
    car = SplitCar()
    start = car.frame
    car.into_the_stop()
    self.assertTrue(car.acc_active and not car.radar_engaged and car.radar_talking)
    self.assertEqual([], [dat for _, _, dat, _ in car.sent(0x764) if dat == UDS_PROGRAMMING_SESSION])
    self.assertEqual(1, len(car.presses(0x01, since=start)))
    self.assertIn(len(car.presses(0x04, since=start)), (1, 2))
    stop = [dat for _, _, dat, _ in car.sent(0x21b, bus=0, since=car.frame - 50)]
    self.assertTrue(stop and all(dat[5] & 0x04 for dat in stop))  # openpilot's STOPPING behind the radar's standby frames
    # the launch is openpilot's, the radar still in standby
    car.body_hold = True
    car.step(100, accel=-0.5, stopping=True)
    launch = car.frame
    car.step(100, accel=0.5)
    car.body_hold = False
    unlatch = mazdacan.create_crz_info(car.packer, 0, 0, True, True, False, 0., False, True)[1]
    plain = mazdacan.create_crz_info(car.packer, 0, 0, True, True, False, 0., False, False)[1]
    bit = next((i, a ^ b) for i, (a, b) in enumerate(zip(unlatch[:7], plain[:7], strict=True)) if a ^ b)
    self.assertTrue(any(dat[bit[0]] & bit[1] for _, _, dat, _ in car.sent(0x21b, bus=0, since=launch)))
    self.assertFalse(car.radar_engaged)
    # under way: the rejoin, no sooner than the panda's lockout after the split
    car.speed_kph = 10.
    car.step(WINDOW_GAP_FRAMES, accel=0.5)
    self.assertTrue(car.acc_active and car.radar_engaged and car.radar_talking)
    again = car.presses(0x01, since=launch)
    self.assertEqual(1, len(again))
    self.assertGreaterEqual(again[0] - car.presses(0x01, since=start)[0], WINDOW_GAP_FRAMES)
    self.assertTrue(all(car.enabled[start:]))
    # and the next stop is split again
    car.speed_kph = 20.
    car.step(WINDOW_GAP_FRAMES, accel=0.5)
    nxt = car.frame
    car.into_the_stop()
    self.assertTrue(car.acc_active and not car.radar_engaged and car.radar_talking)
    self.assertEqual(1, len(car.presses(0x01, since=nxt)))
    self.assertTrue(all(car.enabled[start:]))

  def test_a_radar_that_took_the_res_is_silenced_for_the_stop(self):
    car = SplitCar(radar_delay=1)
    start = car.frame
    car.into_the_stop()
    self.assertTrue(car.acc_active)
    self.assertFalse(car.radar_talking)
    self.assertTrue(all(car.enabled[start:]))

  def test_a_pcm_that_takes_no_res_leaves_no_cruise(self):
    car = SplitCar(pcm_takes_res=False)
    start = car.frame
    car.speed_kph = 3.
    car.step(200, accel=-1.)
    self.assertFalse(car.acc_active)
    self.assertFalse(car.enabled[-1])
    self.assertLessEqual(len(car.presses(0x04, since=start)), 2)
    self.assertEqual(1, len(car.presses(0x01, since=start)))

  def test_a_stop_within_the_panda_lockout_is_silenced(self):
    car = SplitCar()
    car.CI.CC.window_frames = 0
    car.into_the_stop()
    self.assertEqual([], car.presses(0x01))
    self.assertFalse(car.radar_talking)
    self.assertTrue(car.acc_active)

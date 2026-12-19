import unittest

from opendbc.car.mazda.radar_takeover import (ATTEMPT_BUDGET_FRAMES, UDS_DEFAULT_SESSION, UDS_MIN_GAP_FRAMES, UDS_PERIOD_FRAMES,
                                              UDS_PROGRAMMING_SESSION, UDS_TESTER_PRESENT, CameraSettle, MainSwitch, RadarObservation,
                                              RadarState, RadarTakeover, UdsReply)

PROGRAMMING_ACK = UdsReply(0x06, 0x50, 0x02, 0x00)
DEFAULT_ACK = UdsReply(0x06, 0x50, 0x01, 0x00)


def refusal(nrc):
  return UdsReply(0x03, 0x7F, 0x10, nrc)


class RadarCar:
  """A car around a RadarTakeover, frame by frame. The radar talks at 50 Hz and, when responsive, goes quiet
  ~10 ms after a programming request and talks again ~90 ms after a default one"""
  def __init__(self, responsive=True, talking=True):
    self.takeover = RadarTakeover()
    self.frame = 0
    self.responsive = responsive
    self.talking = talking
    self.bus_alive = True
    self.camera_present = True
    self.camera_booting = False
    self.camera_fault = False
    self.standstill = True
    self.v_ego = 0.
    self.drive_gear = True
    self.stock_engaged = False
    self.release = False
    self.max_kph = 0.

    self.replies: list[UdsReply] = []
    self.pending: list[tuple[int, str]] = []  # (frame, event) the radar acts on
    self.uds: list[tuple[int, bytes]] = []
    self.frames_on: list[bool] = []

  def step(self, n=1, replies=()):
    actions = None
    for _ in range(n):
      for at, event in [p for p in self.pending if p[0] <= self.frame]:
        self.pending.remove((at, event))
        if event == "silence":
          self.talking = False
        elif event == "talk":
          self.talking = True
        else:
          self.replies.append(event)

      stock_frames = int(self.talking and self.bus_alive and self.frame % 2 == 0)
      camera = []
      if self.camera_present and self.frame % 50 == 0:
        camera = [(self.camera_booting, self.camera_fault, False)]
      obs = RadarObservation(
        stock_frames=stock_frames,
        pedals_received=self.bus_alive and self.frame % 2 == 0,
        engine_data_received=self.bus_alive,
        can_valid=self.bus_alive,
        replies=[*self.replies, *replies],
        standstill=self.standstill,
        v_ego=self.v_ego,
        drive_gear=self.drive_gear,
        stock_cruise_engaged=self.stock_engaged,
      )
      replies = ()
      self.replies = []
      self.takeover.observe(obs, camera)
      actions = self.takeover.step(self.release, self.max_kph)

      self.frames_on.append(actions.frames_on)
      if actions.uds is not None:
        self.uds.append((self.frame, actions.uds))
        if self.responsive and actions.uds == UDS_PROGRAMMING_SESSION:
          self.pending += [(self.frame + 1, PROGRAMMING_ACK), (self.frame + 2, "silence")]
        elif self.responsive and actions.uds == UDS_DEFAULT_SESSION:
          self.pending += [(self.frame + 1, DEFAULT_ACK), (self.frame + 9, "talk")]
      self.frame += 1
    return actions

  def settle(self):
    # the camera settles 1 s after its first good msg, the first takeover can follow
    self.step(101)

  def sent(self, msg, since=0):
    return [f for f, m in self.uds if m == msg and f >= since]

  @property
  def state(self):
    return self.takeover.state


class TestRadarTakeover(unittest.TestCase):
  def take_over(self, car):
    car.settle()
    if not car.responsive:
      car.talking = False  # quiet, but unacknowledged
    for _ in range(200):
      car.step()
      if car.takeover.owned:
        return
    self.fail("not owned")

  def test_parked_takeover(self):
    car = RadarCar(responsive=False)
    car.settle()
    self.assertEqual(RadarState.REQUESTING, car.state)
    first = car.sent(UDS_PROGRAMMING_SESSION)
    self.assertEqual(1, len(first))
    self.assertFalse(any(car.frames_on))

    # the radar keeps talking: repeated every 0.5 s
    car.step(200)
    frames = car.sent(UDS_PROGRAMMING_SESSION)
    self.assertEqual([first[0] + 50 * i for i in range(5)], frames)
    self.assertEqual([], car.sent(UDS_TESTER_PRESENT))
    self.assertFalse(any(car.frames_on))

  def test_radar_goes_quiet(self):
    car = RadarCar(responsive=False)
    car.settle()
    request = car.sent(UDS_PROGRAMMING_SESSION)[0]
    car.talking = False
    car.step(4)
    self.assertEqual(RadarState.REQUESTING, car.state)  # 40 ms: one of its own gaps
    car.step(2)
    self.assertEqual(RadarState.OWNED, car.state)
    self.assertTrue(car.frames_on[-1])

    # no acknowledgment: owned only once the radar has been quiet for 1.27 s
    self.assertFalse(car.takeover.owned)
    car.step(130)
    self.assertTrue(car.takeover.owned)
    self.assertTrue(car.takeover.silenced_once)
    self.assertTrue(all(car.frames_on[-130:]))

    tester_present = car.sent(UDS_TESTER_PRESENT)
    self.assertEqual(request + 50, tester_present[0])
    self.assertEqual([tester_present[0] + 50 * i for i in range(len(tester_present))], tester_present)
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_acknowledged_takeover(self):
    # an acknowledged request is owned after 0.25 s of silence
    car = RadarCar()
    car.settle()
    start = car.frame
    while not car.takeover.owned and car.frame - start < 40:
      car.step()
    self.assertLess(car.frame - start, 35)
    self.assertFalse(car.takeover.acc_faulted)

  def test_ack_dropped_when_radar_keeps_talking(self):
    car = RadarCar(responsive=False)
    car.settle()
    car.step(replies=[PROGRAMMING_ACK])
    self.assertTrue(car.takeover.programming_acked)
    car.step(2)  # the radar still talks
    self.assertFalse(car.takeover.programming_acked)

  def test_ack_needs_a_request(self):
    car = RadarCar(responsive=False)
    car.camera_booting = True
    car.step(50, replies=[PROGRAMMING_ACK])
    self.assertFalse(car.takeover.programming_acked)

  def test_refusal(self):
    car = RadarCar(responsive=False)
    car.settle()
    request = car.sent(UDS_PROGRAMMING_SESSION)[0]
    car.step(replies=[refusal(0x22)])
    self.assertTrue(car.takeover.given_up)
    self.assertEqual(RadarState.RESTORING, car.state)

    # undone with a default session request, then stock for the rest of the drive
    car.step(100)
    self.assertEqual([request + 50], car.sent(UDS_DEFAULT_SESSION))
    self.assertEqual(RadarState.STOCK, car.state)
    car.step(2000)
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))
    self.assertFalse(any(car.frames_on))
    self.assertFalse(car.takeover.acc_faulted)

  def test_response_pending(self):
    car = RadarCar(responsive=False)
    car.settle()
    car.step(replies=[refusal(0x78)])
    self.assertFalse(car.takeover.given_up)
    self.assertEqual(RadarState.REQUESTING, car.state)

  def test_other_replies_ignored(self):
    car = RadarCar(responsive=False)
    car.settle()
    # multi-frame fragments and other services' replies
    car.step(replies=[UdsReply(0x10, 0x14, 0x62, 0xF1), UdsReply(0x03, 0x7F, 0x22, 0x31), UdsReply(0x06, 0x50, 0x03, 0)])
    self.assertEqual(RadarState.REQUESTING, car.state)
    self.assertFalse(car.takeover.programming_acked)

  def test_no_answer(self):
    car = RadarCar(responsive=False)
    car.settle()
    car.step(ATTEMPT_BUDGET_FRAMES - 2)
    self.assertEqual(RadarState.REQUESTING, car.state)
    car.step(2)
    self.assertTrue(car.takeover.given_up)
    car.step(100)
    self.assertEqual(1, len(car.sent(UDS_DEFAULT_SESSION)))
    self.assertEqual(RadarState.STOCK, car.state)
    car.step(1000)
    self.assertEqual(20, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_pulling_away_undoes_request(self):
    car = RadarCar(responsive=False)
    car.settle()
    car.step(10)
    car.standstill, car.v_ego = False, 2.
    car.step()
    self.assertEqual(RadarState.RESTORING, car.state)
    car.step(100)
    self.assertEqual(1, len(car.sent(UDS_DEFAULT_SESSION)))
    self.assertEqual(RadarState.STOCK, car.state)
    self.assertFalse(car.takeover.given_up)
    self.assertFalse(car.takeover.release_confirmed)

    # the next stop tries again
    car.step(500)
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))
    car.standstill, car.v_ego = True, 0.
    car.step()
    self.assertEqual(2, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_lost_before_request_sent(self):
    # a request that never went out needs no undo
    car = RadarCar(responsive=False)
    car.settle()
    car.takeover.frames_since_uds = 0  # as if a UDS msg just went out
    car.takeover.state = RadarState.STOCK
    car.uds.clear()
    car.step()
    self.assertEqual(RadarState.REQUESTING, car.state)
    self.assertEqual([], car.uds)
    car.stock_engaged = True
    car.step()
    self.assertEqual(RadarState.STOCK, car.state)
    self.assertEqual([], car.uds)

  def test_rolling_start(self):
    car = RadarCar()
    car.standstill, car.v_ego = False, 15.
    car.step(1000)
    self.assertEqual([], car.uds)
    car.standstill, car.v_ego = True, 0.
    car.step()
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_stock_cruise_engaged(self):
    car = RadarCar()
    car.stock_engaged = True
    car.step(500)
    self.assertEqual([], car.uds)
    car.stock_engaged = False
    car.step()
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_camera_gate(self):
    for setup in ("booting", "fault", "absent"):
      with self.subTest(setup=setup):
        car = RadarCar()
        car.camera_booting = setup == "booting"
        car.camera_fault = setup == "fault"
        car.camera_present = setup != "absent"
        car.step(1000)
        self.assertEqual([], car.uds)

  def test_radar_gap_at_speed(self):
    car = RadarCar()
    car.standstill, car.v_ego = False, 25.
    car.settle()
    car.talking = False
    car.step(10)  # 100 ms
    car.talking = True
    car.step(100)
    self.assertEqual([], car.uds)
    self.assertFalse(any(car.frames_on))
    self.assertEqual(RadarState.STOCK, car.state)

  def test_bus_dropout_is_not_silence(self):
    car = RadarCar()
    car.standstill, car.v_ego = False, 25.
    car.settle()
    car.talking = False
    car.bus_alive = False
    car.step(200)
    car.bus_alive = True
    car.step(126)
    self.assertEqual(RadarState.STOCK, car.state)
    self.assertFalse(any(car.frames_on))
    car.step(5)
    self.assertEqual(RadarState.OWNED, car.state)
    self.assertEqual([], car.sent(UDS_PROGRAMMING_SESSION))

  def test_adoption(self):
    # a radar still silent from a previous process, moving: adopted after 1.27 s, with no request
    car = RadarCar(talking=False)
    car.standstill, car.v_ego = False, 25.
    car.step(130)
    self.assertEqual(RadarState.OWNED, car.state)
    self.assertTrue(car.takeover.owned)
    self.assertEqual([], car.sent(UDS_PROGRAMMING_SESSION))
    self.assertEqual(1, len(car.sent(UDS_TESTER_PRESENT)))
    car.step(100)
    self.assertEqual(3, len(car.sent(UDS_TESTER_PRESENT)))

  def test_adoption_needs_conditions(self):
    car = RadarCar(talking=False)
    car.camera_booting = True
    car.step(500)
    self.assertEqual(RadarState.STOCK, car.state)

  def test_radar_returns_while_owned(self):
    for standstill in (True, False):
      with self.subTest(standstill=standstill):
        car = RadarCar()
        self.take_over(car)
        car.step(200)
        car.standstill, car.v_ego = standstill, 0. if standstill else 20.
        requests = len(car.sent(UDS_PROGRAMMING_SESSION))

        car.talking = True
        car.step()
        self.assertFalse(car.frames_on[-1])
        self.assertFalse(car.takeover.owned)
        self.assertTrue(car.takeover.acc_faulted)
        self.assertEqual(RadarState.STOCK, car.state)

        car.step(60)
        new_requests = len(car.sent(UDS_PROGRAMMING_SESSION)) - requests
        self.assertEqual(int(standstill), new_requests)
        self.assertEqual(not standstill, car.takeover.moving_closed)

  def test_owned_ignores_speed_and_camera(self):
    car = RadarCar()
    self.take_over(car)
    car.standstill, car.v_ego, car.drive_gear = False, 30., False
    car.camera_fault = True
    car.step(500)
    self.assertTrue(car.takeover.owned)
    self.assertEqual(RadarState.OWNED, car.state)

  def test_owned_through_bus_blip(self):
    car = RadarCar()
    self.take_over(car)
    car.step(200)
    car.bus_alive = False
    car.step(30)
    self.assertTrue(car.takeover.owned)
    self.assertTrue(car.frames_on[-1])
    car.bus_alive = True
    car.step()
    self.assertTrue(car.takeover.owned)

  def test_release(self):
    car = RadarCar(responsive=False)
    self.take_over(car)
    car.step(200)
    car.release = True
    start = car.frame
    car.step(120)
    self.assertEqual(RadarState.RESTORING, car.state)
    self.assertFalse(car.takeover.owned)
    defaults = car.sent(UDS_DEFAULT_SESSION)
    self.assertLessEqual(defaults[0] - start, 50)
    self.assertEqual([defaults[0] + 50 * i for i in range(len(defaults))], defaults)
    self.assertGreaterEqual(len(defaults), 2)
    self.assertTrue(all(car.frames_on[-120:]))  # the camera stays fed
    self.assertFalse(car.takeover.acc_faulted)

    # back after 10 frames of talking
    car.talking = True
    car.step(9)
    self.assertFalse(car.takeover.release_confirmed)
    self.assertFalse(car.frames_on[-1])
    car.step()
    self.assertTrue(car.takeover.release_confirmed)
    self.assertEqual(RadarState.STOCK, car.state)
    self.assertFalse(car.takeover.acc_faulted)

    # stays stock while the request stands, parked with every gate open
    car.step(2000)
    self.assertEqual(defaults, car.sent(UDS_DEFAULT_SESSION))
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))
    self.assertTrue(car.takeover.release_confirmed)

    # withdrawn: a fresh takeover
    car.release = False
    car.step()
    self.assertFalse(car.takeover.release_confirmed)
    self.assertFalse(car.takeover.silenced_once)
    self.assertEqual(2, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_fast_release(self):
    # the first request of a release P2server_max after the last tester present, whenever the release comes
    for after in range(1, UDS_PERIOD_FRAMES + 1):
      car = RadarCar()
      car.takeover.fast_release = True
      self.take_over(car)
      car.step(200)
      while car.uds[-1] != (car.frame - 1, UDS_TESTER_PRESENT):
        car.step()
      car.step(after - 1)
      car.release = True
      start, present = car.frame, car.uds[-1][0]
      car.step(40)
      defaults = car.sent(UDS_DEFAULT_SESSION)
      self.assertEqual(max(start, present + UDS_MIN_GAP_FRAMES), defaults[0], after)
      self.assertEqual(1, len(defaults), after)
      self.assertEqual(RadarState.STOCK, car.state, after)

  def test_fast_release_repeats_at_the_period(self):
    car = RadarCar(responsive=False)
    car.takeover.fast_release = True
    self.take_over(car)
    car.step(203)
    car.release = True
    car.step(170)
    defaults = car.sent(UDS_DEFAULT_SESSION)
    self.assertGreaterEqual(len(defaults), 3)
    self.assertEqual([defaults[0] + UDS_PERIOD_FRAMES * i for i in range(len(defaults))], defaults)

  def test_fast_release_only_from_a_silenced_radar(self):
    # undoing a programming request in flight waits out the period as ever
    car = RadarCar(responsive=False)
    car.takeover.fast_release = True
    car.settle()
    car.step(10)
    self.assertEqual(RadarState.REQUESTING, car.state)
    car.release = True
    car.step(60)
    self.assertEqual(car.sent(UDS_PROGRAMMING_SESSION)[-1] + UDS_PERIOD_FRAMES, car.sent(UDS_DEFAULT_SESSION)[0])

  def test_release_timeout(self):
    car = RadarCar(responsive=False)
    self.take_over(car)
    car.release = True
    car.step(ATTEMPT_BUDGET_FRAMES - 1)
    self.assertFalse(car.takeover.release_timed_out)
    car.step(2)
    self.assertTrue(car.takeover.release_timed_out)
    self.assertTrue(car.takeover.acc_faulted)
    sent = len(car.uds)
    car.step(500)
    self.assertEqual(sent, len(car.uds))  # no more UDS
    self.assertTrue(car.frames_on[-1])

    # a late recovery completes it
    car.talking = True
    car.step(11)
    self.assertTrue(car.takeover.release_confirmed)
    self.assertFalse(car.takeover.release_timed_out)
    self.assertFalse(car.takeover.acc_faulted)
    self.assertFalse(car.frames_on[-1])

  def test_release_withdrawn(self):
    car = RadarCar()
    self.take_over(car)
    car.step(100)
    car.release = True
    car.step(5)
    self.assertEqual(RadarState.RESTORING, car.state)
    car.release = False
    car.step(5)
    self.assertEqual(RadarState.RESTORING, car.state)  # the default request finishes first
    requests = len(car.sent(UDS_PROGRAMMING_SESSION))

    for _ in range(200):
      car.step()
      if car.state != RadarState.RESTORING:
        break
    self.assertEqual(RadarState.STOCK, car.state)
    self.assertEqual(requests, len(car.sent(UDS_PROGRAMMING_SESSION)))
    self.assertFalse(car.takeover.release_confirmed)

    # then a normal takeover
    car.step(60)
    self.assertEqual(requests + 1, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_release_before_takeover(self):
    car = RadarCar()
    car.release = True
    car.step(10)
    self.assertTrue(car.takeover.release_confirmed)
    self.assertEqual([], car.uds)
    car.step(2000)
    self.assertEqual([], car.uds)

  def test_release_quiet_radar(self):
    # nothing was sent, but the radar is quiet: go through a default request anyway
    car = RadarCar(talking=False)
    car.release = True
    car.step(20)
    self.assertEqual(1, len(car.sent(UDS_DEFAULT_SESSION)))
    car.step(20)
    self.assertTrue(car.takeover.release_confirmed)

  def test_release_while_requesting(self):
    car = RadarCar(responsive=False)
    car.settle()
    car.release = True
    car.step()
    self.assertEqual(RadarState.RESTORING, car.state)

  def test_restore_frames_need_quiet_radar(self):
    # undoing an unanswered request on a talking radar sends nothing in its place
    car = RadarCar(responsive=False)
    car.settle()
    car.standstill, car.v_ego = False, 2.
    car.step(100)
    self.assertFalse(any(car.frames_on))

  def test_frames_through_undo(self):
    # the request landed just before the car pulled away: the radar went quiet, keep the camera fed until it talks
    car = RadarCar()
    car.settle()
    car.step(3)
    car.standstill, car.v_ego = False, 2.
    car.step()
    self.assertEqual(RadarState.RESTORING, car.state)
    car.step(5)
    self.assertTrue(car.frames_on[-1])
    for _ in range(100):
      car.step()
      if car.state == RadarState.STOCK:
        break
    self.assertEqual(RadarState.STOCK, car.state)
    self.assertFalse(car.frames_on[-1])

  def test_no_fault_while_booting(self):
    car = RadarCar(responsive=False)
    car.camera_booting = True
    car.step(1500)
    self.assertFalse(car.takeover.acc_faulted)


class TestMovingTakeover(unittest.TestCase):
  def car(self, **kw):
    car = RadarCar(**kw)
    car.max_kph = 30 * 3.6
    car.standstill, car.v_ego = False, 20.
    return car

  def test_disabled_by_default(self):
    car = RadarCar()
    car.standstill, car.v_ego = False, 20.
    car.step(500)
    self.assertEqual([], car.uds)

  def test_moving_request(self):
    car = self.car()
    car.settle()
    self.assertEqual(1, len(car.sent(UDS_PROGRAMMING_SESSION)))

  def test_moving_gates(self):
    for name, change in (("speed", {"v_ego": 31.}), ("gear", {"drive_gear": False}), ("mrcc", {"stock_engaged": True}),
                         ("camera", {"camera_booting": True}), ("bus", {"bus_alive": False})):
      with self.subTest(name=name):
        car = self.car()
        for k, v in change.items():
          setattr(car, k, v)
        car.step(500)
        self.assertEqual([], car.uds)

  def test_moving_undo(self):
    for change in ({"v_ego": 31.}, {"stock_engaged": True}):
      with self.subTest(change=change):
        car = self.car(responsive=False)
        car.settle()
        for k, v in change.items():
          setattr(car, k, v)
        car.step(60)
        self.assertEqual(1, len(car.sent(UDS_DEFAULT_SESSION)))

  def test_moving_refusal_closes_both_paths(self):
    for failure in ("refusal", "timeout"):
      with self.subTest(failure=failure):
        car = self.car(responsive=False)
        car.settle()
        if failure == "refusal":
          car.step(replies=[refusal(0x31)])
        else:
          car.step(ATTEMPT_BUDGET_FRAMES)
        car.step(100)
        car.standstill, car.v_ego = True, 0.
        car.step(1000)
        self.assertEqual(1 if failure == "refusal" else 20, len(car.sent(UDS_PROGRAMMING_SESSION)))
        self.assertEqual(RadarState.STOCK, car.state)

  def test_owned_above_limit(self):
    car = self.car()
    car.settle()
    car.step(50)
    self.assertTrue(car.takeover.owned)
    car.v_ego = 40.
    car.step(100)
    self.assertTrue(car.takeover.owned)


class TestCameraSettle(unittest.TestCase):
  def test_boot_marker(self):
    camera = CameraSettle()
    for frame in range(400):
      camera.update([(True, False, False)] if frame % 50 == 0 else [])
    self.assertFalse(camera.settled)
    camera.update([(False, False, False)])
    for _ in range(98):
      camera.update([])
      self.assertFalse(camera.settled)
    camera.update([])
    self.assertTrue(camera.settled)

  def test_fault_never_settles(self):
    camera = CameraSettle()
    for frame in range(1000):
      camera.update([(False, True, False)] if frame % 50 == 0 else [])
      self.assertFalse(camera.settled)

  def test_no_msg_not_settled(self):
    camera = CameraSettle()
    for _ in range(1000):
      camera.update([])
    self.assertFalse(camera.settled)

  def test_freshness(self):
    camera = CameraSettle()
    camera.update([(False, False, True)])
    for _ in range(149):
      camera.update([])
    self.assertTrue(camera.settled)  # a 1.5 s gap is still fresh
    self.assertTrue(camera.high_beam)
    camera.update([])
    self.assertFalse(camera.settled)
    self.assertFalse(camera.high_beam)

  def test_high_beam_ignored(self):
    camera = CameraSettle()
    for frame in range(200):
      camera.update([(False, False, True)] if frame % 50 == 0 else [])
    self.assertTrue(camera.settled)

  def test_bad_sample_restarts(self):
    camera = CameraSettle()
    for frame in range(200):
      camera.update([(False, False, False)] if frame % 50 == 0 else [])
    camera.update([(True, False, False)])
    camera.update([])
    self.assertFalse(camera.settled)


class TestMainSwitch(unittest.TestCase):
  def test_debounce(self):
    for brake in (False, True):  # the brake makes no difference: the switch doesn't see it
      with self.subTest(brake=brake):
        main = MainSwitch()
        self.assertFalse(main.on)
        main.update([(True, False)])
        self.assertTrue(main.on)
        main.update([(False, False)] * 9)
        self.assertTrue(main.on)
        main.update([(True, False)])
        main.update([(False, False)] * 9 + [(False, True)])
        self.assertTrue(main.on)
        main.update([(False, False)] * 10)
        self.assertFalse(main.on)

  def test_counts_samples(self):
    main = MainSwitch()
    main.update([(False, True)])
    for _ in range(4):
      main.update([(False, False)] * 2)
    self.assertTrue(main.on)
    main.update([(False, False)] * 2)
    self.assertFalse(main.on)


if __name__ == "__main__":
  unittest.main()

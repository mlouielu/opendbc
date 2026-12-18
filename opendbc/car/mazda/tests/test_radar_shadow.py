import unittest

from opendbc.car.mazda.longcontrol import (ACCEL_MAX, ACCEL_MIN, BODY_HOLD_ACCEL, BREAKAWAY_MAX, JERK_UP, PULSE_ACCEL_MAX,
                                           PULSE_FRAMES)
from opendbc.car.mazda.mazdacan import crz_info_inverted_sum
from opendbc.car.mazda.radar_probe import crz_info_probe
from opendbc.car.mazda.radar_shadow import (BRAKE_PRIORITY_OFF, BRAKE_PRIORITY_ON, MATCH_TOL, RADAR_FRAME_DT, SHARE_MIN,
                                            Arbiter, Ownership, RadarShadow, crz_info_accel, crz_info_stop_bits)

# the radar's engaged frame: ACCEL_CMD -0.3 (raw 3789), ACC_ACTIVE, ACC_SET_ALLOWED, NEW_SIGNAL_7, counter 5
ENGAGED = bytes.fromhex("01FFE1D9A6800500")
ENGAGED = ENGAGED[:7] + bytes([crz_info_inverted_sum(ENGAGED)])
STANDBY = bytes.fromhex("01FFE3FFC000005D")  # cruise not engaged
STEP = JERK_UP * RADAR_FRAME_DT
RAW = 1 / 1024


def radar(accel: float, counter: int = 5) -> bytes:
  """the radar's engaged frame asking for accel"""
  return crz_info_probe(ENGAGED, counter, accel - crz_info_accel(ENGAGED))


def with_bits(dat: bytes, byte: int, mask: int) -> bytes:
  dat = bytearray(dat)
  dat[byte] |= mask
  dat[7] = crz_info_inverted_sum(dat)
  return bytes(dat)


class TestFrame(unittest.TestCase):
  def test_decodes_the_radar_frame(self):
    self.assertAlmostEqual(-0.3, crz_info_accel(ENGAGED), delta=RAW)
    self.assertAlmostEqual(-2.0, crz_info_accel(radar(-2.0)), delta=RAW)
    self.assertFalse(crz_info_stop_bits(ENGAGED))
    for byte, mask in ((5, 0x04), (6, 0x10), (6, 0x40)):  # STOPPING, STOPPING_2, RESUME_UNLATCHING
      self.assertTrue(crz_info_stop_bits(with_bits(ENGAGED, byte, mask)))


class TestArbiter(unittest.TestCase):
  def settle(self, arb, radar_accel, plan, frames=200, standstill=False):
    out = [arb.update(radar_accel, plan, standstill) for _ in range(frames)]
    return out[-1]

  def test_openpilot_has_the_command_in_ordinary_cruise(self):
    arb = Arbiter()
    arb.reset(-0.3)
    self.assertAlmostEqual(0.5, self.settle(arb, -0.3, 0.5))   # more than the radar asks
    self.assertAlmostEqual(-1.2, self.settle(arb, 0.4, -1.2))  # and less
    self.assertFalse(arb.radar_priority)

  def test_hard_radar_braking_is_never_weakened(self):
    arb = Arbiter()
    arb.reset(0.2)
    self.settle(arb, 0.2, 0.6)
    # the radar slams on the brakes: the very next copy carries its command, no ramp on the way down
    self.assertEqual(-3.0, arb.update(-3.0, 0.6))
    self.assertTrue(arb.radar_priority)
    # openpilot braking even harder still goes through
    self.assertEqual(-3.4, arb.update(-3.0, -3.4))

  def test_priority_has_hysteresis(self):
    arb = Arbiter()
    arb.reset(0.)
    arb.update(BRAKE_PRIORITY_ON - 0.01, 0.5)
    self.assertTrue(arb.radar_priority)
    mid = (BRAKE_PRIORITY_ON + BRAKE_PRIORITY_OFF) / 2
    self.assertLessEqual(arb.update(mid, 0.5), mid)  # between the thresholds: still no more than the radar's
    self.assertTrue(arb.radar_priority)
    arb.update(BRAKE_PRIORITY_OFF + 0.01, 0.5)
    self.assertFalse(arb.radar_priority)
    # and coming from above, the same mid value doesn't take it
    arb.update(mid, 0.5)
    self.assertFalse(arb.radar_priority)

  def test_the_command_comes_back_without_a_step(self):
    arb = Arbiter()
    arb.reset(0.)
    arb.update(-3.0, 0.5)
    last = arb.accel
    for _ in range(100):
      accel = arb.update(0., 0.5)
      self.assertLessEqual(accel - last, STEP + 1e-9)
      last = accel
    self.assertAlmostEqual(0.5, last)

  def test_at_a_standstill_the_radars_braking_holds(self):
    arb = Arbiter()
    arb.reset(-0.5)
    self.assertAlmostEqual(-0.5, self.settle(arb, -0.5, 1.0, standstill=True))  # openpilot can't go against it
    self.assertAlmostEqual(-1.0, self.settle(arb, 0.8, -1.0, standstill=True))  # but it can hold the stop
    self.assertAlmostEqual(-RAW, self.settle(arb, -2 * RAW, 1.0, standstill=True) + RAW)  # one bit under the relaxed command

  def test_at_a_standstill_the_radars_relaxed_command_lets_openpilot_launch(self):
    arb = Arbiter()
    arb.reset(BODY_HOLD_ACCEL)
    self.assertAlmostEqual(1.0, self.settle(arb, BODY_HOLD_ACCEL, 1.0, standstill=True))  # the body holds, the radar waits
    self.assertAlmostEqual(-1.0, self.settle(arb, BODY_HOLD_ACCEL, -1.0, standstill=True))

  def test_bounded(self):
    arb = Arbiter()
    arb.reset(0.)
    self.assertEqual(ACCEL_MIN, arb.update(0., -9.))
    self.assertAlmostEqual(ACCEL_MAX, self.settle(arb, 0., 9.))


class TestOwnership(unittest.TestCase):
  def run_pcm(self, takes, copy=0.5, radar=-0.3, own=None):
    """a PCM that follows the copy (True) or the radar's frame (False) each cycle, its request read 0.001 off, a cycle late"""
    own = own or Ownership()
    last = None
    for ours in takes:
      if last is not None:
        own.observe(last + 0.001)
      own.cycle(copy, radar)
      last = copy if ours else radar
    return own

  def test_the_share_is_what_the_pcm_followed(self):
    self.assertEqual(1., self.run_pcm([True] * 60).share)
    self.assertEqual(0., self.run_pcm([False] * 60).share)
    self.assertAlmostEqual(0.75, self.run_pcm([True, True, True, False] * 15).share, delta=0.03)

  def test_nothing_to_tell_while_the_commands_agree(self):
    own = self.run_pcm([True] * 60, copy=-0.3, radar=-0.3 + MATCH_TOL / 2)
    self.assertIsNone(own.share)

  def test_a_request_that_fits_neither_isnt_counted(self):
    own = Ownership()
    for _ in range(60):
      own.cycle(0.5, -0.3)
      own.observe(0.1)  # e.g. rate limited between the two
    self.assertIsNone(own.share)

  def test_needs_enough_samples_and_forgets_after_a_second(self):
    self.assertIsNone(self.run_pcm([True] * SHARE_MIN).share)  # one short: the first cycle has no request yet
    self.assertEqual(1., self.run_pcm([True] * (SHARE_MIN + 1)).share)
    own = self.run_pcm([False] * 60)
    self.assertEqual(1., self.run_pcm([True] * 60, own=own).share)

  def test_a_changing_command_is_still_followed(self):
    # the copy ramps 0.08 a cycle and the request trails it by two cycles
    own, copies = Ownership(), []
    for i in range(60):
      if len(copies) >= 2:
        own.observe(copies[-2])
      copies.append(-0.3 + 0.08 * min(i, 20))
      own.cycle(copies[-1], -0.3)
    self.assertEqual(1., own.share)


class TestRadarShadow(unittest.TestCase):
  def run_shadow(self, frames, plan=0.5, radar_accel=-0.3, v_ego=20., shadow=None, start=0, **kw):
    """the radar's frame every other control frame, its counter counting up, as on the bus"""
    shadow, out = shadow or RadarShadow(), []
    for f in range(start, start + frames):
      stock = radar(radar_accel, f // 2) if f % 2 == 0 else None
      dat = shadow.update(kw.get("enabled", True), kw.get("allowed", True), stock, plan, v_ego, kw.get("standstill", False),
                          kw.get("body_hold", False), a_ego=kw.get("a_ego"), gas_pressed=kw.get("gas_pressed", False),
                          stopping=kw.get("stopping", False))
      if dat is not None:
        out.append((f, dat))
    return shadow, out

  def test_a_copy_behind_every_radar_frame(self):
    shadow, out = self.run_shadow(400)
    self.assertEqual(list(range(0, 400, 2)), [f for f, _ in out])
    self.assertTrue(shadow.active)
    self.assertEqual(200, shadow.sent)
    for f, dat in out:
      stock = radar(-0.3, f // 2)
      self.assertEqual((f // 2 + 1) % 16, dat[6] & 0x0F)  # the radar's counter + 1
      self.assertEqual(crz_info_inverted_sum(dat), dat[7])
      # everything but ACCEL_CMD, the counter and the checksum as the radar sent it
      self.assertEqual(stock[:2], dat[:2])
      self.assertEqual(stock[2] & 0xFC, dat[2] & 0xFC)
      self.assertEqual(stock[4] & 0x1F, dat[4] & 0x1F)
      self.assertEqual(stock[5], dat[5])
      self.assertEqual(stock[6] & 0xF0, dat[6] & 0xF0)
    self.assertAlmostEqual(0.5, crz_info_accel(out[-1][1]), delta=RAW)

  def test_starts_from_the_radars_command(self):
    _, out = self.run_shadow(100, plan=1.0, radar_accel=-0.3)
    accels = [crz_info_accel(dat) for _, dat in out]
    self.assertLessEqual(accels[0] - -0.3, STEP + RAW)
    for a, b in zip(accels, accels[1:], strict=False):
      self.assertLessEqual(b - a, STEP + RAW)

  def test_after_the_gas_starts_from_the_cars_acceleration(self):
    # drive 70 at 28.1 s: the radar at +1.8 while the gas drove the car at +0.8, openpilot's plan +0.8
    shadow, out = self.run_shadow(20, plan=0.8, radar_accel=1.8, allowed=False, gas_pressed=True)
    self.assertEqual([], out)
    shadow, out = self.run_shadow(20, plan=0.8, radar_accel=1.8, a_ego=0.8, shadow=shadow, start=20)
    accels = [crz_info_accel(dat) for _, dat in out]
    self.assertAlmostEqual(0.8, accels[0], delta=STEP + RAW)
    self.assertTrue(all(abs(a - 0.8) <= STEP + RAW for a in accels))

  def test_after_the_gas_rises_from_the_car_within_the_jerk_limit(self):
    # a launch at 5 m/s, where the shaper lets a positive command climb at 3 m/s^3
    shadow, _ = self.run_shadow(10, plan=1.5, v_ego=5., allowed=False, gas_pressed=True)
    _, out = self.run_shadow(100, plan=1.5, radar_accel=1.5, v_ego=5., a_ego=0.2, shadow=shadow, start=10)
    accels = [crz_info_accel(dat) for _, dat in out]
    self.assertLessEqual(accels[0] - 0.2, STEP + RAW)
    for a, b in zip(accels, accels[1:], strict=False):
      self.assertLessEqual(b - a, STEP + RAW)
    self.assertAlmostEqual(1.5, accels[-1], delta=RAW)

  def test_only_the_takeover_after_the_gas_starts_from_the_car(self):
    shadow, _ = self.run_shadow(10, plan=0.5, allowed=False, gas_pressed=True)
    shadow, _ = self.run_shadow(10, plan=0.5, radar_accel=0.5, a_ego=0.5, shadow=shadow, start=10)
    self.assertFalse(shadow.after_gas)
    # dropped again without the gas (here not allowed): back from the radar's command
    shadow, _ = self.run_shadow(10, plan=0.5, allowed=False, shadow=shadow, start=20)
    _, out = self.run_shadow(4, plan=1.0, radar_accel=-0.3, a_ego=0.9, shadow=shadow, start=30)
    self.assertLessEqual(crz_info_accel(out[0][1]) - -0.3, STEP + RAW)

  def test_without_the_cars_acceleration_starts_from_the_radar(self):
    shadow, _ = self.run_shadow(10, plan=0.5, allowed=False, gas_pressed=True)
    _, out = self.run_shadow(4, plan=1.0, radar_accel=-0.3, shadow=shadow, start=10)
    self.assertLessEqual(crz_info_accel(out[0][1]) - -0.3, STEP + RAW)

  def test_the_radars_hard_brake_goes_out_at_once(self):
    shadow, _ = self.run_shadow(200, plan=0.5, radar_accel=0.)
    _, out = self.run_shadow(2, plan=0.5, radar_accel=-3.0, shadow=shadow, start=200)
    self.assertAlmostEqual(-3.0, crz_info_accel(out[0][1]), delta=RAW)
    self.assertTrue(shadow.radar_priority)

  def test_reports_whose_command_the_pcm_follows(self):
    shadow = RadarShadow()
    self.assertIsNone(shadow.pcm_share)
    for f in range(400):
      if f % 2 == 0:
        shadow.observe([shadow.accel + 0.001], False)  # the PCM follows the last copy
      shadow.update(True, True, radar(-0.3, f // 2) if f % 2 == 0 else None, 0.5, 20., False)
    self.assertEqual(1., shadow.pcm_share)
    # at a standstill the PCM's request is rate limited: not judged
    before = list(shadow.ownership.verdicts)
    shadow.observe([-0.3], True)
    self.assertEqual(before, list(shadow.ownership.verdicts))
    shadow.update(True, False, None, 0.5, 20., False)
    self.assertIsNone(shadow.pcm_share)

  def test_off_and_not_allowed_send_nothing(self):
    for kw in ({"enabled": False}, {"allowed": False}):
      shadow, out = self.run_shadow(100, **kw)
      self.assertEqual([], out)
      self.assertFalse(shadow.active)
    # allowed, then not: stops on that frame
    shadow, _ = self.run_shadow(100)
    _, out = self.run_shadow(100, shadow=shadow, start=100, allowed=False)
    self.assertEqual([], out)
    self.assertFalse(shadow.active)
    self.assertFalse(shadow.radar_priority)

  def test_never_copies_what_it_must_not(self):
    refused = [
      STANDBY,                                                 # the radar's cruise isn't engaged
      ENGAGED[:7] + bytes([ENGAGED[7] ^ 0x01]),                # a checksum not reproduced here
      ENGAGED[:7],
      with_bits(ENGAGED, 5, 0x04),                             # STOPPING: the radar's stop stays whole
      with_bits(ENGAGED, 6, 0x10),                             # STOPPING_2
      radar(ACCEL_MIN - 0.2),                                  # braking harder than openpilot may send
      radar(ACCEL_MAX + 0.5),
    ]
    for stock in refused:
      shadow, _ = self.run_shadow(100)
      self.assertIsNone(shadow.update(True, True, stock, 0.5, 20., False), stock.hex())
      self.assertFalse(shadow.active)
    # RESUME_UNLATCHING: while no copy goes out the radar's go stays whole, and doesn't start the copy
    shadow = RadarShadow()
    self.assertIsNone(shadow.update(True, True, with_bits(ENGAGED, 6, 0x40), 0.5, 20., False))
    self.assertFalse(shadow.active)
    # while one does, it's copied with the unlatch bit cleared
    shadow, _ = self.run_shadow(100)
    dat = shadow.update(True, True, with_bits(ENGAGED, 6, 0x40), 0.5, 20., False)
    self.assertIsNotNone(dat)
    self.assertFalse(dat[6] & 0x40)
    self.assertEqual(crz_info_inverted_sum(dat), dat[7])
    self.assertTrue(shadow.active)

  def run_unlatching(self, frames, shadow, start, unlatch_every=2, **kw):
    """the radar's frames, RESUME_UNLATCHING on every unlatch_every-th of them, as the radar pulsed in drive 8d seg 3"""
    out = []
    for f in range(start, start + frames):
      stock = None
      if f % 2 == 0:
        stock = radar(kw["radar_accel"], f // 2)
        if (f // 2) % unlatch_every == 0:
          stock = with_bits(stock, 6, 0x40)
      dat = shadow.update(True, True, stock, kw["plan"], kw.get("v_ego", 0.), kw.get("standstill", True),
                          kw.get("body_hold", False), stopping=kw.get("stopping", False))
      if dat is not None:
        out.append((f, stock, dat))
    return out

  def test_vetoes_the_radars_launch_while_openpilot_holds(self):
    # drive 8d seg 3 at 50 s: openpilot stopped for nothing the radar saw, which pulsed RESUME_UNLATCHING from the
    # standstill on. Every radar frame gets a copy, none with the unlatch bit, all with the stop bits and braking
    stopped = dict(plan=-1.0, radar_accel=1.9, stopping=True)
    shadow, _ = self.run_shadow(200, v_ego=0., standstill=True, **stopped)
    out = self.run_unlatching(400, shadow, 200, **stopped)
    self.assertEqual(list(range(200, 600, 2)), [f for f, _, _ in out])
    self.assertTrue(any(stock[6] & 0x40 for _, stock, _ in out))
    for f, _, d in out:
      self.assertFalse(d[6] & 0x40)
      self.assertTrue(d[5] & 0x04 and d[6] & 0x10)
      self.assertEqual((f // 2 + 1) % 16, d[6] & 0x0F)
      self.assertEqual(crz_info_inverted_sum(d), d[7])
      self.assertAlmostEqual(-1.0, crz_info_accel(d), delta=RAW)
    self.assertTrue(shadow.active)

  def test_vetoes_the_radars_launch_of_a_body_held_stop(self):
    # the body holds and openpilot still wants to stay: the relaxed command, no unlatch, no stop bits
    held = dict(plan=-1.0, radar_accel=1.9, body_hold=True)
    shadow, _ = self.run_shadow(400, v_ego=0., standstill=True, **held)
    out = self.run_unlatching(200, shadow, 400, **held)
    self.assertEqual(100, len(out))
    for _, _, d in out:
      self.assertFalse(crz_info_stop_bits(d))
      self.assertAlmostEqual(BODY_HOLD_ACCEL, crz_info_accel(d), delta=RAW)

  def test_the_radars_launch_doesnt_restart_the_copy(self):
    # drive 8e seg 6: the radar's own stop held by the body, the plan asks to go and both launch. The copy carries on
    # with openpilot's launch through the radar's pulses: no stop bits, no step, never from the radar's command
    held = dict(radar_accel=BODY_HOLD_ACCEL, v_ego=0., standstill=True, body_hold=True)
    shadow, _ = self.run_shadow(400, plan=-1.0, **held)
    shadow, _ = self.run_shadow(30, plan=0.8, shadow=shadow, start=400, **held)  # openpilot's own pulse is over
    out = self.run_unlatching(200, shadow, 430, plan=0.8, radar_accel=1.9)  # and the body let go
    self.assertTrue(shadow.active)
    self.assertEqual(list(range(430, 630, 2)), [f for f, _, _ in out])
    accels = [crz_info_accel(d) for _, _, d in out]
    for _, _, d in out:
      self.assertFalse(d[5] & 0x04 or d[6] & 0x10 or d[6] & 0x40)
    for a, b in zip(accels, accels[1:], strict=False):
      self.assertLessEqual(b - a, STEP + RAW)
    self.assertLessEqual(max(accels), BREAKAWAY_MAX + RAW)  # openpilot's breakaway ramp, not the radar's +1.9

  def test_the_radars_launch_while_openpilot_brakes_rolling(self):
    # drive 8d seg 3 at 50.69 s: rolling, openpilot no longer stopping but braking, the radar still pulsing
    shadow, _ = self.run_shadow(200, plan=-0.4, radar_accel=1.9, v_ego=0.3)
    out = self.run_unlatching(100, shadow, 200, plan=-0.4, radar_accel=1.9, v_ego=0.3, standstill=False)
    self.assertEqual(50, len(out))
    self.assertTrue(all(crz_info_accel(d) <= -0.4 + RAW and not d[6] & 0x40 for _, _, d in out))

  def test_standstill_takes_the_lower(self):
    _, out = self.run_shadow(200, plan=1.0, radar_accel=-0.5, v_ego=0., standstill=True)
    self.assertAlmostEqual(-0.5, crz_info_accel(out[-1][1]), delta=RAW)

  def test_launches_from_a_body_held_stop_with_one_pulse(self):
    # drive 61 at 204 to 216 s: the body holds, the radar's command is its relaxed raw -1 and it waits for the driver
    held = dict(radar_accel=BODY_HOLD_ACCEL, v_ego=0., standstill=True, body_hold=True)
    shadow, out = self.run_shadow(400, plan=-1.0, **held)
    self.assertTrue(all(crz_info_accel(d) <= 0 and not d[6] & 0x40 for _, d in out))  # holding: no pulse, nothing positive
    # the lead pulls away and the plan asks to go
    _, out = self.run_shadow(60, plan=0.8, shadow=shadow, start=400, **held)
    pulse = [f for f, d in out if d[6] & 0x40]
    self.assertEqual(PULSE_FRAMES // 2, len(pulse))  # every copy of the pulse's 0.18 s
    self.assertLess(pulse[0] - 400, 20)  # within 0.2 s of the plan asking
    for _, d in out:
      self.assertFalse(crz_info_stop_bits(d) and not d[6] & 0x40)  # never a stop bit
      self.assertEqual(crz_info_inverted_sum(d), d[7])
      if d[6] & 0x40:
        self.assertLessEqual(crz_info_accel(d), PULSE_ACCEL_MAX + RAW)
    # the body lets go and the car is still stopped: the command climbs to get it rolling
    _, out = self.run_shadow(200, plan=0.8, shadow=shadow, start=460, radar_accel=BODY_HOLD_ACCEL, v_ego=0., standstill=True)
    self.assertGreater(crz_info_accel(out[-1][1]), 0.7)
    self.assertFalse(any(d[6] & 0x40 for _, d in out))  # one pulse

  def test_a_passing_positive_plan_doesnt_launch(self):
    held = dict(radar_accel=BODY_HOLD_ACCEL, v_ego=0., standstill=True, body_hold=True)
    shadow, _ = self.run_shadow(400, plan=-1.0, **held)
    _, out = self.run_shadow(10, plan=0.2, shadow=shadow, start=400, **held)  # under 0.2 s of it
    _, more = self.run_shadow(100, plan=-1.0, shadow=shadow, start=410, **held)
    self.assertFalse(any(d[6] & 0x40 or crz_info_accel(d) > 0 for _, d in out + more))

  def test_no_launch_against_the_radars_braking(self):
    held = dict(radar_accel=-0.5, v_ego=0., standstill=True, body_hold=True)
    shadow, _ = self.run_shadow(400, plan=-1.0, **held)
    _, out = self.run_shadow(300, plan=0.8, shadow=shadow, start=400, **held)
    self.assertLessEqual(max(crz_info_accel(d) for _, d in out), -0.5 + RAW)

  def test_holds_a_stop_the_radar_doesnt_make(self):
    # drives 88 and 89: a stop sign, the radar wants to go. The command alone held 2.5 to 3 s: the stop bits go out
    _, out = self.run_shadow(400, plan=-1.0, radar_accel=1.9, v_ego=0., standstill=True)
    for _, d in out:
      self.assertTrue(d[5] & 0x04 and d[6] & 0x10)  # STOPPING and STOPPING_2
      self.assertFalse(d[6] & 0x40)
      self.assertEqual(crz_info_inverted_sum(d), d[7])
      self.assertLessEqual(crz_info_accel(d), 0.)
    self.assertAlmostEqual(-1.0, crz_info_accel(out[-1][1]), delta=RAW)

  def test_stop_bits_from_the_planners_stopping_state(self):
    # still rolling, as openpilot-only mode sends them
    _, out = self.run_shadow(50, plan=-0.5, radar_accel=1.9, v_ego=1., stopping=True)
    self.assertTrue(all(d[5] & 0x04 and d[6] & 0x10 for _, d in out))
    _, out = self.run_shadow(50, plan=-0.5, radar_accel=1.9, v_ego=1.)
    self.assertFalse(any(crz_info_stop_bits(d) for _, d in out))

  def test_the_body_takes_the_hold_from_the_stop_bits(self):
    stopped = dict(radar_accel=1.9, v_ego=0., standstill=True)
    shadow, _ = self.run_shadow(400, plan=-1.0, **stopped)
    # the body holds: as the radar does, no stop bits and its relaxed command
    _, out = self.run_shadow(100, plan=-1.0, shadow=shadow, start=400, body_hold=True, **stopped)
    self.assertFalse(any(crz_info_stop_bits(d) for _, d in out[2:]))
    self.assertAlmostEqual(BODY_HOLD_ACCEL, crz_info_accel(out[-1][1]), delta=RAW)

  def test_launches_from_a_stop_the_body_never_held(self):
    # no lead: the radar wants to go, openpilot holds the stop with its stop bits and the body hasn't taken it yet
    stopped = dict(radar_accel=1.5, v_ego=0., standstill=True)
    shadow, out = self.run_shadow(200, plan=-1.0, **stopped)
    self.assertAlmostEqual(-1.0, crz_info_accel(out[-1][1]), delta=RAW)
    _, out = self.run_shadow(300, plan=0.8, shadow=shadow, start=200, **stopped)
    self.assertFalse(any(d[6] & 0x40 for _, d in out))  # nothing to unlatch
    self.assertFalse(any(crz_info_stop_bits(d) for _, d in out[20:]))  # released within 0.2 s
    self.assertGreater(crz_info_accel(out[-1][1]), 0.7)
    accels = [crz_info_accel(d) for _, d in out]
    self.assertLessEqual(max(b - a for a, b in zip(accels, accels[1:], strict=False)), STEP + RAW)  # no step up

  def test_the_plan_is_shaped_like_an_owned_command(self):
    # at highway speed the positive command is capped as when openpilot owns the radar (longcontrol's ceiling)
    _, out = self.run_shadow(600, plan=2.0, radar_accel=0., v_ego=30.)
    self.assertLess(crz_info_accel(out[-1][1]), 0.7)


if __name__ == "__main__":
  unittest.main()

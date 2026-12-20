from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, Bus, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.aeb_replay import MOVING_COMBOS, REPLAY_MAX_SPEED, AebReplay, CrzCtrlReplay
from opendbc.car.mazda.longcontrol import LAUNCH_INTENT_COUNT, LongControl
from opendbc.car.mazda.radar_probe import CRZ_INFO_ADDR, PROBE_MIN_SPEED, RadarProbe
from opendbc.car.mazda.radar_race import (EARLY_RETURN_SPEED, EARLY_SILENCE_ACCEL, EARLY_SILENCE_SPEED, WINDOW_GAP_FRAMES, Split,
                                          crz_info_engaged, crz_info_plain,
                                          FIRST_FRAME_MODES, LAUNCH_FIRST_MODES, OFF, OWN_CRUISE_MODES, RADAR_UP_FRAMES, REJOIN,
                                          REJOIN_MAX_TORQUE, REJOIN_MIN_ACCEL, REJOIN_MIN_SPEED, RETURN_PAIR, SILENCING_MODES,
                                          STANDBY_HOLD, STOP_BITS_KEPT, STOP_BITS_RADAR_ON, AutoResume, Engagement, HoldSilence, RaceFrames,
                                          Rejoin, crz_info_standby, standby_counter)
from opendbc.car.mazda.radar_shadow import RadarShadow, crz_info_radar_stop
from opendbc.car.mazda.radar_takeover import RADAR_UDS_ADDR, RadarState, RadarTakeover
from opendbc.car.mazda.stop_interleave import StopInterleave
from opendbc.car.mazda.values import CarControllerParams, Buttons

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# openpilot longitudinal
# when a cancel makes openpilot disengage, the car's own response to that cancel is still 60 to 90 ms away
CANCEL_DELAY_FRAMES = 20
# A headless cruise: the PCM's cruise engaged with nobody commanding it, the radar's frames in standby and none of
# openpilot's behind them. The PCM doesn't end it for that: on route a9 (seg 2 +8.2) openpilot disengaged 3 s after
# the radar's return, its frames stopped, and with ACCEL_REQUEST at its standby 4.0 the PCM took the car from 2 to
# 32 km/h in 11 s, no gas, until the driver braked 14 s on. CANCEL ends it, HEADLESS_FRAMES after it began and every
# HEADLESS_PERIOD until the PCM's cruise is off: the PCM answers a CANCEL in 60 to 90 ms, and one landing after the
# cruise ended turns main off. HEURISTIC: HEADLESS_FRAMES is twice the 1 to 5 frames the radar's or openpilot's
# first engaged frame follows the PCM's cruise by at a SET (routes a4 to a9)
HEADLESS_FRAMES = 10
HEADLESS_PERIOD = 20
LEAD_SEEN_BEFORE_SHOW = 0.5   # s
LEAD_LOST_BEFORE_CLEAR = 1.0  # s
RADAR_BUSES = (0, 2)      # the panda doesn't forward what it sends: the body reads bus 0, the camera bus 2
QUIET_FRAMES = 3          # control frames without one of the radar's 50 Hz CRZ_INFO: it stopped talking

LEAD_STANDSTILL_LEVEL = 3  # RADAR_LEAD_RELATIVE_DISTANCE behind a stopped lead, as stock
LEAD_NO_LEVEL = 2          # a lead without a level given

HasLead = tuple[bool, int | None]  # (RADAR_HAS_LEAD as sent, frame since which leadVisible has said otherwise)


def trail_lead(has_lead: HasLead, lead_visible: bool, frame: int) -> HasLead:
  """RADAR_HAS_LEAD for the frame given. The model's lead comes and goes from one frame to the next, so a
  change is only passed on to the cluster after leadVisible has disagreed with what is sent, without a break,
  for LEAD_SEEN_BEFORE_SHOW (a new lead) or LEAD_LOST_BEFORE_CLEAR (a lost one)"""
  sent, disagree_from = has_lead
  if lead_visible == sent:
    return sent, None
  if disagree_from is None:
    disagree_from = frame
  wait = round((LEAD_LOST_BEFORE_CLEAR if sent else LEAD_SEEN_BEFORE_SHOW) / DT_CTRL)
  if frame - disagree_from + 1 >= wait:  # this frame included
    return lead_visible, None
  return sent, disagree_from


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.brake_counter = 0

    # openpilot longitudinal. Set from outside opendbc, read every frame:
    # moving_takeover_max_kph: developer only, also silence the radar while driving in D below this speed (km/h). 0 is off
    # radar_release_requested: give the radar back to stock and keep it there while set, e.g. before shutdown
    # lead_distance_level: how far the lead is for the cluster, RADAR_LEAD_RELATIVE_DISTANCE 1 (farthest) to 5 (nearest),
    # None when unknown
    # radar_probe_enabled: developer only, probe the PCM's counter rule while the driver's MRCC drives (radar_probe.py)
    # radar_shadow_enabled: openpilot's acceleration while the radar stays alive and the driver's MRCC is engaged, as a
    #   copy behind each of the radar's CRZ_INFO frames (radar_shadow.py). The probe, when on, has the bus instead
    # aeb_replay_enabled: developer only, a CANCEL press replays the radar's candidate AEB pulse while openpilot owns
    #   its msgs and nothing is engaged (aeb_replay.py)
    # crz_ctrl_replay_request: developer only, with aeb_replay_enabled: (sequence, index) of a CRZ_CTRL combination to
    #   play, a new sequence per tap (aeb_replay.CRZ_CTRL_COMBOS). None for none
    # cancel_moving_enabled: developer only, CANCEL plays the next lane departure warning combination on CAM_LANEINFO
    #   (aeb_replay.MOVING_COMBOS) at any speed while openpilot isn't engaged, and the AEB replay is off
    # stop_interleave_variant: developer only, with the radar silenced, a second CRZ_INFO between openpilot's own while
    #   it holds a stop, as the radar's frames are in stock+OP (stop_interleave.py). 0 is off
    # race_test_mode: developer only, while the radar is kept stock: 1 openpilot's own engaged CRZ_INFO behind each
    #   of the radar's frames, 2 that and the radar silenced for the holds openpilot makes, 3 that with the launch on
    #   the plan's first frame and a quicker release, 4 that with the launch before the radar's return, 5 that with
    #   the stop bits kept on a hold the body has latched, 6 as 1 with those kept and the launch on the plan's first
    #   frame, the radar never silenced, 7 as 4 with openpilot's CRZ_CTRL and standby frames behind a radar in standby,
    #   8 as 7 with the cruise ended and resumed once so the restarted radar's MRCC joins (radar_race.py). 0 is off
    self.moving_takeover_max_kph = 0.
    self.radar_release_requested = False
    self.lead_distance_level: int | None = None
    self.radar_probe_enabled = False
    self.radar_shadow_enabled = False
    self.aeb_replay_enabled = False
    self.crz_ctrl_replay_request: tuple[int, int] | None = None
    self.cancel_moving_enabled = False
    self.stop_interleave_variant = 0
    self.race_test_mode = OFF

    self.radar: RadarTakeover | None = None  # the car state's, observed there and stepped here
    self.long_control = LongControl()
    self.accel = 0.
    self.cancel_frames = 0
    self.has_lead: HasLead = (False, None)
    self.lead_distance = 0
    self.radar_msg_frames = 0
    self.crz_info_counter = 0
    self.radar_counter = 0
    self.probe = RadarProbe()
    self.shadow = RadarShadow()
    self.aeb_replay = AebReplay()
    self.crz_ctrl_replay = CrzCtrlReplay()
    self.cancel_prev = False
    self.moving_index = 0  # the next of MOVING_COMBOS
    self.stop_interleave = StopInterleave()
    self.race = RaceFrames()
    self.race_engagement = Engagement()
    self.hold_silence = HoldSilence()
    self.auto_resume = AutoResume()
    self.rejoin = Rejoin()
    self.split = Split()
    self.window_frames = WINDOW_GAP_FRAMES  # control frames since a split or a rejoin last began
    self.was_racing = False  # openpilot's frames ran behind the radar's on the last frame
    self.radar_engaged = False  # the radar's MRCC, as of its last frame
    self.headless_frames = 0  # control frames of a headless cruise
    self.radar_standby = False
    self.own_cruise_shown = False  # OWN_CRUISE_MODES: the cruise with the radar in standby or silenced, for the cluster
    self.resume_frames = 0
    self.camera_fault_popup = mazdacan.CameraFaultPopup()

  @property
  def radar_released(self) -> bool:
    # nothing to release without openpilot longitudinal
    return self.radar is None or self.radar.release_confirmed

  @property
  def radar_release_timed_out(self) -> bool:
    return self.radar is not None and self.radar.release_timed_out

  @property
  def aeb_replay_index(self) -> int:
    return self.aeb_replay.test_idx

  def update(self, CC, CS, now_nanos):
    can_sends = []

    apply_torque = 0

    if CC.latActive:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * CarControllerParams.STEER_MAX))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                      CS.out.steeringTorque, CarControllerParams)
      # developer only (radar_race.py, REJOIN): the panda allows no torque while the PCM's cruise is off
      if (self.rejoin.active or self.split.active) and not CS.radar.obs.stock_cruise_engaged:
        apply_torque = 0

    if self.CP.openpilotLongitudinalControl:
      self.radar = CS.radar
      if self.headless_frames >= HEADLESS_FRAMES:
        if (self.headless_frames - HEADLESS_FRAMES) % HEADLESS_PERIOD == 0:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      elif CC.cruiseControl.cancel:
        # until the radar is first silenced, any engagement is the driver's own MRCC: leave it alone.
        # Then wait out the car's own answer to what made openpilot cancel, a CANCEL landing after cruise
        # already ended turns main off
        self.cancel_frames += 1
        delay_done = self.cancel_frames >= CANCEL_DELAY_FRAMES and (self.cancel_frames - CANCEL_DELAY_FRAMES) % 10 == 0
        if self.radar.silenced_once and delay_done:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      else:
        # never RES: the radar's own resume is in CRZ_INFO
        self.cancel_frames = 0
        # a takeover asked for while moving: end the radar's own MRCC, so the driver needn't cancel it first
        if self.radar.stock_cruise_in_the_way(self.radar_release_requested, self.moving_takeover_max_kph) and self.frame % 10 == 0:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
        # and a hand-back asked for while openpilot is engaged: end openpilot's cruise before the radar is released
        elif self.handback_waits_on_cruise(CS) and self.frame % 10 == 0:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
        # developer only (radar_race.py): RES for the restarted radar, the cruise engaged is openpilot's already
        elif self.resume_frames and self.frame % 5 == 0:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))
    elif CC.cruiseControl.cancel:
      # If brake is pressed, let us wait >70ms before trying to disable crz to avoid
      # a race condition with the stock system, where the second cancel from openpilot
      # will disable the crz 'main on'. crz ctrl msg runs at 50hz. 70ms allows us to
      # read 3 messages and most likely sync state before we attempt cancel.
      self.brake_counter = self.brake_counter + 1
      if self.frame % 10 == 0 and not (CS.out.brakePressed and self.brake_counter < 7):
        # Cancel Stock ACC if it's enabled while OP is disengaged
        # Send at a rate of 10hz until we sync with stock ACC state
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    else:
      self.brake_counter = 0
      if CC.cruiseControl.resume and self.frame % 5 == 0:
        # Mazda Stop and Go requires a RES button (or gas) press if the car stops more than 3 seconds
        # Send Resume button when planner wants car to move
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

    self.apply_torque_last = apply_torque

    steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired
    # TODO: find a way to silence audible warnings so we can add more hud alerts
    steer_required = steer_required and CS.lkas_allowed_speed

    # send HUD alerts
    if self.frame % 50 == 0:
      ldw = CC.hudControl.visualAlert == VisualAlert.ldw
      addr, dat, bus = mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required, self.own_cruise_shown)
      can_sends.append((addr, self.crz_ctrl_replay.cam_laneinfo(dat), bus))  # developer only, off by default

    # the camera's CAM_TSR_OBJECT, a frame of openpilot's for each of the camera's
    for cam_msg in CS.cam_tsr_objects:
      can_sends.append(mazdacan.create_tsr_object(self.packer, cam_msg))

    # send steering command
    can_sends.append(mazdacan.create_steering_control(self.packer, self.CP, self.frame, apply_torque, CS.cam_lkas,
                                                      ldw_vibration=self.crz_ctrl_replay.lkas_ldw))  # developer only

    if self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.update_longitudinal(CC, CS, steer_required))

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = apply_torque / CarControllerParams.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.CP.openpilotLongitudinalControl:
      new_actuators.accel = self.accel

    self.frame += 1
    return new_actuators, can_sends

  def handback_waits_on_cruise(self, CS) -> bool:
    # the radar returns only once the cruise openpilot drives on it has ended: released under it, the body would see
    # the radar's standby frames while ACC_ACTIVE is still set
    # developer only (radar_race.py): not while the radar is silenced for a hold, that cruise goes on under it
    return (self.radar_release_requested and self.radar.owned and CS.out.cruiseState.enabled and
            not self.hold_silence.active)

  def update_longitudinal(self, CC, CS, steer_required: bool):
    can_sends = []
    stock = CS.stock_crz_info
    # developer only (radar_race.py): openpilot's own engaged frames behind the radar's, only while the radar is kept
    # stock. They end with the brake, CANCEL or the radar's own cruise, until the next SET or RES, and none goes out
    # while the stock system brakes for a collision
    race_mode = self.race_test_mode if self.radar_release_requested and not self.radar_probe_enabled else OFF
    radar_starting = race_mode in OWN_CRUISE_MODES and self.hold_silence.radar_up < RADAR_UP_FRAMES  # as of the last frame
    # STANDBY_HOLD, the split: the radar's MRCC is ended on the way into a stop, the cruise goes on as openpilot's
    if stock is not None:
      self.radar_standby = crz_info_standby(stock)  # as of the radar's last frame
      self.radar_engaged = crz_info_plain(stock) and crz_info_engaged(stock)
    self.window_frames = min(self.window_frames + 1, WINDOW_GAP_FRAMES)
    window_free = self.window_frames >= WINDOW_GAP_FRAMES and not self.rejoin.active and not self.split.active
    split_ready = (self.was_racing and self.race.settled and self.radar_engaged and window_free and not CS.out.standstill and
                   CS.out.vEgo < EARLY_SILENCE_SPEED and CC.actuators.accel < EARLY_SILENCE_ACCEL and CC.longActive and
                   not CS.out.gasPressed and not CS.stock_aeb)
    split_cancel, split_press = self.split.update(race_mode == STANDBY_HOLD and CC.enabled and not CS.out.brakePressed and
                                                  not CS.cancel_button, split_ready, CS.out.vEgo >= EARLY_RETURN_SPEED,
                                                  self.radar.obs.stock_cruise_engaged)
    if split_cancel:
      self.window_frames = 0
      can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    elif split_press and self.split.frames % 5 == 0:
      can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))
    radar_starting = radar_starting or self.split.active  # its MRCC ending there isn't openpilot's cruise ending
    race_on = self.race_engagement.update(race_mode != OFF, CS.out.cruiseState.enabled, CC.enabled, CS.out.brakePressed,
                                          CS.cancel_button, stock, self.radar.alive, radar_starting) and not CS.stock_aeb
    # ended with the radar silenced for a hold: openpilot's own frames there are standby ones at once, whatever the
    # PCM's cruise does
    race_ended = race_mode != OFF and self.race_engagement.ended
    silencing = race_mode in SILENCING_MODES
    first_frame = race_mode in FIRST_FRAME_MODES
    self.long_control.launch_intent_count = self.hold_silence.launch_intent_count = 1 if first_frame else LAUNCH_INTENT_COUNT
    self.hold_silence.launch_first = race_mode in LAUNCH_FIRST_MODES
    self.hold_silence.early = race_mode in OWN_CRUISE_MODES
    self.hold_silence.keep_standby = race_mode == STANDBY_HOLD
    self.radar.fast_release = first_frame
    self.hold_silence.update(silencing and race_on, CS.out.standstill, self.long_control.holding,
                             stock is not None and crz_info_radar_stop(stock), self.radar.alive,
                             self.radar.state == RadarState.STOCK, self.race.settled, CC.actuators.accel, CS.out.gasPressed,
                             CS.out.vEgo, self.radar_standby or self.split.active)
    hold = self.hold_silence
    # STOP_BITS_KEPT: only at the stop the radar is silenced for, at any other its frames, without stop bits, go
    # between openpilot's. STOP_BITS_RADAR_ON: at every stop, that is its test
    self.long_control.keep_stop_bits = race_on and (race_mode == STOP_BITS_RADAR_ON or (race_mode == STOP_BITS_KEPT and hold.want_silence))
    self.radar.allow_engaged = hold.active  # the car state reads it too
    self.radar.allow_rolling = hold.active and hold.early
    release = self.radar_release_requested and not self.handback_waits_on_cruise(CS)
    actions = self.radar.step(release and not hold.want_silence, self.moving_takeover_max_kph)
    if actions.uds is not None:
      can_sends.append((RADAR_UDS_ADDR, actions.uds, 0))

    # silenced for a hold, openpilot's frames start with the radar's first missing one, not with ownership
    radar_quiet = hold.active and self.radar.frames_since_stock >= QUIET_FRAMES
    frames_on = actions.frames_on or radar_quiet
    racing = race_on and not frames_on
    # developer only (radar_race.py, REJOIN): the race stops until the PCM's cruise has ended and RES began it again
    rejoin_ready = (window_free and self.race.settled and crz_info_standby(stock) and hold.radar_up >= RADAR_UP_FRAMES and not hold.active and
                    CS.out.vEgo >= REJOIN_MIN_SPEED and CC.longActive and CC.actuators.accel >= REJOIN_MIN_ACCEL and
                    CC.actuators.longControlState != LongCtrlState.stopping and not CS.out.gasPressed and
                    abs(self.apply_torque_last) <= REJOIN_MAX_TORQUE * CarControllerParams.STEER_MAX)
    was_rejoining = self.rejoin.active
    rejoin_press = self.rejoin.update(race_mode in (REJOIN, STANDBY_HOLD) and racing and CC.enabled and not CS.out.brakePressed and
                                      not CS.cancel_button, rejoin_ready, self.radar.alive, self.radar.obs.stock_cruise_engaged, stock)
    if self.rejoin.active and not was_rejoining:
      self.window_frames = 0
    self.radar.bridge_cruise = self.rejoin.active or self.split.active  # the car state reads it
    racing = racing and not self.rejoin.active and not self.split.active
    self.was_racing = racing

    # nobody commands the PCM's cruise: the radar is in standby and openpilot sends nothing behind it
    if (self.radar.obs.stock_cruise_engaged and self.radar.alive and not racing and not frames_on and
        (stock is None or crz_info_standby(stock))):
      self.headless_frames += 1
    else:
      self.headless_frames = 0

    engaged = CC.enabled and not race_ended and (self.radar.owned or racing or (hold.active and race_on))
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    # the launch waits for the radar: until it is back the plan can't ask to go. Not in LAUNCH_FIRST_MODES, the radar
    # returns once the car rolls
    wait = hold.active and race_mode not in LAUNCH_FIRST_MODES
    plan = min(CC.actuators.accel, 0.) if wait else CC.actuators.accel
    cmd = self.long_control.update(engaged, CC.longActive, plan, stopping, CS.out.standstill,
                                   CS.out.gasPressed, CS.body_hold, CS.out.vEgo)
    self.accel = cmd.accel

    # whether openpilot is engaged or not, the lead icon on the cluster comes from the CRZ_CTRL sent below
    self.has_lead = trail_lead(self.has_lead, CC.hudControl.leadVisible, self.frame)
    if not self.has_lead[0]:
      self.lead_distance = 0
    elif CS.out.standstill:
      self.lead_distance = LEAD_STANDSTILL_LEVEL
    elif self.lead_distance_level is None:
      self.lead_distance = LEAD_NO_LEVEL
    else:
      self.lead_distance = min(max(self.lead_distance_level, 1), 5)

    # developer only: never in stock+OP, only with the radar silenced and openpilot sending its standby frames
    replay_allowed = (actions.frames_on and not CC.enabled and not CS.out.cruiseState.enabled and
                      CS.out.vEgo <= REPLAY_MAX_SPEED and not CS.out.gasPressed)
    # with CANCEL playing the lane departure combinations, never the AEB replay
    moving = self.cancel_moving_enabled
    self.aeb_replay.update(self.aeb_replay_enabled and not moving, replay_allowed, CS.cancel_button)

    # CAM_LANEINFO goes out whoever has the radar's msgs: its combinations tapped parked with the radar alive too, and
    # CANCEL's while moving with openpilot not engaged (the driver on the gas, without cruise). A tap is never allowed
    # moving: only CANCEL plays then
    cam_allowed = (not CC.enabled and self.aeb_replay_enabled and CS.out.vEgo <= REPLAY_MAX_SPEED and
                   not CS.out.gasPressed)
    moving_allowed = moving and not CC.enabled
    self.crz_ctrl_replay.update(self.crz_ctrl_replay_request,
                                self.aeb_replay_enabled and replay_allowed and not self.aeb_replay.active, cam_allowed,
                                moving_allowed)
    cancel_pressed = CS.cancel_button and not self.cancel_prev
    self.cancel_prev = CS.cancel_button
    if cancel_pressed and moving_allowed and not self.crz_ctrl_replay.active:
      self.crz_ctrl_replay.play(MOVING_COMBOS[self.moving_index], moving=True)
      self.moving_index = (self.moving_index + 1) % len(MOVING_COMBOS)
    if self.frame % 2 == 0:
      self.crz_ctrl_replay.next_cycle()

    if not frames_on:
      self.radar_msg_frames = 0
      counters = self.race.update(stock, self.radar.obs.stock_frames) if racing else []
      if not racing:
        self.race.reset()
      if counters:
        # on bus 0 for the PCM and the body, the camera keeps the radar's own
        self.race.arbitrate(stock)
        accel = self.race.limit(cmd.accel)
        for counter in counters:
          addr, dat, _ = mazdacan.create_crz_info(self.packer, 0, counter, True, CS.main_on, False, accel,
                                                  cmd.stopping, cmd.resume_unlatching)
          can_sends.append((addr, dat, 0))
        self.crz_info_counter = (counters[-1] + 1) % 16  # of openpilot's next own frame, should the radar go quiet
        # OWN_CRUISE: the radar in standby says the cruise is off, and a CRZ_CTRL of openpilot's behind it only makes
        # the cluster flicker (routes a4, a5). The orange steering wheel instead, in CAM_LANEINFO
        self.own_cruise_shown = race_mode in OWN_CRUISE_MODES and crz_info_standby(stock)
      elif stock is not None or not racing:
        self.own_cruise_shown = False
      # OWN_CRUISE: nothing engaged and the radar takes no SET: openpilot's standby frame, which does, behind it. Not
      # while a cruise openpilot left goes on, the radar's standby frames are to end that
      standby = None
      idle = not race_on and not race_ended and not CC.enabled
      if (race_mode in OWN_CRUISE_MODES and (idle or self.rejoin.standby or self.split.standby) and self.radar.alive and
          CS.main_on and not CS.out.brakePressed and not CS.stock_aeb):
        standby = standby_counter(stock)
      if standby is not None:
        addr, dat, _ = mazdacan.create_crz_info(self.packer, 0, standby, False, CS.main_on, False, 0., False, False)
        can_sends.append((addr, dat, 0))
        self.crz_info_counter = (standby + 1) % 16
      if racing:
        self.accel = self.race.limit(cmd.accel)
      resume = self.auto_resume.update(silencing and racing and self.race.settled and
                                       not CS.out.standstill, stock)
      self.resume_frames = self.resume_frames + 1 if (resume or rejoin_press) else 0
      # the radar drives, with its own MRCC engaged and no pedal pressed
      stock_drives = (self.radar.state == RadarState.STOCK and self.radar.stock_cruise_engaged and CC.enabled and
                      not CS.out.brakePressed and not CS.out.gasPressed)
      # openpilot's acceleration behind each of the radar's frames, on bus 0 for the PCM. Anything missing and no
      # copy goes out: the radar's own next frame is taken again. None either while the stock system brakes for a
      # collision (CS.stock_aeb), as the Tesla and Honda safety modes send no longitudinal command of openpilot's
      # during stock AEB: the radar's frames are then the only ones, for as long as the event lasts
      self.shadow.observe(CS.crz_events_accel_request, CS.out.standstill)
      shadow = self.shadow.update(self.radar_shadow_enabled and not self.radar_probe_enabled and race_mode == OFF,
                                  stock_drives and CC.longActive and not CS.stock_aeb,
                                  CS.stock_crz_info, CC.actuators.accel, CS.out.vEgo, CS.out.standstill, CS.body_hold,
                                  a_ego=CS.out.aEgo, gas_pressed=CS.out.gasPressed, stopping=stopping)
      if shadow is not None:
        can_sends.append((CRZ_INFO_ADDR, shadow, 0))
      if self.shadow.active:
        self.accel = self.shadow.accel
      # developer only: if asked, a copy of its frame with another counter now and then
      allowed = stock_drives and CS.out.vEgo > PROBE_MIN_SPEED
      probe = self.probe.update(self.radar_probe_enabled, allowed, CS.stock_crz_info, self.frame)
      if probe is not None:
        can_sends.append((CRZ_INFO_ADDR, probe, 0))
      return can_sends

    self.shadow.stop()  # openpilot sends the radar's msgs itself: nothing to copy
    # OWN_CRUISE: the orange wheel through the silenced hold too. The camera drops it standing (route a6: gone under
    # 1.1 km/h at each of three stops, back 3.5 to 4.2 s after the launch), so it went out for the hold
    self.own_cruise_shown = race_mode in OWN_CRUISE_MODES and engaged
    self.race.reset()
    self.auto_resume.reset()
    self.resume_frames = 0

    # developer only: while openpilot holds a stop, the radar's frames of stock+OP between its own
    interleave = self.stop_interleave.update(self.stop_interleave_variant, engaged and cmd.stopping, CS.out.standstill)
    if self.radar_msg_frames % 2 == 1:
      can_sends.extend((CRZ_INFO_ADDR, dat, bus) for bus, dat in interleave.items())

    # in the radar's place, from the frame openpilot takes over: CRZ_INFO and CRZ_CTRL at 50 Hz, the rest at 10 Hz
    if self.radar_msg_frames % 2 == 0:
      cam_laneinfo = self.camera_fault_popup.update(CS.cam_laneinfo)
      for bus in RADAR_BUSES:
        # developer only (radar_race.py): with the radar on its way back, the pair that makes its first frame a repeat
        pair = hold.returning and bus == 0
        for counter in (RETURN_PAIR if pair else (self.crz_info_counter,)):
          addr, dat, _ = mazdacan.create_crz_info(self.packer, bus, counter, engaged, CS.main_on,
                                                  CS.out.brakePressed, cmd.accel, cmd.stopping, cmd.resume_unlatching)
          dat = self.aeb_replay.crz_info(dat)
          self.stop_interleave.sent(bus, dat)
          can_sends.append((addr, dat, bus))
        addr, dat, _ = mazdacan.create_crz_ctrl(self.packer, bus, engaged, CS.main_on, cmd.body_holding,
                                                CC.hudControl.leadDistanceBars, self.lead_distance, cam_laneinfo,
                                                steer_required, CS.sbs_off)
        can_sends.append((addr, self.crz_ctrl_replay.crz_ctrl(self.aeb_replay.crz_ctrl(dat)), bus))
      self.crz_info_counter = (self.crz_info_counter + 1) % 16
      self.aeb_replay.next_cycle()
    if self.radar_msg_frames % 10 == 0:
      for bus in RADAR_BUSES:
        can_sends.extend(self.aeb_replay.radar_msgs(mazdacan.create_radar_msgs(bus, self.radar_counter), self.radar_counter))
      self.radar_counter = (self.radar_counter + 1) % 16
      self.aeb_replay.next_row()
    self.radar_msg_frames += 1
    return can_sends

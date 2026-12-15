from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, Bus, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.longcontrol import LongControl
from opendbc.car.mazda.acceptance_probe import AcceptanceProbe
from opendbc.car.mazda.radar_probe import CRZ_INFO_ADDR, PROBE_MIN_SPEED, RadarProbe
from opendbc.car.mazda.radar_shadow import RadarShadow
from opendbc.car.mazda.radar_takeover import RADAR_UDS_ADDR, RadarState, RadarTakeover
from opendbc.car.mazda.values import CarControllerParams, Buttons

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# openpilot longitudinal
# when a cancel makes openpilot disengage, the car's own response to that cancel is still 60 to 90 ms away
CANCEL_DELAY_FRAMES = 20
LEAD_SEEN_BEFORE_SHOW = 0.5   # s
LEAD_LOST_BEFORE_CLEAR = 1.0  # s
RADAR_BUSES = (0, 2)      # the panda doesn't forward what it sends: the body reads bus 0, the camera bus 2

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
    # acceptance_probe_enabled: developer only, validate the PCM's counter/checksum while openpilot owns the radar and
    #   the car is stopped, on bus 0 only (acceptance_probe.py); scored offline with mazda_acceptance_scan.py
    self.moving_takeover_max_kph = 0.
    self.radar_release_requested = False
    self.lead_distance_level: int | None = None
    self.radar_probe_enabled = False
    self.radar_shadow_enabled = False
    self.acceptance_probe_enabled = False

    self.radar: RadarTakeover | None = None  # the car state's, observed there and stepped here
    self.long_control = LongControl()
    self.accel = 0.
    self.cancel_frames = 0
    self.has_lead: HasLead = (False, None)
    self.lead_distance = 0
    self.radar_msg_frames = 0
    self.crz_info_counter = 0  # bus 2 (the camera), and bus 0 too unless the acceptance probe has run
    self.bus0_counter = 0      # bus 0 (the PCM), continued across the acceptance probe
    self.radar_counter = 0
    self.probe = RadarProbe()
    self.shadow = RadarShadow()
    self.acceptance = AcceptanceProbe()
    self.acceptance_injecting = False  # the acceptance probe owns the bus-0 CRZ_INFO this frame (for the UI)

  @property
  def radar_released(self) -> bool:
    # nothing to release without openpilot longitudinal
    return self.radar is None or self.radar.release_confirmed

  @property
  def radar_release_timed_out(self) -> bool:
    return self.radar is not None and self.radar.release_timed_out

  def update(self, CC, CS, now_nanos):
    can_sends = []

    apply_torque = 0

    if CC.latActive:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * CarControllerParams.STEER_MAX))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                      CS.out.steeringTorque, CarControllerParams)

    if self.CP.openpilotLongitudinalControl:
      self.radar = CS.radar
      if CC.cruiseControl.cancel:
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
      can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required))

    # send steering command
    can_sends.append(mazdacan.create_steering_control(self.packer, self.CP,
                                                      self.frame, apply_torque, CS.cam_lkas))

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
    return self.radar_release_requested and self.radar.owned and CS.out.cruiseState.enabled

  def update_longitudinal(self, CC, CS, steer_required: bool):
    can_sends = []
    actions = self.radar.step(self.radar_release_requested and not self.handback_waits_on_cruise(CS), self.moving_takeover_max_kph)
    if actions.uds is not None:
      can_sends.append((RADAR_UDS_ADDR, actions.uds, 0))

    engaged = CC.enabled and self.radar.owned
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    cmd = self.long_control.update(engaged, CC.longActive, CC.actuators.accel, stopping, CS.out.standstill,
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

    if not actions.frames_on:
      self.radar_msg_frames = 0
      self.acceptance_injecting = False
      self.acceptance.update(self.acceptance_probe_enabled, False, self.frame)  # ownership lost: cut a burst short
      # the radar drives, with its own MRCC engaged and no pedal pressed
      stock_drives = (self.radar.state == RadarState.STOCK and self.radar.stock_cruise_engaged and CC.enabled and
                      not CS.out.brakePressed and not CS.out.gasPressed)
      # openpilot's acceleration behind each of the radar's frames, on bus 0 for the PCM. Anything missing and no
      # copy goes out: the radar's own next frame is taken again
      self.shadow.observe(CS.crz_events_accel_request, CS.out.standstill)
      shadow = self.shadow.update(self.radar_shadow_enabled and not self.radar_probe_enabled, stock_drives and CC.longActive,
                                  CS.stock_crz_info, CC.actuators.accel, CS.out.vEgo, CS.out.standstill)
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

    # developer only: while it runs, the acceptance probe (acceptance_probe.py) owns bus 0's CRZ_INFO every control frame,
    # 0, 1 or 2 frames at a time, and judges each test live from the PCM's ACCEL_REQUEST for the onroad light. Only at a
    # dead stop with the gas up: pressing gas ends it, holding the brake doesn't. Bus 2 (the camera) keeps its frame
    self.acceptance.observe(CS.crz_events_accel_request)
    probe_allowed = engaged and CS.out.standstill and not CS.out.gasPressed
    probe_frames = self.acceptance.update(self.acceptance_probe_enabled, probe_allowed, self.frame, self.bus0_counter)
    self.acceptance_injecting = probe_frames is not None
    for f in probe_frames or ():
      # force the stop hold (STOPPING on, no RESUME_UNLATCHING): the engaged frame holds the car at 0 and the set-speed
      # pull can't launch it while the probe owns the bus
      addr, dat, _ = mazdacan.create_crz_info(self.packer, 0, f.counter, engaged, CS.main_on, CS.out.brakePressed,
                                               f.accel, True, False)
      if f.break_checksum:
        dat = dat[:7] + bytes([dat[7] ^ 0x01])
      can_sends.append((addr, dat, 0))
      self.bus0_counter = (f.counter + 1) % 16  # bus 0 picks up from here when the probe hands back: no jump

    # in the radar's place, from the frame openpilot takes over: CRZ_INFO and CRZ_CTRL at 50 Hz, the rest at 10 Hz
    if self.radar_msg_frames % 2 == 0:
      for bus in RADAR_BUSES:
        if bus == 2 or probe_frames is None:
          counter = self.bus0_counter if bus == 0 else self.crz_info_counter
          can_sends.append(mazdacan.create_crz_info(self.packer, bus, counter, engaged, CS.main_on,
                                                    CS.out.brakePressed, cmd.accel, cmd.stopping, cmd.resume_unlatching))
          if bus == 0:
            self.bus0_counter = (self.bus0_counter + 1) % 16
        can_sends.append(mazdacan.create_crz_ctrl(self.packer, bus, engaged, CS.main_on, cmd.body_holding,
                                                  CC.hudControl.leadDistanceBars, self.lead_distance, CS.cam_high_beam,
                                                  steer_required))
      self.crz_info_counter = (self.crz_info_counter + 1) % 16
    if self.radar_msg_frames % 10 == 0:
      for bus in RADAR_BUSES:
        can_sends.extend(mazdacan.create_radar_msgs(bus, self.radar_counter))
      self.radar_counter = (self.radar_counter + 1) % 16
    self.radar_msg_frames += 1
    return can_sends

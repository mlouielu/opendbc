#ifndef SAFETY_MODES_MAZDA_H
#define SAFETY_MODES_MAZDA_H

#include "opendbc/safety/declarations.h"

// CAN msgs we care about
#define MAZDA_LKAS          0x243U
#define MAZDA_LKAS_HUD      0x440U
#define MAZDA_CRZ_CTRL      0x21cU
#define MAZDA_CRZ_BTNS      0x09dU
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
#define MAZDA_PEDALS        0x165U
#define MAZDA_TSR           0x21DU

// openpilot longitudinal only. ISO 14229 requests to the radar, physically addressed
#define MAZDA_RADAR_DIAG_PHYS_REQ 0x764U

// openpilot longitudinal only. Frames openpilot transmits while the radar is silenced: cruise first,
// then the six track slots (counted from the base, which is never sent) and the fixed 10 Hz frame
#define MAZDA_CRZ_INFO            0x21bU
#define MAZDA_RADAR_SLOT_BASE     0x360U
#define MAZDA_RADAR_SLOT_A        0x361U
#define MAZDA_RADAR_SLOT_B        0x362U
#define MAZDA_RADAR_SLOT_C        0x363U
#define MAZDA_RADAR_SLOT_D        0x364U
#define MAZDA_RADAR_SLOT_E        0x365U
#define MAZDA_RADAR_SLOT_F        0x366U
#define MAZDA_RADAR_FIXED         0x499U

// CAN bus numbers
#define MAZDA_MAIN 0

// an ACC_ACTIVE rising edge engages within this many CRZ_BTNS msgs (1 s) of a SET+, SET- or RES press
#define MAZDA_ENABLE_BUTTON_WINDOW 10U

// openpilot longitudinal, developer only (car/mazda/radar_race.py, REJOIN): the one case where openpilot engages the
// cruise itself. A cruise that was openpilot's and ended with neither the brake nor CANCEL may be engaged again by
// openpilot's RES within this many PEDALS msgs (1.2 s, they come at 100 Hz), so the restarted radar's MRCC joins it.
// The PCM still decides whether it takes that RES, as it does the driver's. Not again for MAZDA_REJOIN_LOCKOUT msgs (10 s) from one window's
// start to the next, so a cruise the PCM keeps ending isn't kept alive.
// HEURISTIC: both counts are chosen, not derived
#define MAZDA_REJOIN_WINDOW  120U
#define MAZDA_REJOIN_LOCKOUT 1000U

static uint8_t mazda_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0U;
  if (msg->addr == MAZDA_CRZ_BTNS) {
    cnt = (msg->data[3] >> 2U) & 0xFU;
  }
  if (msg->addr == MAZDA_STEER_TORQUE) {
    cnt = (msg->data[7] >> 3U) & 0xFU;
  }
  return cnt;
}

static uint32_t mazda_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[7];
}

static uint32_t mazda_compute_checksum(const CANPacket_t *msg) {
  // ENGINE_DATA: 0x93 minus the bytes of RPM (13 bits), SPEED and PEDAL_GAS (10 bits)
  uint32_t rpm = GET_BYTES_BE(msg, 0, 2) >> 3U;
  uint32_t speed = GET_BYTES_BE(msg, 2, 2);
  uint32_t gas = ((uint32_t)msg->data[4] << 2U) | ((uint32_t)msg->data[5] >> 6U);
  uint32_t sum = (rpm >> 8U) + (rpm & 0xFFU) + (speed >> 8U) + (speed & 0xFFU) + (gas >> 8U) + (gas & 0xFFU);
  return (0x93U - sum) & 0xFFU;
}

static bool mazda_get_quality_flag_valid(const CANPacket_t *msg) {
  // only PEDALS checks it: each of its two brake switches is sent with an inverted copy
  bool brake_a = GET_BIT(msg, 4U) != GET_BIT(msg, 15U);  // BRAKE_ON, BRAKE_ON_INV
  bool brake_b = GET_BIT(msg, 6U) != GET_BIT(msg, 7U);   // BRAKE_ON_2_INV, BRAKE_ON_2
  return brake_a && brake_b;
}

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
  }

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  if (safety_setup.mazda_longitudinal) {
    // the radar's CRZ_CTRL is replaced by openpilot's, so engagement follows the body's ACC_ACTIVE.
    // The body could answer msgs openpilot fabricates, so a rising edge only engages right after the driver
    // pressed SET+, SET- or RES
    if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
      bool enable_press = GET_BIT(msg, 2U) || GET_BIT(msg, 4U) || GET_BIT(msg, 5U);  // RES, SET_P, SET_M
      if (enable_press) {
        safety.mazda_enable_button_window = MAZDA_ENABLE_BUTTON_WINDOW;
      } else {
        if (safety.mazda_enable_button_window > 0U) {
          safety.mazda_enable_button_window -= 1U;
        }
      }

      // CAN_OFF: disengage at once, and only a new press may engage again
      if (GET_BIT(msg, 0U)) {
        safety.mazda_enable_button_window = 0U;
        safety.mazda_rejoin_window = 0U;
        exit_controls();
      }
    }

    if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
      bool cruise_engaged = GET_BIT(msg, 3U);  // ACC_ACTIVE
      bool brake = GET_BIT(msg, 4U);           // BRAKE_ON
      if (safety.mazda_rejoin_lockout > 0U) {
        safety.mazda_rejoin_lockout -= 1U;
      }
      if (cruise_engaged && !safety.cruise_engaged_prev &&
          ((safety.mazda_enable_button_window > 0U) || (safety.mazda_rejoin_window > 0U))) {
        enter_controls();
      }
      if (cruise_engaged || brake) {
        safety.mazda_rejoin_window = 0U;
      } else if (safety.cruise_engaged_prev && safety.controls_allowed && (safety.mazda_rejoin_lockout == 0U)) {
        // controls still allowed as the cruise ends: neither the brake nor CANCEL ended it
        safety.mazda_rejoin_window = MAZDA_REJOIN_WINDOW;
        safety.mazda_rejoin_lockout = MAZDA_REJOIN_LOCKOUT;
      } else if (safety.mazda_rejoin_window > 0U) {
        safety.mazda_rejoin_window -= 1U;
      } else {
        // nothing to count
      }
      if (!cruise_engaged) {
        exit_controls();
      }
      safety.cruise_engaged_prev = cruise_engaged;
    }
  } else {
    // enter controls on rising edge of ACC, exit controls on ACC off
    if (msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
      bool cruise_engaged = GET_BIT(msg, 3U);
      pcm_cruise_check(cruise_engaged);
    }
  }

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xC0U)) != 0U;  // PEDAL_GAS, 10 bits
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    safety.brake_pressed = GET_BIT(msg, 4U);
  }
}

// CRZ_INFO as the radar sends it while cruise isn't engaged: ACCEL_CMD raw 8190 and only ACC_SET_ALLOWED,
// NEW_SIGNAL_7 and the counter may vary. It has no stop bits, so its checksum is the plain inverted byte sum
static bool mazda_crz_info_standby(const CANPacket_t *msg) {
  uint32_t sum = 0U;
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  bool checksum_valid = msg->data[7] == (0xFFU - (sum & 0xFFU));

  return (GET_BYTES_BE(msg, 0, 4) == 0x01FFE3FFU) && ((msg->data[4] & 0xFBU) == 0xC0U) &&
         ((msg->data[5] & 0x7FU) == 0U) && ((msg->data[6] & 0xF0U) == 0U) && checksum_valid;
}

// ACCEL_CMD raw 8190 is no command, not +4.0 m/s^2 as the field's scaling reads it: the radar sends it in every frame
// while cruise isn't engaged (32,129 of 32,129 in routes 46 and 61 and a logged AEB event) and never while it is (41,618
// frames, -1.09 to +1.91 m/s^2). A frame with it, cruise off, no stop or unlatch bits and a valid checksum asks for no
// acceleration, whatever else it carries: the radar's own AEB pulse in that event had status 0x8D and bits 44 and 53
static bool mazda_crz_info_no_command(const CANPacket_t *msg) {
  uint32_t sum = 0U;
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  bool checksum_valid = msg->data[7] == (0xFFU - (sum & 0xFFU));
  uint32_t accel_raw = ((msg->data[2] & 0x03U) << 11) | ((uint32_t)msg->data[3] << 3) | ((uint32_t)msg->data[4] >> 5);
  bool acc_active = GET_BIT(msg, 33U);
  // STOPPING (byte 5 0x04), STOPPING_2 (byte 6 0x10) and RESUME_UNLATCHING (byte 6 0x40) hold or release the car
  bool stop_bits = ((msg->data[5] & 0x04U) != 0U) || ((msg->data[6] & 0x50U) != 0U);
  return (accel_raw == 8190U) && !acc_active && !stop_bits && checksum_valid;
}

// the radar's static and track msgs with nothing in view. Tracks have a counter in the low nibble of byte 7
static bool mazda_radar_frame_valid(const CANPacket_t *msg) {
  static const uint8_t MAZDA_RADAR_FRAMES[7][8] = {
    {0x00U, 0x08U, 0xC0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},  // 0x499
    {0xFFU, 0xF7U, 0xFEU, 0xFEU, 0x1FU, 0xC0U, 0x00U, 0x80U},  // 0x361
    {0xFFU, 0xF7U, 0xFEU, 0xFEU, 0x1FU, 0xC7U, 0x8CU, 0x80U},  // 0x362
    {0xFFU, 0xF7U, 0xFEU, 0xFEU, 0x1FU, 0xC0U, 0x00U, 0x00U},  // 0x363
    {0xFFU, 0xF7U, 0xFEU, 0xFEU, 0x1FU, 0xC0U, 0x00U, 0x00U},  // 0x364
    {0xFFU, 0xF7U, 0xFEU, 0x7FU, 0xFBU, 0xFFU, 0x3FU, 0xC0U},  // 0x365
    {0xFFU, 0xF7U, 0xFEU, 0x7FU, 0xFBU, 0xFFU, 0x3FU, 0xC0U},  // 0x366
  };

  bool slot = msg->addr != MAZDA_RADAR_FIXED;
  uint32_t row = slot ? (msg->addr - MAZDA_RADAR_SLOT_BASE) : 0U;

  // every bit that differs from the capture lands in stray_bits, apart from a slot's counter nibble.
  // The captured nibble is zero, so the counter can only show up there as a difference
  uint32_t counter_nibble = slot ? 0x0FU : 0x00U;
  uint32_t stray_bits = ((uint32_t)msg->data[7] ^ (uint32_t)MAZDA_RADAR_FRAMES[row][7]) & ~counter_nibble;
  for (int i = 0; i < 7; i++) {
    stray_bits |= (uint32_t)msg->data[i] ^ (uint32_t)MAZDA_RADAR_FRAMES[row][i];
  }
  return stray_bits == 0U;
}

// only tester present and the default and programming session requests, zero padded
static bool mazda_radar_uds_valid(const CANPacket_t *msg) {
  bool tester_present = (msg->data[1] == 0x3EU) && (msg->data[2] == 0x80U);
  bool session = (msg->data[1] == 0x10U) && ((msg->data[2] == 0x01U) || (msg->data[2] == 0x02U));
  bool padding_zero = (msg->data[3] == 0U) && (GET_BYTES_LE(msg, 4, 4) == 0U);
  return (msg->data[0] == 0x02U) && (tester_present || session) && padding_zero;
}

static bool mazda_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits MAZDA_LONG_LIMITS = {
    .max_accel = 2048,   // 2.0 m/s^2, 1/1024 m/s^2 per bit
    .min_accel = -3584,  // -3.5 m/s^2
    .inactive_accel = 0,
  };

  const TorqueSteeringLimits MAZDA_STEERING_LIMITS = {
    .max_torque = 800,
    .max_rate_up = 10,
    .max_rate_down = 25,
    .max_rt_delta = 300,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  bool tx = true;
  // Check if msg is sent on the main BUS
  // steer cmd checks
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);

    if (steer_torque_cmd_checks(desired_torque, true, MAZDA_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // cruise buttons check
  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // allow resume spamming while controls allowed, but
    // only allow cancel while controls not allowed
    bool cancel_cmd = (msg->data[0] == 0x1U);
    // RES alone, in a rejoin window (openpilot longitudinal only: the window never opens without it)
    bool rejoin_cmd = (msg->data[0] == 0x4U) && (safety.mazda_rejoin_window > 0U);
    if (!safety.controls_allowed && !cancel_cmd && !rejoin_cmd) {
      tx = false;
    }
  }

  // the msgs below are only allowed with openpilot longitudinal, on the bus they are listed for.
  // The radar's msgs go to bus 0 and bus 2 alike, the panda doesn't forward what it sends
  if (msg->addr == MAZDA_CRZ_INFO) {
    if (!mazda_crz_info_standby(msg) && !mazda_crz_info_no_command(msg)) {
      uint32_t accel_raw = ((msg->data[2] & 0x03U) << 11) | ((uint32_t)msg->data[3] << 3) | ((uint32_t)msg->data[4] >> 5);
      bool acc_active = GET_BIT(msg, 33U);
      bool violation = longitudinal_accel_checks(from_offset(accel_raw, 4096), MAZDA_LONG_LIMITS);
      violation = violation || (acc_active && !safety.controls_allowed);
      if (violation) {
        tx = false;
      }
    }
  }

  if (msg->addr == MAZDA_CRZ_CTRL) {
    bool crz_active = GET_BIT(msg, 3U);
    if (crz_active && !safety.controls_allowed) {
      tx = false;
    }
  }

  // 0x361 to 0x366, the only whitelisted addrs from 0x360 to 0x367
  bool radar_frame = (msg->addr == MAZDA_RADAR_FIXED) || ((msg->addr & 0xFF8U) == MAZDA_RADAR_SLOT_BASE);
  if (radar_frame && !mazda_radar_frame_valid(msg)) {
    tx = false;
  }

  if ((msg->addr == MAZDA_RADAR_DIAG_PHYS_REQ) && !mazda_radar_uds_valid(msg)) {
    tx = false;
  }

  return tx;
}

// RX checks shared by both configs
#define MAZDA_COMMON_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true},
    {MAZDA_TSR, 0, 8, .check_relay = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true},
  };

  // the radar msgs aren't relay checked: the stock radar talks until openpilot silences it
  // and again when it hands control back, single ownership is up to openpilot
  static const CanMsg MAZDA_LONG_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true},
    {MAZDA_TSR, 0, 8, .check_relay = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true},
    {MAZDA_RADAR_DIAG_PHYS_REQ, 0, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false}, {MAZDA_CRZ_INFO, 2, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false}, {MAZDA_CRZ_CTRL, 2, 8, .check_relay = false},
    {MAZDA_RADAR_SLOT_A, 0, 8, .check_relay = false}, {MAZDA_RADAR_SLOT_A, 2, 8, .check_relay = false},
    {MAZDA_RADAR_SLOT_B, 0, 8, .check_relay = false}, {MAZDA_RADAR_SLOT_B, 2, 8, .check_relay = false},
    {MAZDA_RADAR_SLOT_C, 0, 8, .check_relay = false}, {MAZDA_RADAR_SLOT_C, 2, 8, .check_relay = false},
    {MAZDA_RADAR_SLOT_D, 0, 8, .check_relay = false}, {MAZDA_RADAR_SLOT_D, 2, 8, .check_relay = false},
    {MAZDA_RADAR_SLOT_E, 0, 8, .check_relay = false}, {MAZDA_RADAR_SLOT_E, 2, 8, .check_relay = false},
    {MAZDA_RADAR_SLOT_F, 0, 8, .check_relay = false}, {MAZDA_RADAR_SLOT_F, 2, 8, .check_relay = false},
    {MAZDA_RADAR_FIXED, 0, 8, .check_relay = false}, {MAZDA_RADAR_FIXED, 2, 8, .check_relay = false},
  };

  static const RxCheck mazda_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    MAZDA_COMMON_RX_CHECKS
  };

  // CRZ_CTRL goes quiet once openpilot silences the radar
  static const RxCheck mazda_long_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
  };

#ifdef ALLOW_DEBUG
  const uint16_t MAZDA_PARAM_LONGITUDINAL = 1;
  safety_setup.mazda_longitudinal = GET_FLAG(param, MAZDA_PARAM_LONGITUDINAL);
#else
  SAFETY_UNUSED(param);
  safety_setup.mazda_longitudinal = false;
#endif

  safety_config ret;
  if (safety_setup.mazda_longitudinal) {
    ret = BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
  }
  return ret;
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
  .get_counter = mazda_get_counter,
  .get_checksum = mazda_get_checksum,
  .compute_checksum = mazda_compute_checksum,
  .get_quality_flag_valid = mazda_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_MAZDA_H

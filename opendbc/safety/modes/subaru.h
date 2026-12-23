#ifndef SAFETY_MODES_SUBARU_H
#define SAFETY_MODES_SUBARU_H

#include "opendbc/safety/declarations.h"

#define SUBARU_STEERING_LIMITS_GENERATOR(steer_max, rate_up, rate_down)               \
  {                                                                                   \
    .max_torque = (steer_max),                                                        \
    .max_rt_delta = 940,                                                              \
    .max_rate_up = (rate_up),                                                         \
    .max_rate_down = (rate_down),                                                     \
    .driver_torque_multiplier = 50,                                                   \
    .driver_torque_allowance = 60,                                                    \
    .type = TorqueDriverLimited,                                                      \
    /* the EPS will temporary fault if the steering rate is too high, so we cut the   \
       the steering torque every 7 frames for 1 frame if the steering rate is high */ \
    .min_valid_request_frames = 7,                                                    \
    .max_invalid_request_frames = 1,                                                  \
    .min_valid_request_rt_interval = 144000,  /* 10% tolerance */                     \
    .has_steer_req_tolerance = true,                                                  \
  }

#define MSG_SUBARU_Brake_Status          0x13cU
#define MSG_SUBARU_CruiseControl         0x240U
#define MSG_SUBARU_Throttle              0x40U
#define MSG_SUBARU_Steering_Torque       0x119U
#define MSG_SUBARU_Steering_2            0x11aU
#define MSG_SUBARU_Wheel_Speeds          0x13aU

#define MSG_SUBARU_ES_LKAS               0x122U
#define MSG_SUBARU_ES_LKAS_ANGLE         0x124U
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_Status             0x222U
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

#define SUBARU_COMMON_RX_CHECKS(alt_bus, cruise_msg)                                                                                                         \
  {.msg = {{MSG_SUBARU_Throttle,        SUBARU_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Wheel_Speeds,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Brake_Status,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{(cruise_msg),               (alt_bus),       8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#include "opendbc/safety/modes/subaru_wrx.h"

static uint32_t subaru_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t subaru_get_counter(const CANPacket_t *msg) {
  return (uint8_t)(msg->data[1] & 0xFU);
}

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static void subaru_rx_hook(const CANPacket_t *msg) {
  const unsigned int alt_main_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_MAIN_BUS;

  if (msg_matches(msg, MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS)) {
    int torque_driver_new = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7FFU, 11);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // Steering angle measurement for LKAS_ANGLE cars
  if (safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_Steering_2, SUBARU_MAIN_BUS)) {
    int angle_meas_new = -1 * to_signed(GET_BYTES_LE(msg, 3, 3) & 0x1FFFFU, 17);
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_ES_Status, alt_main_bus)) {
    pcm_cruise_check(GET_BIT(msg, 29U));
  }
  if (!safety_setup.subaru_lkas_angle && msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_Wheel_Speeds, alt_main_bus)) {
    uint32_t fr = (GET_BYTES_LE(msg, 1, 3) >> 4) & 0x1FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 3, 3) >> 1) & 0x1FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 4, 3) >> 6) & 0x1FFFU;
    uint32_t fl = (GET_BYTES_LE(msg, 6, 2) >> 3) & 0x1FFFU;

    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;
    if (safety_setup.subaru_lkas_angle) {
      const uint32_t wheel_sum = fr + rr + rl + fl;
      UPDATE_VEHICLE_SPEED((float)wheel_sum / 4.0f * 0.057f * KPH_TO_MS);
    }
  }

  if (msg_matches(msg, MSG_SUBARU_Brake_Status, alt_main_bus)) {
    safety.brake_pressed = GET_BIT(msg, 62U);
  }

  if (msg_matches(msg, MSG_SUBARU_Throttle, SUBARU_MAIN_BUS)) {
    safety.gas_pressed = msg->data[4] != 0U;
  }
}

static bool subaru_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_STEERING_LIMITS      = SUBARU_STEERING_LIMITS_GENERATOR(2047, 50, 70);
  const TorqueSteeringLimits SUBARU_GEN2_STEERING_LIMITS = SUBARU_STEERING_LIMITS_GENERATOR(1000, 40, 40);

  const LongitudinalLimits SUBARU_LONG_LIMITS = {
    .min_gas = 808,       // appears to be engine braking
    .max_gas = 3400,      // approx  2 m/s^2 when maxing cruise_rpm and cruise_throttle
    .inactive_gas = 1818,  // this is zero acceleration
    .max_brake = 600,     // approx -3.5 m/s^2

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
  };

  bool tx = true;
  bool violation = false;

  // angle steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS_ANGLE) {
    const AngleSteeringLimits SUBARU_ANGLE_STEERING_LIMITS = {
      .max_angle = 190 * 100,
      .angle_deg_to_can = 100.0f,
      .frequency = 50U,
    };

    // NOTE: based off the Crosstrek 2024-2026
    // referenced also at get_safety_CP() in carcontroller.py
    const AngleSteeringParams SUBARU_STEERING_PARAMS = {
      .slip_factor = -0.0006281955319491566f,  // calc_slip_factor(VM)
      .steer_ratio = 13.0f,
      .wheelbase = 2.67f,
    };

    int desired_angle = -1 * to_signed(GET_BYTES_LE(msg, 5, 3) & 0x1FFFFU, 17);
    bool lkas_request = GET_BIT(msg, 12U);

    bool lateral_allowed = safety.m_mads_state.system_enabled ? wrx_lateral_allowed() : safety.controls_allowed;
    if (safety.m_mads_state.system_enabled && !safety.wrx_cruise.acc && lkas_request) {
      // The vehicle-model bounds grow at low speeds. Independently enforce
      // the WRX sender's fixed limits too, including the first step after a stop.
      const int max_angle = SUBARU_ANGLE_STEERING_LIMITS.max_angle;
      const int max_step = 5 * 100;  // 5 degrees per 50 Hz command
      const int measured = safety.angle_meas.values[0];
      const bool angle_ok = !safety_max_limit_check(desired_angle, max_angle, -max_angle) &&
                            !safety_max_limit_check(measured, max_angle, -max_angle);
      const bool step_ok = !safety_max_limit_check(desired_angle - safety.desired_angle_last, max_step, -max_step);
      const bool entry_ok = safety.wrx_request_prev || !safety_max_limit_check(desired_angle - measured, max_step, -max_step);
      lateral_allowed = lateral_allowed && angle_ok && step_ok && entry_ok;
    }
    violation = steer_angle_cmd_checks_vm_allowed(desired_angle, lkas_request, SUBARU_ANGLE_STEERING_LIMITS, SUBARU_STEERING_PARAMS, lateral_allowed);
    if (safety.m_mads_state.system_enabled) {
#ifdef WRX_MADS_CONTINUITY
      // Capture the withdrawal before clearing any pending override. Only
      // neutral pause TXs can preserve a shift without an active request.
      const bool pause = !lkas_request && !violation && !safety.wrx_cruise.acc && wrx_neutral_pause();
      const bool pending = !lkas_request && !violation && !safety.wrx_cruise.acc && safety.wrx_shift_inactive &&
                           (safety.wrx_shift == WRX_SHIFT_SECOND) && wrx_shift_held();
#endif
      safety.wrx_stopped_repeat = false;
      if (!lkas_request && !violation) {
        safety.wrx_override_pending = false;
        safety.wrx_interrupted = false;
      }
      safety.wrx_request_prev = lkas_request && !violation;
      // Only a new independent TX can start a restart history. A prior
      // request can outlive its grant between two heartbeat messages.
      if ((safety.wrx_restart == WRX_RESTART_WAIT) && safety.wrx_request_prev && !safety.wrx_cruise.acc) {
        safety.wrx_restart = WRX_RESTART_REQUESTED;
      }
#ifdef WRX_SHIFT_ENABLED
#ifdef WRX_MADS_CONTINUITY
      if (pause) {
        safety.wrx_shift_inactive = true;
        safety.wrx_shift_request_ts = safety_ts;
      } else if (pending) {
        // Inactive ticks cannot extend the deadline for a fresh second request.
      } else
#endif
      if (!safety.wrx_request_prev || safety.wrx_cruise.acc || safety.brake_pressed) {
        safety.wrx_shift = WRX_SHIFT_IDLE;
      } else {
        safety.wrx_shift_request_ts = safety_ts;
        safety.wrx_shift_inactive = false;
        bool arm = !safety.wrx_clutch;
#ifdef WRX_MADS_CONTINUITY
        arm = arm && (safety.wrx_shift != WRX_SHIFT_RELEASE);
#endif
        if (arm) {
          safety.wrx_shift = WRX_SHIFT_ARMED;
        }
      }
#endif
    }
  }

  // torque steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 29U);

    const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
    violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    bool cruise_cancel = GET_BIT(msg, 56U);

    // If openpilot is not controlling long, only allow ES_Distance for cruise cancel requests,
    // (when Cruise_Cancel is true, and Cruise_Throttle is inactive)
    violation = (cruise_throttle != (uint32_t)SUBARU_LONG_LIMITS.inactive_gas) || !cruise_cancel;
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static safety_config subaru_init(uint16_t param) {
  static const CanMsg SUBARU_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  static const CanMsg SUBARU_LKAS_ANGLE_GEN2_TX_MSGS[] = {
    // Angle WRXs share the powertrain bus with EyeSight. No ES_Distance injection.
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS_ANGLE)
  };

  const uint16_t SUBARU_PARAM_GEN2 = 1;

  safety_setup.subaru_gen2 = GET_FLAG(param, SUBARU_PARAM_GEN2);

#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PARAM_LKAS_ANGLE = 8U;
  safety_setup.subaru_lkas_angle = safety_setup.subaru_gen2 && GET_FLAG(param, SUBARU_PARAM_LKAS_ANGLE);
#endif

  // TODO: re-enable once more work is done on the limits
  // revert this in the PR that re-enables Subaru longitudinal: https://github.com/commaai/opendbc/pull/3689

  safety_config ret;
  if (safety_setup.subaru_lkas_angle) {
    static const RxCheck subaru_angle_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS, MSG_SUBARU_ES_Status)
      {.msg = {{MSG_SUBARU_Steering_2, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    ret = BUILD_SAFETY_CFG(subaru_angle_rx_checks, SUBARU_LKAS_ANGLE_GEN2_TX_MSGS);
  } else if (safety_setup.subaru_gen2) {
    static const RxCheck subaru_gen2_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS, MSG_SUBARU_CruiseControl)
    };
    ret = BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_TX_MSGS);
  } else {
    static const RxCheck subaru_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS, MSG_SUBARU_CruiseControl)
    };
    ret = BUILD_SAFETY_CFG(subaru_rx_checks, SUBARU_TX_MSGS);
  }
  return ret;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H

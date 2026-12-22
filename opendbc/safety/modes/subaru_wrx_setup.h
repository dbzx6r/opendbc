#pragma once

// Shared by the WRX H7 validation build and PC safety tests. Call only
// under the safety MPU window, immediately after the Subaru mode reset.
#define WRX_MADS_BSD_PARAM 0x109U
#define WRX_MADS_NO_BSD_PARAM 0x209U

static void wrx_configure_copy(int mode, bool bsd) {
  static const RxCheck rx[] = {
    SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS, MSG_SUBARU_ES_Status)
    {.msg = {{MSG_SUBARU_Steering_2, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{MSG_SUBARU_ES_Distance, 1, 8, 20U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{0x22CU, 1, 8, 20U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{MSG_SUBARU_ES_LKAS_ANGLE, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{MSG_SUBARU_ES_DashStatus, 2, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{MSG_SUBARU_ES_LKAS_State, 2, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{0x241U, 1, 8, 20U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{0x22DU, 1, 8, 20U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{0x3ACU, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{0x220U, 1, 8, 20U, .max_counter = 15U, .ignore_quality_flag = true}}},
    {.msg = {{0x228U, 0, 8, 17U, .max_counter = 15U, .ignore_quality_flag = true}}},
  };
  SET_RX_CHECKS(rx, safety_setup.current_safety_config);
  if (!bsd) {
    safety_setup.current_safety_config.rx_checks_len--;
  }
  safety.mads_button_press = MADS_BUTTON_UNAVAILABLE;
  mads_set_alternative_experience(&mode);
}

static bool wrx_mads_configure(int mode) {
  const bool bsd = safety_setup.current_safety_param == WRX_MADS_BSD_PARAM;
  if ((mode != ALT_EXP_ENABLE_MADS) && (mode != (ALT_EXP_ENABLE_MADS | ALT_EXP_MADS_PAUSE_LATERAL_ON_BRAKE)) &&
      (mode != (ALT_EXP_ENABLE_MADS | ALT_EXP_MADS_DISENGAGE_LATERAL_ON_BRAKE))) {
    return false;
  }
  if ((safety_setup.current_safety_mode != SAFETY_SUBARU) || !safety_setup.subaru_lkas_angle ||
      (!bsd && (safety_setup.current_safety_param != WRX_MADS_NO_BSD_PARAM)) ||
      (safety_setup.alternative_experience != mode) || safety.m_mads_state.system_enabled ||
      safety_redundancy_fault || !safety_states_equal()) {
    return false;
  }
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    if (safety.rx_status[i].msg_seen) {
      return false;
    }
  }
  current_copy = &safety_b;
  wrx_configure_copy(mode, bsd);
  current_copy = &safety_a;
  wrx_configure_copy(mode, bsd);
  return safety_states_equal();
}

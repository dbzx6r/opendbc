#pragma once

#include "opendbc/safety/sunnypilot/mads.h"

#ifdef WRX_RESTART_REPLAY
// Only the host test library and the non-bootable emulator provide this symbol.
extern void wrx_replay_only(void);
#endif

#ifdef WRX_SHIFT_REPLAY
// Provided only by the test library and the non-bootable H7 emulator.
extern void wrx_shift_replay_only(void);
#endif
#ifdef WRX_SHIFT_ENABLED
#define WRX_SHIFT_LIMIT_US 3000000U
#define WRX_SHIFT_NEUTRAL_US 150000U
// 20 Hz gear indication trailed clutch release by 3-4 reports on the WRX.
// End the wait before the fifth interval, even with no new CAN.
#define WRX_SHIFT_RELEASE_US 250000U
#endif

static uint32_t subaru_get_checksum(const CANPacket_t *msg);
static uint8_t subaru_get_counter(const CANPacket_t *msg);
static uint32_t subaru_compute_checksum(const CANPacket_t *msg);

// Only the matched development build shares the independent entry
// speed with clutch-down continuation. ACC has its own limits.
#ifdef WRX_MADS_CONTINUITY
#define WRX_ENTRY_SPEED (10.0f * 0.44704f)
#define WRX_SHIFT_SPEED WRX_ENTRY_SPEED
#define WRX_HOLD_SPEED (3.0f * 0.44704f)
#define WRX_RESTART_SPEED WRX_HOLD_SPEED
#else
#define WRX_ENTRY_SPEED (20.0f * 0.44704f)
#define WRX_HOLD_SPEED (16.0f * 0.44704f)
#define WRX_SHIFT_SPEED WRX_HOLD_SPEED
#define WRX_RESTART_SPEED (5.0f * 0.44704f)
#endif

typedef enum {
  WRX_NO_CHANGE,
  WRX_MAIN_ON,
  WRX_MAIN_OFF,
  WRX_ACC_TO_STANDBY,
  WRX_MAIN_ON_RELEASE,
} WrxCruiseOutcome;

// The three cruise frames share a counter. A cancel bit by itself is
// ambiguous, including on an ordinary main-on press.
static WrxCruiseOutcome subaru_wrx_cycle(WrxCruiseMonitor *state, uint32_t now_us) {
  WrxCruiseOutcome outcome = WRX_NO_CHANGE;
  if (!state->previous_valid || !state->main_pulse) {
    state->pending = false;
  } else if (!state->previous_pulse) {
    state->pending = true;
  } else {
    // Continue the same pulse.
  }
  if (state->pending && ((state->main_on != state->previous_main) || (state->acc != state->previous_acc))) {
    state->pending = false;
    if (!state->previous_acc && !state->acc) {
      outcome = state->main_on ? WRX_MAIN_ON : WRX_MAIN_OFF;
    } else if (state->previous_acc && state->main_on) {
      // ACC implies main. With main still on, the change above is the
      // ACC falling edge. An inconsistent (ACC && !main) was rejected.
      outcome = WRX_ACC_TO_STANDBY;
    } else {
      // An ACC rise cannot act as a main switch.
    }
  }
  if (outcome == WRX_MAIN_ON) {
    state->main_on_held = true;
  } else if (!state->main_on || state->acc) {
    state->main_on_held = false;
  } else if (state->main_on_held && !state->main_pulse) {
    outcome = WRX_MAIN_ON_RELEASE;
    state->main_on_held = false;
  } else {
    // No new switch edge.
  }
  state->stamp = now_us;
  state->seen = 0U;
  state->previous_main = state->main_on;
  state->previous_acc = state->acc;
  state->previous_pulse = state->main_pulse;
  state->previous_valid = true;
  return outcome;
}

static WrxCruiseOutcome subaru_wrx_cruise_frame(WrxCruiseMonitor *state, const CANPacket_t *msg, uint32_t now_us) {
  WrxCruiseOutcome outcome = WRX_NO_CHANGE;
  if ((now_us - state->stamp) > 150000U) {
    *state = (WrxCruiseMonitor){0};
  }
  const uint8_t part = (msg->addr == 0x22CU) ? 1U : (msg->addr == 0x222U) ? 2U : (msg->addr == MSG_SUBARU_ES_Distance) ? 4U : 0U;
  if ((part != 0U) && (msg->bus == SUBARU_ALT_BUS) && !msg->returned && !msg->rejected && !msg->extended) {
    const uint8_t counter = subaru_get_counter(msg);
    if ((state->seen != 0U) && (counter != state->counter)) {
      // Discard the incomplete cycle but retain this first new sample.
      *state = (WrxCruiseMonitor){0};
    }
    if ((GET_LEN(msg) != 8U) || (subaru_get_checksum(msg) != subaru_compute_checksum(msg)) ||
        GET_BIT(msg, 15U) || ((state->seen & part) != 0U)) {
      *state = (WrxCruiseMonitor){0};
    } else {
      if (state->seen == 0U) {
        if (counter != ((state->counter + 1U) & 0xFU)) {
          *state = (WrxCruiseMonitor){0};
        }
        if (!state->previous_valid) {
          state->stamp = now_us;
        }
        state->counter = counter;
      }
      if (part == 1U) {
        state->main_on = GET_BIT(msg, 13U);
        state->main_pulse = GET_BIT(msg, 56U);
      } else if (part == 2U) {
        state->acc = GET_BIT(msg, 29U);
      } else {
        state->distance_pulse = GET_BIT(msg, 56U);
      }
      state->seen |= part;
      if (state->seen == 7U) {
        if ((state->main_pulse != state->distance_pulse) || (state->acc && !state->main_on)) {
          *state = (WrxCruiseMonitor){0};
        } else {
          outcome = subaru_wrx_cycle(state, now_us);
        }
      }
    }
  }
  return outcome;
}

// The WRX observes main on 0x22C. Never use this edge to enter ACC.
static void wrx_revoke(void) {
#ifdef WRX_SHIFT_ENABLED
  safety.wrx_shift = WRX_SHIFT_IDLE;
#endif
  safety.wrx_restart = WRX_RESTART_WAIT;
  safety.wrx_main_qualified = false;
  safety.wrx_request_prev = false;
  safety.wrx_stopped_repeat = false;
  safety.wrx_cruise = (WrxCruiseMonitor){0};
  mads_exit_controls(MADS_DISENGAGE_REASON_LAG);
  safety.m_mads_state.controls_requested_lateral = false;
  mads_state_update(safety.vehicle_moving, false, false, safety.brake_pressed, false);
}

static bool wrx_inputs_fresh(void) {
  bool fresh = !safety.safety_rx_checks_invalid && !safety.relay_malfunction && !safety_redundancy_fault;
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    const RxStatus *s = &safety.rx_status[i];
    fresh = fresh && s->msg_seen && s->valid_checksum && s->valid_quality_flag && !s->lagging &&
            (s->wrong_counters == 0) && (safety_get_ts_elapsed(safety_ts, s->last_timestamp) <= 150000U);
  }
  return fresh;
}

static bool wrx_driver_touch(void) {
  const int torque = safety.torque_driver.values[0];
  return (torque > 80) || (torque < -80);
}

#ifdef WRX_MADS_CONTINUITY
// Engineering limits. A light touch within the first 100 ms may continue
// steering that is already active in a confirmed gear. It never starts it.
#define WRX_TOUCH_US 100000U
#define WRX_TOUCH_TORQUE 150

static void wrx_update_touch(void) {
  if (wrx_driver_touch()) {
    // Repeated pushes share one deadline until the driver relaxes for as long.
    if (!safety.wrx_touched || (safety_get_ts_elapsed(safety_ts, safety.wrx_touch_last_ts) >= WRX_TOUCH_US)) {
      safety.wrx_touch_start_ts = safety_ts;
    }
    safety.wrx_touched = true;
    safety.wrx_touch_last_ts = safety_ts;
  }
}

static bool wrx_touch_held(void) {
  const int torque = safety.torque_driver.values[0];
  return safety.wrx_request_prev && safety.wrx_gear && !safety.wrx_clutch && !safety.wrx_neutral &&
         (torque <= WRX_TOUCH_TORQUE) && (torque >= -WRX_TOUCH_TORQUE) &&
         (safety_get_ts_elapsed(safety_ts, safety.wrx_touch_start_ts) < WRX_TOUCH_US);
}
#endif

static bool wrx_driver_override(void) {
  bool override = wrx_driver_touch();
#ifdef WRX_MADS_CONTINUITY
  override = override && !wrx_touch_held();
#endif
  return override;
}

// Retain only a previously authorized, already inactive session below the
// steering hold speed. Ready is never an engagement edge. Bound the entire
// wait by the host's 200-tick mismatch interval, including camera clearance.
static bool wrx_can_wait_for_lkas(void) {
  return safety.wrx_main_qualified && safety.wrx_cruise.main_on && safety.wrx_dashboard &&
         safety.controls_allowed_lateral && safety.heartbeat_engaged_mads && !safety.controls_allowed &&
         !safety.wrx_cancel && !safety.wrx_cruise.acc && !safety.wrx_request_prev && !safety.wrx_interrupted &&
         !wrx_driver_override() && !safety.wrx_override_pending && !safety.brake_pressed &&
         !safety.wrx_direction_ambiguous && safety.wrx_gear && !safety.wrx_neutral && !safety.wrx_clutch &&
         safety.vehicle_moving && (vehicle_speed_ms(safety.vehicle_speed.values[0]) < (16.0f * 0.44704f)) &&
         (safety_get_ts_elapsed(safety_ts, safety.wrx_lkas_ready_ts) < 2000000U);
}

#ifdef WRX_SHIFT_ENABLED
// Only a previously active independent request can carry through
// clutch-down. The lower in-gear restart speed never qualifies a shift.
static bool wrx_shift_fresh(void) {
  bool history = safety.wrx_request_prev;
#ifdef WRX_MADS_CONTINUITY
  // An inactive TX during a qualified neutral pause carries no angle.
  history = history || (safety.wrx_shift == WRX_SHIFT_NEUTRAL) ||
            ((safety.wrx_shift == WRX_SHIFT_SECOND) && safety.wrx_shift_inactive);
#endif
  return history && !safety.wrx_override_pending && !safety.brake_pressed &&
         (safety.wrx_restart == WRX_RESTART_MOVING) &&
         (vehicle_speed_ms(safety.vehicle_speed.values[0]) >= WRX_SHIFT_SPEED) &&
         (safety_get_ts_elapsed(safety_ts, safety.wrx_shift_request_ts) < 100000U);
}

static bool wrx_shift_current(void) {
  return wrx_shift_fresh() && (safety_get_ts_elapsed(safety_ts, safety.wrx_shift_start_ts) < WRX_SHIFT_LIMIT_US);
}

static bool wrx_shift_held(void) {
  bool valid = (safety.wrx_shift == WRX_SHIFT_HELD) && safety.wrx_clutch;
#ifdef WRX_MADS_CONTINUITY
  if (safety.wrx_shift == WRX_SHIFT_SECOND) {
    valid = safety.wrx_clutch;
  } else if (safety.wrx_shift == WRX_SHIFT_RELEASE) {
    valid = !safety.wrx_clutch && !safety.wrx_gear && !safety.wrx_neutral &&
            (safety_get_ts_elapsed(safety_ts, safety.wrx_shift_release_ts) < WRX_SHIFT_RELEASE_US);
  } else {
    // Original clutch press or no active shift.
  }
#endif
  return valid && wrx_shift_current();
}

#ifdef WRX_MADS_CONTINUITY
static bool wrx_neutral_pause(void) {
  return (safety.wrx_shift == WRX_SHIFT_NEUTRAL) && !safety.wrx_clutch && !safety.wrx_gear &&
         safety.wrx_neutral && !wrx_driver_override() && wrx_shift_current() &&
         (safety_get_ts_elapsed(safety_ts, safety.wrx_shift_release_ts) < WRX_SHIFT_NEUTRAL_US);
}

// Evaluate using the previous clutch, gear and neutral samples. A positive
// gear on release is handled by the ordinary in-gear policy.
static void wrx_shift_edge(bool down, uint32_t gear) {
  if (safety.wrx_shift == WRX_SHIFT_NEUTRAL) {
    if (down && (gear == 0U) && safety.wrx_shift_inactive && wrx_neutral_pause()) {
      safety.wrx_shift = WRX_SHIFT_SECOND;
      safety.wrx_shift_release_ts = safety_ts;
    }
  } else if (((safety.wrx_shift == WRX_SHIFT_HELD) || (safety.wrx_shift == WRX_SHIFT_SECOND)) &&
             !down && (gear == 0U) && !safety.wrx_gear && safety.wrx_shift_saw_neutral &&
             safety.wrx_request_prev && wrx_shift_held()) {
    safety.wrx_shift_release_ts = safety_ts;
    if (!safety.wrx_neutral) {
      safety.wrx_shift = WRX_SHIFT_RELEASE;
    } else if (safety.wrx_shift == WRX_SHIFT_HELD) {
      safety.wrx_shift = WRX_SHIFT_NEUTRAL;
      safety.wrx_shift_inactive = false;
    } else {
      // A second release in neutral cannot extend the shift.
      safety.wrx_shift = WRX_SHIFT_IDLE;
    }
  } else {
    // Not a qualifying transition.
  }
}
#endif
#endif

static bool wrx_independent_motion(void) {
  bool holding = safety.wrx_request_prev;
#ifdef WRX_MADS_CONTINUITY
  // A previous request can belong to ACC or predate loss of the MADS heartbeat.
  holding = holding && (safety.wrx_restart != WRX_RESTART_WAIT);
#endif
  float min_speed = holding ? WRX_HOLD_SPEED : WRX_ENTRY_SPEED;
#ifdef WRX_RESTART_ENABLED
  if (safety.wrx_restart == WRX_RESTART_LAUNCH) {
    min_speed = WRX_RESTART_SPEED;
  }
#endif
  const bool in_gear = !safety.wrx_neutral && safety.wrx_gear && !safety.wrx_clutch;
#ifdef WRX_SHIFT_ENABLED
  const bool drive = in_gear || wrx_shift_held();
#else
  const bool drive = in_gear;
#endif
  return drive && (vehicle_speed_ms(safety.vehicle_speed.values[0]) >= min_speed);
}

static void wrx_update_inhibits(const CANPacket_t *msg, bool waiting) {
  // Each inhibit is cleared only by a good sample of the same signal.
  bool inhibit = false;
  if (msg->addr == MSG_SUBARU_Steering_Torque) {
#ifdef WRX_MADS_CONTINUITY
    wrx_update_touch();
#endif
    // A brief override and release can both arrive between two angle commands.
    if (wrx_driver_override() && (safety.wrx_request_prev || safety.wrx_interrupted)) {
      safety.wrx_override_pending = true;
    }
    inhibit = GET_BIT(msg, 12U) || GET_BIT(msg, 28U) || GET_BIT(msg, 29U);
  } else if (msg->addr == MSG_SUBARU_Throttle) {
    inhibit = (GET_BYTES_LE(msg, 2, 2) & 0x1FFFU) == 0U;
    safety.wrx_neutral = GET_BIT(msg, 31U);
  } else if (msg->addr == 0x241U) {
    const uint32_t gear = (msg->data[4] >> 3U) & 7U;
    const bool down = GET_BIT(msg, 47U);
#ifdef WRX_SHIFT_ENABLED
#ifdef WRX_MADS_CONTINUITY
    wrx_shift_edge(down, gear);
#endif
    if ((safety.wrx_shift == WRX_SHIFT_ARMED) && !safety.wrx_clutch && down &&
        safety.wrx_gear && !safety.wrx_neutral && wrx_shift_fresh()) {
      safety.wrx_shift = WRX_SHIFT_HELD;
      safety.wrx_shift_start_ts = safety_ts;
      safety.wrx_shift_saw_neutral = false;
      safety.wrx_shift_inactive = false;
    }
#endif
    safety.wrx_clutch = down;
    safety.wrx_gear = (gear >= 1U) && (gear <= 6U);
    inhibit = gear == 7U;
  } else if (msg->addr == 0x22DU) {
    const uint32_t direction = GET_BYTES_LE(msg, 4, 4) & 0x0C0C0C0CU;
    // Each two-bit field must be 1 or 3. Any 0 or 2 is a hard inhibit.
    inhibit = (direction & 0x04040404U) != 0x04040404U;
    safety.wrx_direction_ambiguous = !inhibit && (direction != 0x04040404U);
  } else if (msg->addr == 0x3ACU) {
    inhibit = GET_BIT(msg, 52U);
  } else if (msg->addr == 0x228U) {
    inhibit = GET_BIT(msg, 16U);
  } else if (msg->addr == 0x220U) {
    inhibit = (msg->data[4] & 0xFU) != 0U;
  } else if (msg->addr == MSG_SUBARU_ES_DashStatus) {
    inhibit = GET_BIT(msg, 48U) || GET_BIT(msg, 32U);
    safety.wrx_dashboard = GET_BIT(msg, 49U) && GET_BIT(msg, 50U);
  } else if (msg->addr == MSG_SUBARU_ES_LKAS_State) {
    const uint8_t status = msg->data[2] & 0xEU;
    if (status == 4U) {  // Dash Ready, LKAS_ACTIVE clear
      if (!waiting) {
        safety.wrx_lkas_ready_ts = safety_ts;
      }
      safety.wrx_lkas_hold = WRX_LKAS_READY;
    } else if (status != 0U) {
      inhibit = true;
    } else if (waiting) {
      safety.wrx_lkas_hold = WRX_LKAS_WAIT_CAMERA;
    } else {
      // Already off.
    }
  } else if (msg->addr == MSG_SUBARU_ES_LKAS_ANGLE) {
    inhibit = GET_BIT(msg, 12U);
    if (!inhibit && (safety.wrx_lkas_hold == WRX_LKAS_WAIT_CAMERA)) {
      safety.wrx_lkas_hold = WRX_LKAS_CLEAR;
    }
  } else {
    // The cruise cycle is validated below.
  }
  for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    if (msg->addr == safety_setup.current_safety_config.rx_checks[i].msg[0].addr) {
      const uint32_t mask = 1U << (uint32_t)i;
      safety.wrx_inhibits = (safety.wrx_inhibits & ~mask) | (inhibit ? mask : 0U);
    }
  }
}

static void wrx_update_cruise(const CANPacket_t *msg) {
  if ((msg->addr == 0x22CU) || (msg->addr == MSG_SUBARU_ES_Status) || (msg->addr == MSG_SUBARU_ES_Distance)) {
    const WrxCruiseOutcome edge = subaru_wrx_cruise_frame(&safety.wrx_cruise, msg, safety_ts);
    const WrxCruiseMonitor *c = &safety.wrx_cruise;
    if (!c->previous_valid || ((msg->addr == 0x22CU) && !c->main_on)) {
      safety.wrx_main_qualified = false;
    } else if ((edge == WRX_MAIN_ON_RELEASE) && !safety.wrx_direction_ambiguous && !safety.brake_pressed && !wrx_driver_override()) {
      safety.wrx_main_qualified = true;
    } else {
      // Only a new, fully observed main-on release may start a session.
    }
    safety.wrx_cancel = c->main_pulse || c->distance_pulse;
  }
}

static bool wrx_direction_blocked(void) {
  bool blocked = false;
  if (safety.wrx_direction_ambiguous) {
    // Direction can stay latched at a stop. Releasing the clutch in confirmed
    // neutral can preserve an existing session, never an active request.
    // A zero gear indicator alone does not establish neutral.
    const bool driveline_disconnected = safety.wrx_clutch || safety.wrx_neutral;
    // An idle repeat can expire after an inactive packet already completed.
    // Keep the session only. The pending flag still blocks every active TX.
    const bool withdrawal_pending = safety.wrx_override_pending && !safety.wrx_stopped_repeat;
    safety.wrx_request_prev = false;
    blocked = safety.vehicle_moving || !driveline_disconnected || safety.wrx_gear || !safety.wrx_main_qualified || !safety.wrx_dashboard ||
        safety.wrx_cancel || safety.wrx_cruise.acc || safety.controls_allowed || !safety.controls_allowed_lateral ||
        !safety.heartbeat_engaged_mads || wrx_driver_override() || withdrawal_pending ||
        (safety.brake_pressed && (safety.m_mads_state.disengage_lateral_on_brake || safety.m_mads_state.pause_lateral_on_brake));
  }
  return blocked;
}

static void wrx_update_motion(const CANPacket_t *msg) {
  const bool main_on = safety.wrx_main_qualified;
  mads_state_update(safety.vehicle_moving, main_on, main_on && safety.controls_allowed, safety.brake_pressed, false);
  // A held brake or concurrent inhibit cannot leave a deferred request.
  if (!main_on || (safety.brake_pressed && safety.m_mads_state.disengage_lateral_on_brake)) {
    if (main_on) {
      mads_exit_controls(MADS_DISENGAGE_REASON_BRAKE);
    }
    safety.m_mads_state.controls_requested_lateral = false;
  }
  // Each safety copy observes accepted requests and motion independently.
  // The restart state alone cannot authorize a steering command.
  if (!main_on || !safety.controls_allowed_lateral || !safety.heartbeat_engaged_mads ||
      !safety.wrx_dashboard || safety.wrx_cancel || safety.wrx_cruise.acc || safety.controls_allowed ||
      (safety.wrx_lkas_hold != WRX_LKAS_CLEAR)) {
    safety.wrx_restart = WRX_RESTART_WAIT;
  } else if (msg->addr == MSG_SUBARU_Wheel_Speeds) {
    const bool rolling = (safety.wrx_restart == WRX_RESTART_CREEP) || (safety.wrx_restart == WRX_RESTART_LAUNCH);
    if (safety.vehicle_moving) {
      if ((safety.wrx_restart == WRX_RESTART_REQUESTED) && safety.wrx_request_prev) {
        safety.wrx_restart = safety.wrx_override_pending ? WRX_RESTART_WAIT : WRX_RESTART_MOVING;
      } else if ((safety.wrx_restart == WRX_RESTART_STOPPED) || rolling) {
        const float speed = vehicle_speed_ms(safety.vehicle_speed.values[0]);
        if (speed >= WRX_ENTRY_SPEED) {
          safety.wrx_restart = WRX_RESTART_MOVING;
        } else {
          safety.wrx_restart = (speed >= WRX_RESTART_SPEED) ? WRX_RESTART_LAUNCH : WRX_RESTART_CREEP;
        }
      } else {
        // No new request or stop to qualify.
      }
    } else if (safety.wrx_restart == WRX_RESTART_REQUESTED) {
      safety.wrx_restart = WRX_RESTART_WAIT;
    } else if ((safety.wrx_restart == WRX_RESTART_MOVING) || rolling) {
      // Even a short roll ends the previous stop. Qualify this one at zero speed.
      const bool disconnected = !safety.wrx_gear && (safety.wrx_neutral || safety.wrx_clutch);
      safety.wrx_restart = disconnected ? WRX_RESTART_STOPPED : WRX_RESTART_MOVING;
    } else {
      // Retain the current stopped or waiting state.
    }
  } else {
    // Only a wheel report may advance the restart history.
  }
#ifdef WRX_SHIFT_ENABLED
  if (safety.wrx_shift >= WRX_SHIFT_HELD) {
#ifdef WRX_MADS_CONTINUITY
    if (safety.wrx_shift == WRX_SHIFT_NEUTRAL) {
      if (!wrx_neutral_pause()) {
        safety.wrx_shift = WRX_SHIFT_IDLE;
      }
    } else if (wrx_driver_override()) {
      safety.wrx_shift = WRX_SHIFT_IDLE;
    } else
#endif
    if (!wrx_shift_held()) {
      safety.wrx_shift = WRX_SHIFT_IDLE;
    } else if (safety.wrx_gear || safety.wrx_neutral) {
      safety.wrx_shift_saw_neutral = !safety.wrx_gear;
    } else {
      // No change to the active shift.
    }
  } else if (safety.wrx_clutch || !safety.wrx_gear || safety.wrx_neutral || safety.brake_pressed ||
             safety.wrx_override_pending || (safety.wrx_restart == WRX_RESTART_WAIT)) {
    safety.wrx_shift = WRX_SHIFT_IDLE;
  } else {
    // No change to the armed or idle state.
  }
#endif
  // A speed or driveline interruption can begin and end between host
  // commands. Treat resumption as a first request, even if the host missed
  // the interruption. Preserve the last active indication for driver override
  // and EyeSight Ready until an inactive submission.
  if (safety.wrx_request_prev && !safety.wrx_cruise.acc && !wrx_independent_motion()) {
    safety.wrx_interrupted = true;
    safety.wrx_request_prev = false;
  }
}

static void wrx_mads_rx(const CANPacket_t *msg, bool valid, bool whitelisted) {
  // The common RX hook does not dispatch malformed lengths.
  if (!whitelisted) {
    for (int i = 0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
      const CanMsgCheck *check = &safety_setup.current_safety_config.rx_checks[i].msg[0];
      if (msg_matches(msg, check->addr, check->bus)) {
        wrx_revoke();
      }
    }
  } else if (!valid || msg->returned || msg->rejected || msg->extended) {
    wrx_revoke();
  } else {
    const bool waiting = safety.wrx_lkas_hold != WRX_LKAS_CLEAR;
    wrx_update_inhibits(msg, waiting);
    if (!wrx_inputs_fresh() || (safety.wrx_inhibits != 0U)) {
      wrx_revoke();
    } else {
      wrx_update_cruise(msg);
      // Include both the first Ready frame and the inactive camera frame after Off.
      if ((waiting || (safety.wrx_lkas_hold != WRX_LKAS_CLEAR)) && !wrx_can_wait_for_lkas()) {
        wrx_revoke();
      } else if (wrx_direction_blocked()) {
        wrx_revoke();
      } else {
        wrx_update_motion(msg);
      }
    }
  }
}

static bool wrx_lateral_allowed(void) {
  bool allowed = false;
  if (!wrx_inputs_fresh()) {
    // Revoke even if the first indication of a fault is at TX.
    wrx_revoke();
  } else if (wrx_driver_override() || safety.wrx_override_pending || (safety.wrx_inhibits != 0U) ||
             (safety.wrx_lkas_hold != WRX_LKAS_CLEAR) || safety.wrx_direction_ambiguous || safety.wrx_cancel || !safety.wrx_cruise.main_on) {
    // Suppress this request without cancelling cruise on a driver override.
  } else if (safety.wrx_cruise.acc) {
    allowed = safety.controls_allowed;
  } else {
    const bool brake_blocks = safety.brake_pressed && (!safety.wrx_request_prev ||
                              safety.m_mads_state.disengage_lateral_on_brake || safety.m_mads_state.pause_lateral_on_brake);
#ifdef WRX_RESTART_REPLAY
    wrx_replay_only();
#endif
#ifdef WRX_SHIFT_REPLAY
    wrx_shift_replay_only();
#endif
    allowed = safety.wrx_main_qualified && safety.controls_allowed_lateral && safety.heartbeat_engaged_mads &&
              safety.wrx_dashboard && !brake_blocks && wrx_independent_motion();
  }
  return allowed;
}

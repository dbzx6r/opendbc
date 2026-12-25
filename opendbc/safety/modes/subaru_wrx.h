#pragma once

#include "opendbc/safety/sunnypilot/mads.h"

#ifdef WRX_RESTART_REPLAY
// Only the host test library and the non-bootable emulator provide this symbol.
extern void wrx_replay_only(void);
#endif

static uint32_t subaru_get_checksum(const CANPacket_t *msg);
static uint8_t subaru_get_counter(const CANPacket_t *msg);
static uint32_t subaru_compute_checksum(const CANPacket_t *msg);

// Independent steering limits. ACC has its own.
#ifdef WRX_MADS_CONTINUITY
// sunnypilot's own limit, in m/s. It starts, holds and restarts steering. Every
// wheel must also report forward. On recorded drives that report was already
// correct in the first moving sample of every roll from rest.
#define WRX_ENTRY_SPEED 0.3f
#else
#define WRX_ENTRY_SPEED (20.0f * 0.44704f)
#define WRX_HOLD_SPEED (16.0f * 0.44704f)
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
  safety.wrx_restart = WRX_RESTART_WAIT;
  safety.wrx_main_qualified = false;
  safety.wrx_request_prev = false;
  safety.wrx_stopped_repeat = false;
  safety.wrx_cruise = (WrxCruiseMonitor){0};
#ifdef WRX_MADS_CONTINUITY
  // A change seen across a fault is not a button press.
  safety.wrx_lkas = WRX_LKAS_UNKNOWN;
#endif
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

static bool wrx_in_gear(void) {
  return !safety.wrx_neutral && safety.wrx_gear && !safety.wrx_clutch;
}

static bool wrx_driver_touch(void) {
  const int torque = safety.torque_driver.values[0];
  return (torque > 80) || (torque < -80);
}

#ifdef WRX_MADS_CONTINUITY
// Engineering limits. A light touch within the first 100 ms may continue
// steering that is already active. It never starts it. ACC also needs a gear.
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
  return safety.wrx_request_prev && (!safety.wrx_cruise.acc || wrx_in_gear()) &&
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

static bool wrx_forward(void) {
  bool forward = !safety.wrx_direction_ambiguous;
#ifdef WRX_MADS_CONTINUITY
  forward = forward && (safety.wrx_dropout != WRX_DROPOUT_ACTIVE);
#endif
  return forward;
}

#ifdef WRX_MADS_CONTINUITY
// The first roll after startup can include one report with a single wheel
// blank. It pauses steering but keeps the session, once per startup. The next
// report must read forward. Any other blank wheel is still a hard inhibit.
static bool wrx_direction_dropout(uint32_t direction) {
  const bool dropout = (direction == 0x04040400U) && safety.vehicle_moving && (safety.wrx_dropout == WRX_DROPOUT_UNUSED);
  if (dropout) {
    safety.wrx_dropout = WRX_DROPOUT_ACTIVE;
    // Resuming is a first request, as after a speed interruption.
    safety.wrx_interrupted = safety.wrx_interrupted || safety.wrx_request_prev;
    safety.wrx_request_prev = false;
  } else if (safety.wrx_dropout == WRX_DROPOUT_ACTIVE) {
    safety.wrx_dropout = WRX_DROPOUT_USED;
  } else {
    // Not in a dropout.
  }
  return dropout;
}

// The camera reports the car's LKAS button as off (0), ready (1) or steering
// (2). With ACC set, the camera also requests its own steering while the
// setting is on. That request is expected, and Panda drops it so that openpilot
// is the only one steering. On recorded drives it ended within 1.4 s of
// switching off. Any other camera request is forwarded and is an inhibit.
#define WRX_LKAS_LINGER_US 2000000U

static uint8_t wrx_lkas_dash(const CANPacket_t *msg) {
  return (msg->data[2] >> 2U) & 3U;
}

static bool wrx_lkas_request_expected(void) {
  return safety.wrx_lkas_was_on && (safety_get_ts_elapsed(safety_ts, safety.wrx_lkas_on_ts) < WRX_LKAS_LINGER_US);
}

// The setting starts and ends the same session as cruise main, and needs main
// on. Switching on starts one or keeps the one main started. Switching off
// always ends it. The setting also follows main off and on. A held brake or the
// driver holding the wheel does not lose the press. Both still block TX.
static void wrx_update_lkas_button(const CANPacket_t *msg) {
  if (msg->addr == MSG_SUBARU_ES_LKAS_State) {
    const WrxLkasSetting lkas = (wrx_lkas_dash(msg) != 0U) ? WRX_LKAS_ON : WRX_LKAS_OFF;
    if ((safety.wrx_lkas != WRX_LKAS_UNKNOWN) && (safety.wrx_lkas != lkas)) {
      const bool brake_ends = safety.brake_pressed && safety.m_mads_state.disengage_lateral_on_brake;
      const bool start = safety.wrx_cruise.previous_valid && safety.wrx_cruise.main_on && wrx_forward() && !brake_ends;
      safety.wrx_main_qualified = (lkas == WRX_LKAS_ON) && (safety.wrx_main_qualified || start);
    }
    safety.wrx_lkas = lkas;

    // Once LKAS has been on, switching it off also releases steering with ACC,
    // until it is on again. ACC itself stays on. The setting is off at every
    // ignition, which releases nothing.
    const bool released = safety.wrx_lkas_was_on && (lkas == WRX_LKAS_OFF);
    if (safety.wrx_lkas_released && !released && safety.cruise_engaged_prev && !safety.brake_pressed) {
      enter_controls();
    }
    safety.wrx_lkas_released = released;
  }
}
#else
// Retain only a previously authorized, already inactive session below the
// steering hold speed. Ready is never an engagement edge. Bound the entire
// wait by the host's 200-tick mismatch interval, including camera clearance.
static bool wrx_can_wait_for_lkas(void) {
  return safety.wrx_main_qualified && safety.wrx_cruise.main_on && safety.wrx_dashboard &&
         safety.controls_allowed_lateral && safety.heartbeat_engaged_mads && !safety.controls_allowed &&
         !safety.wrx_cancel && !safety.wrx_cruise.acc && !safety.wrx_request_prev && !safety.wrx_interrupted &&
         !wrx_driver_override() && !safety.wrx_override_pending && !safety.brake_pressed &&
         wrx_forward() && safety.wrx_gear && !safety.wrx_neutral && !safety.wrx_clutch &&
         safety.vehicle_moving && (vehicle_speed_ms(safety.vehicle_speed.values[0]) < (16.0f * 0.44704f)) &&
         (safety_get_ts_elapsed(safety_ts, safety.wrx_lkas_ready_ts) < 2000000U);
}
#endif

static bool wrx_independent_motion(void) {
  const float speed = vehicle_speed_ms(safety.vehicle_speed.values[0]);
#ifdef WRX_MADS_CONTINUITY
  // Rolling forward counts as Drive, like sunnypilot's manual cars. The clutch,
  // neutral and gear readings do not matter. Reverse, unknown gears and any
  // wheel that does not report forward already block steering before this.
  return speed >= WRX_ENTRY_SPEED;
#else
  float min_speed = safety.wrx_request_prev ? WRX_HOLD_SPEED : WRX_ENTRY_SPEED;
#ifdef WRX_RESTART_REPLAY
  if (safety.wrx_restart == WRX_RESTART_LAUNCH) {
    min_speed = WRX_RESTART_SPEED;
  }
#endif
  return wrx_in_gear() && (speed >= min_speed);
#endif
}

static void wrx_update_inhibits(const CANPacket_t *msg, bool waiting) {
#ifdef WRX_MADS_CONTINUITY
  SAFETY_UNUSED(waiting);
#endif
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
    safety.wrx_clutch = down;
    safety.wrx_gear = (gear >= 1U) && (gear <= 6U);
    inhibit = gear == 7U;
  } else if (msg->addr == 0x22DU) {
    const uint32_t direction = GET_BYTES_LE(msg, 4, 4) & 0x0C0C0C0CU;
    // Each two-bit field must be 1 or 3. Any 0 or 2 is a hard inhibit.
    inhibit = (direction & 0x04040404U) != 0x04040404U;
    safety.wrx_direction_ambiguous = !inhibit && (direction != 0x04040404U);
#ifdef WRX_MADS_CONTINUITY
    if (wrx_direction_dropout(direction)) {
      inhibit = false;
    }
#endif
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
#ifdef WRX_MADS_CONTINUITY
    const uint8_t dash = wrx_lkas_dash(msg);
    inhibit = GET_BIT(msg, 17U) || (dash == 3U);
    if (dash != 0U) {
      safety.wrx_lkas_was_on = true;
      safety.wrx_lkas_on_ts = safety_ts;
    }
#else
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
#endif
  } else if (msg->addr == MSG_SUBARU_ES_LKAS_ANGLE) {
    inhibit = GET_BIT(msg, 12U);
#ifdef WRX_MADS_CONTINUITY
    inhibit = inhibit && !wrx_lkas_request_expected();
#else
    if (!inhibit && (safety.wrx_lkas_hold == WRX_LKAS_WAIT_CAMERA)) {
      safety.wrx_lkas_hold = WRX_LKAS_CLEAR;
    }
#endif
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
    } else if ((edge == WRX_MAIN_ON_RELEASE) && wrx_forward() && !safety.brake_pressed && !wrx_driver_override()) {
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
#ifdef WRX_MADS_CONTINUITY
  SAFETY_UNUSED(msg);
#else
  // Each safety copy observes accepted requests and motion independently.
  // The restart state alone cannot authorize a steering command.
  if (!main_on || !safety.controls_allowed_lateral || !safety.heartbeat_engaged_mads ||
      !safety.wrx_dashboard || safety.wrx_cancel || safety.wrx_cruise.acc || safety.controls_allowed ||
      (safety.wrx_lkas_hold != WRX_LKAS_CLEAR)) {
    safety.wrx_restart = WRX_RESTART_WAIT;
  } else if (msg->addr == MSG_SUBARU_Wheel_Speeds) {
    const bool rolling = (safety.wrx_restart == WRX_RESTART_CREEP) || (safety.wrx_restart == WRX_RESTART_LAUNCH);
    const float speed = vehicle_speed_ms(safety.vehicle_speed.values[0]);
    if (safety.vehicle_moving) {
      if ((safety.wrx_restart == WRX_RESTART_REQUESTED) && safety.wrx_request_prev) {
        safety.wrx_restart = safety.wrx_override_pending ? WRX_RESTART_WAIT : WRX_RESTART_MOVING;
      } else if ((safety.wrx_restart == WRX_RESTART_STOPPED) || rolling) {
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
#ifdef WRX_MADS_CONTINUITY
      wrx_update_lkas_button(msg);
      if (wrx_direction_blocked()) {
#else
      // Include both the first Ready frame and the inactive camera frame after Off.
      if ((waiting || (safety.wrx_lkas_hold != WRX_LKAS_CLEAR)) && !wrx_can_wait_for_lkas()) {
        wrx_revoke();
      } else if (wrx_direction_blocked()) {
#endif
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
#ifndef WRX_MADS_CONTINUITY
             (safety.wrx_lkas_hold != WRX_LKAS_CLEAR) ||
#endif
             !wrx_forward() || safety.wrx_cancel || !safety.wrx_cruise.main_on) {
    // Suppress this request without cancelling cruise on a driver override.
  } else if (safety.wrx_cruise.acc) {
#ifdef WRX_MADS_CONTINUITY
    allowed = safety.controls_allowed && !safety.wrx_lkas_released;
#else
    allowed = safety.controls_allowed;
#endif
  } else {
    const bool brake_blocks = safety.brake_pressed && (!safety.wrx_request_prev ||
                              safety.m_mads_state.disengage_lateral_on_brake || safety.m_mads_state.pause_lateral_on_brake);
#ifdef WRX_RESTART_REPLAY
    wrx_replay_only();
#endif
    allowed = safety.wrx_main_qualified && safety.controls_allowed_lateral && safety.heartbeat_engaged_mads &&
              safety.wrx_dashboard && !brake_blocks && wrx_independent_motion();
  }
  return allowed;
}

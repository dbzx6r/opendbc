import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, rate_limit, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import (apply_driver_steer_torque_limits, apply_steer_angle_limits_vm,
                               common_fault_avoidance, get_max_angle_delta_vm)
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import (CAR, DBC, GLOBAL_ES_ADDR, CanBus, CarControllerParams, SubaruFlags,
                                       wrx_driveline_decoded, wrx_shift_in_progress)
from opendbc.car.vehicle_model import VehicleModel

# FIXME: These limits aren't exact. The real limit is more than likely over a larger time period and
# involves the total steering angle change rather than rate, but these limits work well for now
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_RATE_FRAMES = 7  # tx control frames needed before torque can be cut


def get_safety_CP():
  # Use the donor's conservative geometry only for the angle limit model.
  # Vehicle identification and the driving model retain the actual WRX profile.
  from opendbc.car.subaru.interface import CarInterface
  cp = CarInterface.get_non_essential_params(CAR.SUBARU_WRX_2026)
  cp.wheelbase = 2.67
  cp.centerToFront = cp.wheelbase / 2
  cp.steerRatio = 13.0
  return cp


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.apply_angle_last = 0
    self.last_angle_request = False

    self.cruise_button_prev = 0
    self.steer_rate_counter = 0

    self.p = CarControllerParams(CP)
    self.wrx_driveline = wrx_driveline_decoded(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

    if CP.flags & SubaruFlags.MANUAL:
      self.VM = VehicleModel(get_safety_CP())
      self.angle_filter = FirstOrderFilter(0.0, 0.3, DT_CTRL)

  def _wrx_cruise_allowed(self, cs, cc):
    return not cc.wrxMadsMonoTime and cs.cruiseState.enabled and cs.cruiseState.available and not cs.brakePressed

  def _steer_due(self, lat_active):
    return self.frame % self.p.STEER_STEP == 0

  def _limit_start(self, angle, wheel, cc):
    return angle

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    # *** steering ***
    lat_active = CC.latActive
    if self.wrx_driveline:
      # Stop requests on the first steering frame even if controls still
      # carries latActive from the previous cycle.
      forward = CS.out.gearShifter == structs.CarState.GearShifter.drive and not CS.out.carNotReady
      # ACC continues through a shift, but not with the clutch up in neutral.
      # MADS reports Drive whenever the car rolls forward.
      shifting = CS.out.carNotReady and wrx_shift_in_progress(CS.out)
      lat_active = (lat_active and (forward or shifting) and
                    self._wrx_cruise_allowed(CS.out, CC) and
                    not CS.out.accFaulted and not CS.out.steerFaultTemporary and not CS.out.steerFaultPermanent and
                    not CS.out.blockPcmEnable and CS.out.canValid and not CS.out.canTimeout)
    if self.CP.flags & SubaruFlags.MANUAL:
      lat_active = lat_active and not pcm_cancel_cmd and not self.CP.dashcamOnly and not self.CP.passive
      # Filter at the control-loop rate, including frames without a steering CAN message.
      if lat_active:
        self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5.0, 10.0, 20.0], [0.3, 0.1, 0.0])))
        self.angle_filter.update(actuators.steeringAngleDeg)
      else:
        # A rejected standby target must not seed the next ACC request.
        self.angle_filter.x = CS.out.steeringAngleDeg if CC.wrxMadsMonoTime else actuators.steeringAngleDeg

    if self._steer_due(lat_active):
      if self.CP.flags & SubaruFlags.MANUAL:
        apply_angle = self._limit_start(self.angle_filter.x, CS.out.steeringAngleDeg, CC) if lat_active else self.angle_filter.x
        # Use filtered speed to smooth changes in the dynamic angle limit.
        apply_angle = apply_steer_angle_limits_vm(apply_angle, self.apply_angle_last, CS.out.vEgo,
                                                 CS.out.steeringAngleDeg, lat_active, self.p, self.VM)
        if lat_active:
          # Preserve the jerk limit when the previous angle is outside the acceleration bound.
          max_delta = min(get_max_angle_delta_vm(max(CS.out.vEgo, 1), self.VM, self.p), self.p.ANGLE_LIMITS.MAX_ANGLE_RATE)
          limited_angle = rate_limit(apply_angle, self.apply_angle_last, -max_delta, max_delta)
          # At handback the rate limit can put a clipped target back outside the
          # acceleration bound. Also check the wheel has not moved past the first step.
          if (self.wrx_driveline and CC.wrxMadsMonoTime and not self.last_angle_request and
              (limited_angle != apply_angle or abs(limited_angle - CS.out.steeringAngleDeg) > self.p.ANGLE_LIMITS.MAX_ANGLE_RATE)):
            lat_active = False
            apply_angle = self.angle_filter.x = CS.out.steeringAngleDeg
          else:
            apply_angle = limited_angle
        self.apply_angle_last = apply_angle
        self.last_angle_request = lat_active
        can_sends.append(subarucan.create_steering_control_angle(self.packer, self.apply_angle_last, lat_active))
      else:
        apply_torque = int(round(actuators.torque * self.p.STEER_MAX))

        # limits due to driver torque
        new_torque = int(round(apply_torque))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.p)

        if not CC.latActive:
          apply_torque = 0

        if self.CP.flags & SubaruFlags.PREGLOBAL:
          can_sends.append(subarucan.create_preglobal_steering_control(self.packer, self.frame // self.p.STEER_STEP, apply_torque, CC.latActive))
        else:
          apply_steer_req = CC.latActive

          if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
            # Steering rate fault prevention
            self.steer_rate_counter, apply_steer_req = \
              common_fault_avoidance(abs(CS.out.steeringRateDeg) > MAX_STEER_RATE, apply_steer_req,
                                     self.steer_rate_counter, MAX_STEER_RATE_FRAMES)

          can_sends.append(subarucan.create_steering_control(self.packer, apply_torque, apply_steer_req))

        self.apply_torque_last = apply_torque

    # *** longitudinal ***

    if CC.longActive:
      apply_throttle = int(round(np.interp(actuators.accel, CarControllerParams.THROTTLE_LOOKUP_BP, CarControllerParams.THROTTLE_LOOKUP_V)))
      apply_rpm = int(round(np.interp(actuators.accel, CarControllerParams.RPM_LOOKUP_BP, CarControllerParams.RPM_LOOKUP_V)))
      apply_brake = int(round(np.interp(actuators.accel, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)))

      # limit min and max values
      cruise_throttle = np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, CarControllerParams.THROTTLE_MAX)
      cruise_rpm = np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX)
      cruise_brake = np.clip(apply_brake, CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX)
    else:
      cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
      cruise_rpm = CarControllerParams.RPM_MIN
      cruise_brake = CarControllerParams.BRAKE_MIN

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      if self.frame % 5 == 0:
        # 1 = main, 2 = set shallow, 3 = set deep, 4 = resume shallow, 5 = resume deep
        # disengage ACC when OP is disengaged
        if pcm_cancel_cmd:
          cruise_button = 1
        # turn main on if off and past start-up state
        elif not CS.out.cruiseState.available and CS.ready:
          cruise_button = 1
        else:
          cruise_button = CS.cruise_button

        # unstick previous mocked button press
        if cruise_button == 1 and self.cruise_button_prev == 1:
          cruise_button = 0
        self.cruise_button_prev = cruise_button

        can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg))

    else:
      if self.frame % 10 == 0:
        can_sends.append(subarucan.create_es_dashstatus(self.packer, self.frame // 10, CS.es_dashstatus_msg, CC.enabled,
                                                        self.CP.openpilotLongitudinalControl, CC.longActive, hud_control.leadVisible))

        # The WRX dashboard can update between steering ticks. Clear the
        # indicator immediately, but only light it after an actual request.
        lkas_enabled = (lat_active and self.last_angle_request) if self.wrx_driveline else CC.enabled
        can_sends.append(subarucan.create_es_lkas_state(self.packer, self.frame // 10, CS.es_lkas_state_msg, lkas_enabled, hud_control.visualAlert,
                                                        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                        hud_control.leftLaneDepart, hud_control.rightLaneDepart))

        if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
          can_sends.append(subarucan.create_es_infotainment(self.packer, self.frame // 10, CS.es_infotainment_msg, hud_control.visualAlert))

        if self.CP.flags & SubaruFlags.SEND_WRX_ALERTS:
          can_sends.append(subarucan.create_wrx_alerts(self.packer, self.frame // 10, CS.wrx_alerts_msg))

      if self.CP.openpilotLongitudinalControl:
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_status(self.packer, self.frame // 5, CS.es_status_msg,
                                                      self.CP.openpilotLongitudinalControl, CC.longActive, cruise_rpm))

          can_sends.append(subarucan.create_es_brake(self.packer, self.frame // 5, CS.es_brake_msg,
                                                     self.CP.openpilotLongitudinalControl, CC.longActive, cruise_brake))

          can_sends.append(subarucan.create_es_distance(self.packer, self.frame // 5, CS.es_distance_msg, 0, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl, cruise_brake > 0, cruise_throttle))
      else:
        if pcm_cancel_cmd:
          # EyeSight owns 0x221 on the manual WRX powertrain bus. Repeating
          # cancel during a shift caused bus-off while ACC stayed active.
          if not (self.CP.flags & (SubaruFlags.HYBRID | SubaruFlags.MANUAL)):
            bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Create all of the other eyesight messages to keep the rest of the car happy when eyesight is disabled
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_highbeamassist(self.packer))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer))

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends

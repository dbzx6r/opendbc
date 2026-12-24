from opendbc.car import Bus, gen_empty_fingerprint, get_safety_config, structs, uds
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.fw_versions import build_fw_dict, match_fw_to_car
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.carstate import CarState
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import (CAR, GLOBAL_ES_ADDR, WRX_CARS, CanBus, SubaruFlags, SubaruSafetyFlags, wrx_driveline_decoded,
                                       wrx_shift_in_progress)
from opendbc.car.subaru.wrx_cruise import WrxCruiseSwitch, wrx_standby_drive


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  def __init__(self, CP):
    super().__init__(CP)
    self.wrx_acc_armed = False
    self.wrx_shift_start = None
    self.wrx_clutch_release = None
    self.wrx_main_switch = None
    self.wrx_driveline = wrx_driveline_decoded(CP)
    if (CP.carFingerprint in WRX_CARS and not CP.passive and not CP.dashcamOnly and not CP.openpilotLongitudinalControl and
        not CP.flags & SubaruFlags.DISABLE_EYESIGHT and CP.steerControlType == structs.CarParams.SteerControlType.angle and
        CP.transmissionType == structs.CarParams.TransmissionType.manual and CP.flags & SubaruFlags.MANUAL and
        CP.fingerprintSource == structs.CarParams.FingerprintSource.fw and not CP.fuzzyFingerprint and
        not CarInterface.get_params(CP.carFingerprint, gen_empty_fingerprint(), CP.carFw, False, False, False).dashcamOnly):
      self.wrx_main_switch = WrxCruiseSwitch()

  def _wrx_shift_valid(self, prev: structs.CarState, cs: structs.CarState, now: int) -> bool:
    # Only called for an existing ACC session. Both presses of a double
    # clutch share the original three seconds, including the return to gear.
    neutral = structs.CarState.GearShifter.neutral
    if not cs.carNotReady and cs.gearShifter != neutral and self.wrx_clutch_release is None:
      # Preserve ordinary shifts that finish on the timeout sample.
      return True
    if self.wrx_shift_start is None:
      if not cs.carNotReady:
        return False
      self.wrx_shift_start = now
    if not 0 <= now - self.wrx_shift_start < 3_000_000_000:
      return False

    # In two 5 -> 4 shifts the clutch came up for 50 and 101 ms in
    # neutral. Allow one such interval only after seeing clutch + neutral.
    # Require the second press before accepting a return to gear.
    if self.wrx_clutch_release is not None and not prev.carNotReady:
      return 0 <= now - self.wrx_clutch_release < 150_000_000 and (cs.carNotReady or cs.gearShifter == neutral)
    if not cs.carNotReady and cs.gearShifter == neutral:
      if not prev.carNotReady or prev.gearShifter != neutral or self.wrx_clutch_release is not None:
        return False
      self.wrx_clutch_release = now
    return True

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate: CAR, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "subaru"
    ret.radarUnavailable = True
    # for HYBRID CARS to be upstreamed, we need:
    # - replacement for ES_Distance so we can cancel the cruise control
    # - to find the Cruise_Activated bit from the car
    # - proper panda safety setup (use the correct cruise_activated bit, throttle from Throttle_Hybrid, etc)
    ret.dashcamOnly = bool(ret.flags & (SubaruFlags.PREGLOBAL | SubaruFlags.LKAS_ANGLE | SubaruFlags.HYBRID))
    if candidate in WRX_CARS:
      # A partial match or evidence of a CVT cannot identify a recorded manual.
      tcm_present = any(fw.brand == "subaru" and fw.ecu == structs.CarParams.Ecu.transmission for fw in car_fw)
      gear_message_present = any(fingerprint[bus].get(0x48) == 8 for bus in (CanBus.main, CanBus.alt))
      live_fw = build_fw_dict(car_fw, filter_brand="subaru")
      known_responses = all(live_fw.get((addr, sub_addr), set()).issubset(versions)
                            for (_, addr, sub_addr), versions in FW_VERSIONS[candidate].items())
      _, matches = match_fw_to_car(car_fw, "", allow_fuzzy=False, log=False)
      if not (tcm_present or gear_message_present) and known_responses and matches == {candidate}:
        ret.transmissionType = structs.CarParams.TransmissionType.manual
        ret.dashcamOnly = is_release
    ret.autoResumeSng = False

    # Detect infotainment message sent from the camera
    if not (ret.flags & SubaruFlags.PREGLOBAL) and 0x323 in fingerprint[2]:
      ret.flags |= SubaruFlags.SEND_INFOTAINMENT.value
    if ret.flags & SubaruFlags.MANUAL and 0x3C4 in fingerprint[2]:
      ret.flags |= SubaruFlags.SEND_WRX_ALERTS.value

    if ret.flags & SubaruFlags.PREGLOBAL:
      if 0x25c in fingerprint[0]:
        ret.flags |= SubaruFlags.HAS_BSM.value
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.subaruPreglobal)]
    else:
      if 0x228 in fingerprint[0]:
        ret.flags |= SubaruFlags.HAS_BSM.value
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.subaru)]
      if ret.flags & SubaruFlags.GLOBAL_GEN2:
        ret.safetyConfigs[0].safetyParam |= SubaruSafetyFlags.GEN2.value
      if ret.flags & SubaruFlags.MANUAL:
        ret.safetyConfigs[0].safetyParam |= SubaruSafetyFlags.LKAS_ANGLE.value

    ret.steerLimitTimer = 0.4
    ret.steerActuatorDelay = 0.1

    if not (ret.flags & SubaruFlags.LKAS_ANGLE):
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    if ret.flags & SubaruFlags.LKAS_ANGLE:
      ret.steerControlType = structs.CarParams.SteerControlType.angle

    elif candidate == CAR.SUBARU_ASCENT:
      ret.steerActuatorDelay = 0.3  # end-to-end angle controller
      ret.lateralTuning.init('pid')
      ret.lateralTuning.pid.kf = 0.00003
      ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0., 20.], [0., 20.]]
      ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.0025, 0.1], [0.00025, 0.01]]

    elif candidate == CAR.SUBARU_IMPREZA:
      ret.steerActuatorDelay = 0.4  # end-to-end angle controller
      ret.lateralTuning.init('pid')
      ret.lateralTuning.pid.kf = 0.00005
      ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0., 20.], [0., 20.]]
      ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.2, 0.3], [0.02, 0.03]]

    elif candidate == CAR.SUBARU_IMPREZA_2020:
      ret.lateralTuning.init('pid')
      ret.lateralTuning.pid.kf = 0.00005
      ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0., 14., 23.], [0., 14., 23.]]
      ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.045, 0.042, 0.20], [0.04, 0.035, 0.045]]

    elif candidate == CAR.SUBARU_CROSSTREK_HYBRID:
      ret.steerActuatorDelay = 0.1

    elif candidate in (CAR.SUBARU_FORESTER, CAR.SUBARU_FORESTER_HYBRID):
      ret.lateralTuning.init('pid')
      ret.lateralTuning.pid.kf = 0.000038
      ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0., 14., 23.], [0., 14., 23.]]
      ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.01, 0.065, 0.2], [0.001, 0.015, 0.025]]

    elif candidate in (CAR.SUBARU_OUTBACK, CAR.SUBARU_LEGACY):
      ret.steerActuatorDelay = 0.1

    elif candidate in (CAR.SUBARU_FORESTER_PREGLOBAL, CAR.SUBARU_OUTBACK_PREGLOBAL_2018):
      # Outback 2018-2019 and Forester have reversed driver torque signal
      ret.safetyConfigs[0].safetyParam = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE.value

    elif candidate == CAR.SUBARU_LEGACY_PREGLOBAL:
      ret.steerActuatorDelay = 0.15

    elif candidate == CAR.SUBARU_OUTBACK_PREGLOBAL:
      pass
    else:
      raise ValueError(f"unknown car: {candidate}")

    # TODO: the longitudinal limits need to be speed-dependent, so alpha long is disabled for now
    # revert this in the PR that re-enables Subaru longitudinal: https://github.com/commaai/opendbc/pull/3689
    ret.alphaLongitudinalAvailable = False
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable

    if ret.flags & SubaruFlags.GLOBAL_GEN2 and ret.openpilotLongitudinalControl:
      ret.flags |= SubaruFlags.DISABLE_EYESIGHT.value

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[0].safetyParam |= SubaruSafetyFlags.LONG.value

    return ret

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> structs.CarState:
    prev = self.CS.out
    ret = super().update(can_packets)
    if self.wrx_driveline and self.CP.transmissionType == structs.CarParams.TransmissionType.manual:
      gear = structs.CarState.GearShifter
      continuing = prev.cruiseState.enabled and not prev.blockPcmEnable and (prev.gearShifter == gear.drive or wrx_shift_in_progress(prev))
      threshold = (16 if continuing else 20) * CV.MPH_TO_MS
      # Use ACC as the permission source. The direction fields can remain
      # latched at rest, so they can only veto an otherwise valid engagement.
      pt, alt = self.can_parsers[Bus.pt], self.can_parsers[Bus.alt]
      direction = alt.vl["WRX_Direction"]
      reverse = bool(pt.vl["BodyInfo"]["WRX_Reverse"])
      stamps = [alt.ts_nanos["ES_Status"]["Cruise_Activated"], alt.ts_nanos["Cruise_Status"]["Clutch_Depressed"],
                alt.ts_nanos["ES_Distance"]["Cruise_Fault"], self.can_parsers[Bus.cam].ts_nanos["ES_DashStatus"]["Cruise_On"],
                alt.ts_nanos["Brake_Status"]["Brake"], alt.ts_nanos["Wheel_Speeds"]["FL"], pt.ts_nanos["Throttle"]["Neutral"],
                pt.ts_nanos["BodyInfo"]["WRX_Reverse"], alt.ts_nanos["WRX_Direction"]["State_1"]]
      if self.CP.flags & SubaruFlags.HAS_BSM:
        stamps.append(pt.ts_nanos["BSD_RCTA"]["WRX_Reverse"])
        reverse |= bool(pt.vl["BSD_RCTA"]["WRX_Reverse"])
      now = can_packets[-1][0] if can_packets else 0
      fresh = all(t > 0 and 0 <= now - t <= 150_000_000 for t in stamps)
      valid = ret.canValid and not ret.canTimeout and fresh
      # Keep the separate main-switch decoder out of stock parser validity and ACC engagement.
      if self.wrx_main_switch is not None:
        if not can_packets:
          self.wrx_main_switch.reset()
        for stamp, frames in can_packets:
          self.wrx_main_switch.update(stamp, frames, valid)
        ret.cruiseState.wrxMainQualified = self.wrx_main_switch.main_available
        ret.wrxStandbyDrive = valid and wrx_standby_drive(ret, pt, alt, bool(self.CP.flags & SubaruFlags.HAS_BSM), can_packets)

      if reverse:
        ret.gearShifter = gear.reverse
      forward = not reverse and all(direction[f"State_{i}"] == 1 for i in range(1, 5))

      in_gear = not ret.carNotReady and ret.gearShifter != gear.neutral
      gear_valid = self._wrx_shift_valid(prev, ret, now) if continuing else in_gear
      # EyeSight can announce cancel a full ES_Status sample before ACC
      # drops. Treat it only as an inhibit, never as an engagement input.
      cancel = bool(alt.vl["ES_Distance"]["Cruise_Cancel"])
      ready = (valid and forward and not cancel and ret.cruiseState.available and not ret.cruiseState.nonAdaptive and
               not ret.accFaulted and not ret.steerFaultPermanent and not ret.steerFaultTemporary and not ret.brakePressed and
               gear_valid and min(ret.vEgoRaw, ret.vEgo) >= threshold)
      if not ret.cruiseState.enabled:
        self.wrx_acc_armed = valid
      else:
        ret.blockPcmEnable = not (ready and (continuing or self.wrx_acc_armed))
        self.wrx_acc_armed = False
        if not ret.blockPcmEnable and in_gear:
          ret.gearShifter = gear.drive
      if in_gear or not ret.cruiseState.enabled or ret.blockPcmEnable:
        self.wrx_shift_start = None
        self.wrx_clutch_release = None
    return ret

  @staticmethod
  def init(CP, can_recv, can_send, communication_control=None):
    if CP.flags & SubaruFlags.DISABLE_EYESIGHT:
      if communication_control is None:
        communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, uds.CONTROL_TYPE.DISABLE_RX_DISABLE_TX, uds.MESSAGE_TYPE.NORMAL])
      disable_ecu(can_recv, can_send, bus=2, addr=GLOBAL_ES_ADDR, com_cont_req=communication_control)

  @staticmethod
  def deinit(CP, can_recv, can_send):
    communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX, uds.MESSAGE_TYPE.NORMAL])
    CarInterface.init(CP, can_recv, can_send, communication_control)

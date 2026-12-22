"""Offline WRX integration fixture. No registration, device transport or simulated permission."""
from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruFlags
from opendbc.car.subaru.wrx_cruise import WRX_INPUT_TIMEOUT_NS, WrxCruiseSwitch

Gear = structs.CarState.GearShifter


class _OfflineController(CarController):
  standby = False
  inhibited = True

  def _wrx_cruise_allowed(self, cs):
    if self.inhibited:
      return False
    return super()._wrx_cruise_allowed(cs) if cs.cruiseState.enabled else self.standby


def _samples(parser, message, signal):
  # Keep transient vetoes visible through the whole drained CAN batch.
  return parser.vl_all[message][signal] or [parser.vl[message][signal]]


class WrxMadsInterface(CarInterface):
  CarController = _OfflineController

  def __init__(self, CP):
    if (CP.carFingerprint != CAR.SUBARU_WRX_2024 or CP.passive or CP.dashcamOnly or CP.openpilotLongitudinalControl or
        CP.flags & SubaruFlags.DISABLE_EYESIGHT or CP.steerControlType != structs.CarParams.SteerControlType.angle or
        CP.transmissionType != structs.CarParams.TransmissionType.manual or not CP.flags & SubaruFlags.MANUAL or
        CP.fingerprintSource != structs.CarParams.FingerprintSource.fw or CP.fuzzyFingerprint or
        CarInterface.get_params(CP.carFingerprint, gen_empty_fingerprint(), CP.carFw, False, False, False).dashcamOnly):
      raise ValueError("Expected the exact stock 2024 WRX 6MT firmware profile")
    super().__init__(CP)
    self.switch = WrxCruiseSwitch()
    self.camera = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.camera)
    self.mads_active = self.lateral_allowed = False
    self.brake_mode = 2
    self._holding = False
    self._oldest = self._now = 0
    self._clear = False

  def update(self, can_packets):
    cs = super().update(can_packets)
    pt, alt, cam = (self.can_parsers[b] for b in (Bus.pt, Bus.alt, Bus.cam))
    self.camera.update(can_packets)
    now = can_packets[-1][0] if can_packets else 0
    healthy = cs.canValid and not cs.canTimeout and self.camera.can_valid
    main_clear = True
    for stamp, frames in can_packets:
      self.switch.update(stamp, frames, healthy)
      main = self.switch.parser.vl["WRX_Cruise_Status"]
      main_clear &= bool(main["Cruise_On"] and not main["Cruise_Fault"] and not main["Cruise_Cancel"])
    if not can_packets:
      self.switch.reset()

    reverse = ["BodyInfo"] + (["BSD_RCTA"] if self.CP.flags & SubaruFlags.HAS_BSM else [])
    required = ((pt, ("Throttle", "Steering_2", "Steering_Torque", *reverse)), (cam, ("ES_LKAS_State", "ES_DashStatus")),
                (alt, ("WRX_Direction", "Cruise_Status", "Wheel_Speeds", "Brake_Status", "ES_Brake", "ES_Distance", "ES_Status")),
                (self.camera, ("ES_LKAS_ANGLE",)), (self.switch.parser, ("WRX_Cruise_Status",)))
    self._now = now
    self._oldest = min(p.ts_nanos[m]["COUNTER"] for p, names in required for m in names)
    healthy &= self._oldest > 0 and 0 <= now - self._oldest <= WRX_INPUT_TIMEOUT_NS
    # The stock parser can ignore a malformed frame and retain the old value.
    for _, frames in can_packets:
      for addr, data, bus in frames:
        if any(bus == p.bus and addr in p.addresses for p, _ in required):
          healthy &= len(data) == 8 and data[0] == subaru_checksum(addr, None, bytearray(data))

    cs.stockLkas = any(_samples(self.camera, "ES_LKAS_ANGLE", "LKAS_Request"))
    cs.invalidLkasSetting = any(_samples(cam, "ES_LKAS_State", "LKAS_Dash_State"))
    cs.stockAeb |= any(_samples(alt, "ES_Brake", "AEB_Status"))
    cs.steeringDisengage = any(abs(t) > 80 for t in _samples(pt, "Steering_Torque", "Steer_Torque_Sensor"))
    eps_fault = any(any(_samples(pt, "Steering_Torque", s)) for s in ("Steer_Error_1", "Steer_Error_2", "Steer_Warning"))
    cancel = any(_samples(alt, "ES_Distance", "Cruise_Cancel"))
    fault = (any(_samples(cam, "ES_DashStatus", "Cruise_Fault")) or
             any(any(_samples(alt, m, "Cruise_Fault")) for m in ("ES_Distance", "ES_Status")))
    self._clear = healthy and main_clear and not (fault or cancel or eps_fault or cs.stockLkas or cs.invalidLkasSetting or
                                                cs.stockAeb or cs.steeringDisengage)
    if cs.cruiseState.enabled:
      # Stock ACC owns both manual shift timers and the double-clutch gap.
      if cs.blockPcmEnable or not self._clear:
        self._holding = False
      return cs

    cs.cruiseState.available = self.switch.main_available
    cs.brakePressed |= any(_samples(alt, "Brake_Status", "Brake"))
    cs.carNotReady |= any(_samples(alt, "Cruise_Status", "Clutch_Depressed"))
    if any(any(_samples(pt, m, "WRX_Reverse")) for m in reverse):
      cs.gearShifter = Gear.reverse
    elif any(_samples(pt, "Throttle", "Neutral")):
      cs.gearShifter = Gear.neutral
    elif (healthy and not cs.carNotReady and not cs.standstill and min(_samples(pt, "Throttle", "Engine_RPM")) > 0 and
          all(1 <= g <= 6 for g in _samples(alt, "Cruise_Status", "WRX_Gear_Indicator")) and
          all(d == 1 for i in range(1, 5) for d in _samples(alt, "WRX_Direction", f"State_{i}"))):
      cs.gearShifter = Gear.drive
    minimum = (16 if self._holding else 20) * CV.MPH_TO_MS
    dash = cam.vl["ES_DashStatus"]
    cs.blockPcmEnable |= (not self._clear or not cs.cruiseState.available or not dash["Cruise_On"] or not dash["Display_Own_Car"] or
                          cs.cruiseState.nonAdaptive or cs.gearShifter != Gear.drive or min(cs.vEgoRaw, cs.vEgo) < minimum or
                          cs.seatbeltUnlatched or cs.doorOpen or cs.espDisabled or cs.espActive or cs.parkingBrake)
    if cs.blockPcmEnable:
      self._holding = False
    return cs

  def apply(self, c, now_nanos=None):
    cs = self.CS.out
    now = self._now if now_nanos is None else now_nanos
    self.CC.inhibited = not (self._clear and self._now <= now <= self._oldest + WRX_INPUT_TIMEOUT_NS)
    independent = (self.mads_active and self.lateral_allowed and c.latActive and not c.longActive and not c.cruiseControl.cancel and
                   not self.CC.inhibited and not cs.blockPcmEnable and cs.cruiseState.available and self.brake_mode in (0, 1, 2))
    self.CC.standby = (independent and not cs.cruiseState.enabled and not c.enabled and
                       (not cs.brakePressed or (self.brake_mode == 0 and self._holding)))
    result = super().apply(c, now)
    # A brake-driven ACC drop can retain an independent session only after
    # a real request. An intervening non-steering tick cannot start one.
    issued = next((bool(data[1] & 0x10) for addr, data, bus in result[1] if addr == 0x124 and bus == CanBus.main), self._holding)
    acc = cs.cruiseState.enabled and c.enabled and not cs.brakePressed and cs.gearShifter == Gear.drive
    self._holding = issued and independent and (acc or self.CC.standby)
    return result

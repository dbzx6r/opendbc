import itertools
import math
import unittest

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.lateral import MAX_LATERAL_ACCEL
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.carstate import CarState
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus, CarControllerParams, SubaruFlags
from opendbc.car.vehicle_model import VehicleModel


class TestSubaruFingerprint(unittest.TestCase):
  def test_wrx_2024_manual_capture(self):
    # Diagnostic responses from the stationary 2024 6MT. The alternate
    # camera query is logged separately and is not a matching identifier.
    ecu = structs.CarParams.Ecu
    firmware = [
      structs.CarParams.CarFw(brand="subaru", ecu=ecu.fwdCamera, address=0x787, bus=0, fwVersion=bytes.fromhex("0b210801350000000000")),
      structs.CarParams.CarFw(brand="subaru", ecu=ecu.fwdCamera, address=0x787, bus=0, fwVersion=bytes.fromhex("20020e"), logging=True),
      structs.CarParams.CarFw(brand="subaru", ecu=ecu.abs, address=0x7b0, bus=1, fwVersion=bytes.fromhex("a420244200")),
      structs.CarParams.CarFw(brand="subaru", ecu=ecu.engine, address=0x7a2, bus=1, fwVersion=bytes.fromhex("fd2cb07007")),
    ]
    platform = CAR.SUBARU_WRX_2024
    assert match_fw_to_car(firmware, "", log=False) == (True, {platform})
    donor = [structs.CarParams.CarFw(brand="subaru", ecu=kind, address=addr, fwVersion=versions[0])
             for (kind, addr, _), versions in FW_VERSIONS[CAR.SUBARU_WRX_2026].items()]
    assert match_fw_to_car(donor, "", log=False) == (True, {CAR.SUBARU_WRX_2026})
    assert match_fw_to_car([fw for fw in donor if fw.ecu != ecu.engine], "", log=False) == (True, {CAR.SUBARU_WRX_2026})
    mixed = [firmware[0], *(fw for fw in donor if fw.ecu != ecu.fwdCamera)]
    assert not match_fw_to_car(mixed, "", allow_fuzzy=False, log=False)[1]

    fp = gen_empty_fingerprint()
    for release in (False, True):
      donor_cp = CarInterface.get_params(CAR.SUBARU_WRX_2026, fp, donor, alpha_long=False, is_release=release, docs=False)
      assert donor_cp.dashcamOnly == release
      wrx_cp = CarInterface.get_params(platform, fp, firmware, alpha_long=False, is_release=release, docs=False)
      assert wrx_cp.dashcamOnly == release
    mixed_cp = CarInterface.get_params(CAR.SUBARU_WRX_2026, fp, mixed, alpha_long=False, is_release=False, docs=False)
    assert mixed_cp.dashcamOnly
    cp = CarInterface.get_params(platform, fp, firmware, alpha_long=False, is_release=False, docs=False)
    assert cp.transmissionType == structs.CarParams.TransmissionType.manual
    assert not cp.dashcamOnly
    # Reproduce a 2024 startup with camera, logging-only camera response and ABS.
    no_engine = [fw for fw in firmware if fw.ecu != ecu.engine]
    assert match_fw_to_car(no_engine, "", log=False) == (True, {platform})
    for release in (False, True):
      matched = CarInterface.get_params(platform, fp, no_engine, alpha_long=False, is_release=release, docs=False)
      assert matched.transmissionType == structs.CarParams.TransmissionType.manual
      assert matched.dashcamOnly == release

    wrong_engine = [fw for fw in donor if fw.ecu == ecu.engine]
    for other in (no_engine[1:], no_engine[:-1], no_engine + wrong_engine):
      assert platform not in match_fw_to_car(other, "", allow_fuzzy=False, log=False)[1]
      assert CarInterface.get_params(platform, fp, other, alpha_long=False, is_release=False, docs=False).dashcamOnly
    tcm = structs.CarParams.CarFw(brand="subaru", ecu=ecu.transmission)
    for other in (firmware + donor, firmware + [tcm], no_engine + [tcm]):
      assert CarInterface.get_params(platform, fp, other, alpha_long=False, is_release=False, docs=False).dashcamOnly
    fp[CanBus.alt][0x48] = 8
    for versions in (firmware, no_engine):
      conflicting = CarInterface.get_params(platform, fp, versions, alpha_long=False, is_release=False, docs=False)
      assert conflicting.transmissionType == structs.CarParams.TransmissionType.unknown
      assert conflicting.dashcamOnly

    ci = CarInterface(cp)
    ci.update([])
    packer = CANPacker(DBC[platform][Bus.pt])
    for i, (clutch, neutral) in enumerate(((False, False), (True, False), (True, True), (True, False), (False, False)), 1):
      messages = [
        packer.make_can_msg("Throttle", CanBus.main, {"Neutral": neutral}),
        packer.make_can_msg("Cruise_Status", CanBus.alt, {"Clutch_Depressed": clutch}),
        packer.make_can_msg("Dashlights", CanBus.main, {"LEFT_BLINKER": i == 1, "RIGHT_BLINKER": i == 2}),
        packer.make_can_msg("ES_DashStatus", CanBus.camera, {"Cruise_On": i >= 3}),
        packer.make_can_msg("ES_LKAS_State", CanBus.camera, {"LKAS_Dash_State": int(i >= 3)}),
      ]
      cs = ci.update([(i * 50_000_000, messages)])
      assert cs.carNotReady == clutch
      assert cs.gearShifter == (structs.CarState.GearShifter.neutral if neutral else structs.CarState.GearShifter.unknown)
      assert cs.cruiseState.available == (i >= 3) and not cs.cruiseState.enabled
      assert not cs.buttonEvents
      if i == 1:
        assert cs.leftBlinker
      if i == 2:
        assert cs.rightBlinker

  @staticmethod
  def _wrx_2024_engagement_check():
    platform = CAR.SUBARU_WRX_2024
    fw = [structs.CarParams.CarFw(brand="subaru", ecu=kind, address=addr, fwVersion=versions[0])
          for (kind, addr, _), versions in FW_VERSIONS[platform].items()]
    cp = CarInterface.get_params(platform, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
    ci = CarInterface(cp)
    ci.update([])
    dbc = DBC[platform][Bus.pt]
    packer = CANPacker(dbc)
    output = CANParser(dbc, [("ES_LKAS_ANGLE", 50), ("ES_LKAS_State", 10)], CanBus.main)
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.steeringAngleDeg = 1
    now = 0

    def check(active, expect, *, speed=72, main=True, clutch=False, neutral=False, brake=False, fault=False,
              missing=None, direction=1, reverse=False, cancel=False, pedal=0, step_ms=50):
      nonlocal now
      now += step_ms * 1_000_000
      values = {
        "WRX_Direction": {f"State_{i}": direction for i in range(1, 5)},
        "BodyInfo": {"WRX_Reverse": reverse},
        "ES_Status": {"Cruise_Activated": active},
        "ES_Brake": {"Cruise_Activated": True},  # must not authorize steering
        "ES_DashStatus": {"Cruise_On": main},
        "Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), speed),
        "Cruise_Status": {"Clutch_Depressed": clutch},
        "Throttle": {"Neutral": neutral, "Throttle_Pedal": pedal},
        "Brake_Status": {"Brake": brake},
        "ES_Distance": {"Cruise_Fault": fault, "Cruise_Cancel": cancel},
      }
      msgs = [packer.make_can_msg(state.name, parser.bus, values.get(state.name, {}))
              for parser in ci.can_parsers.values() for state in parser.message_states.values() if state.name != missing]
      cs = ci.update([(now, msgs)])
      assert cs.cruiseState.enabled == active
      assert (cs.gearShifter == structs.CarState.GearShifter.drive) == (expect and not clutch and not neutral)
      if neutral:
        assert cs.gearShifter == structs.CarState.GearShifter.neutral
      assert cs.carNotReady == clutch
      assert cs.blockPcmEnable == (active and not expect)
      # Force a stale latActive command even after an inhibit and inspect the wire request.
      _, sends = ci.apply(cc.as_reader(), now)
      ci.apply(cc.as_reader(), now + 10_000_000)
      output.update([(now, sends)])
      request = expect and (clutch or not neutral)
      assert output.vl_all["ES_LKAS_ANGLE"]["LKAS_Request"] == [int(request)]
      dash = output.vl_all["ES_LKAS_State"]["LKAS_Dash_State"]
      if any(addr == 0x322 for addr, _, _ in sends):
        assert dash == [2 if request else 0]
      assert all(addr != 0x221 for addr, _, _ in sends)

    return check

  def test_wrx_2024_eyesight_engagement(self):
    check = self._wrx_2024_engagement_check()
    check(True, False)  # started with cruise already active
    check(False, False)
    check(True, False, clutch=True)
    check(True, False)
    check(False, False)
    check(True, True)
    for tick in range(33):
      check(True, True, clutch=True, neutral=8 <= tick < 11)
    check(True, True)
    check(False, False)
    check(True, True)
    for _ in range(60):
      check(True, True, clutch=True)
    check(True, False, clutch=True)
    check(True, False)
    for reason in ({"neutral": True}, {"brake": True}, {"fault": True}, {"main": False}, {"speed": 20},
                   {"clutch": True, "cancel": True}, {"clutch": True, "reverse": True}, {"clutch": True, "direction": 3}, {"clutch": True, "direction": 0}):
      check(False, False)
      check(True, True)
      check(True, False, **reason)
      check(True, False)  # no automatic re-entry
    check(False, False)
    check(True, False, speed=30)  # below ACC set speed in km/h
    check(False, False)
    check(True, True)
    check(True, True, speed=30)  # still above the ACC cancellation speed
    for name in ("Cruise_Status", "WRX_Direction", "BodyInfo"):
      check(False, False)
      check(True, True)
      for _ in range(3):
        check(True, True, missing=name)
      check(True, False, missing=name)
      check(True, False)

  def test_wrx_2024_double_clutch(self):
    check = self._wrx_2024_engagement_check()
    check(False, False)
    check(True, True)
    # Recorded 5 -> 4 shifts. The driver releases the clutch in neutral
    # during the throttle blip, then presses it again to select fourth.
    for gap_ms in (101, 50):
      check(True, True, clutch=True)
      check(True, True, clutch=True, neutral=True)
      check(True, True, neutral=True, pedal=74)
      check(True, True, clutch=True, neutral=True, step_ms=gap_ms)
      check(True, True, clutch=True)
      check(True, True)
    # A single shift budget includes both pedal presses.
    for tick in range(60):
      check(True, True, clutch=tick != 15, neutral=10 <= tick < 20)
    check(True, False, clutch=True)
    check(True, False)
    for reason in ({"brake": True}, {"cancel": True}, {"fault": True}, {"main": False}, {"direction": 0},
                   {"neutral": False}, {"step_ms": 150}, {"clutch": True, "step_ms": 150}):
      check(False, False)
      check(True, True)
      check(True, True, clutch=True, neutral=True)
      check(True, True, neutral=True)
      check(True, False, **({"neutral": True} | reason))
      check(True, False, clutch=True)
      check(True, False)

  def test_wrx_2024_shift_boundaries(self):
    check = self._wrx_2024_engagement_check()
    for double_clutch, final_ms, expect in ((False, 50, True), (True, 49, True), (True, 50, False)):
      check(False, False)
      check(True, True)
      for tick in range(60):
        check(True, True, clutch=not (double_clutch and tick == 15), neutral=10 <= tick < 20)
      check(True, expect, step_ms=final_ms)  # return at 2.999 or 3.000 s
    check(False, False)
    check(True, True)
    check(True, True, clutch=True, neutral=True)
    check(True, True, neutral=True)
    check(True, True, clutch=True, neutral=True, step_ms=149)
    check(True, False, neutral=True)  # no second gap
    check(True, False)
    check(False, False)
    check(True, True)
    check(True, True, clutch=True)
    check(True, False, neutral=True)  # neutral only observed after release
    check(True, False)

  def test_wrx_shift_with_cruise_still_active(self):
    # Reproduce the 625 control ticks after clutch-in at 25 mph. A delayed
    # disengagement or stale lateral request must not inject ES_Distance.
    for platform in (CAR.SUBARU_WRX_2024, CAR.SUBARU_WRX_2026):
      fw = [structs.CarParams.CarFw(brand="subaru", ecu=kind, address=addr, fwVersion=versions[0])
            for (kind, addr, _), versions in FW_VERSIONS[platform].items()]
      cp = CarInterface.get_params(platform, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
      ci = CarInterface(cp)
      ci.update([])
      ci.CS.out = structs.CarState(canValid=True, gearShifter="drive", vEgo=11, vEgoRaw=11)
      ci.CS.out.cruiseState.enabled = True
      ci.CS.out.cruiseState.available = True
      cc = structs.CarControl(latActive=True, enabled=False)
      cc.cruiseControl.cancel = True
      for tick in range(625):
        ci.CS.out.carNotReady = tick < 165
        _, frames = ci.apply(cc.as_reader(), (tick + 1) * 10_000_000)
        assert all(bus != CanBus.alt and addr != 0x221 for addr, _, bus in frames)
        assert all(not (data[1] & 0x10) for addr, data, _ in frames if addr == 0x124)

  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruAngleLimits(unittest.TestCase):
  def setUp(self):
    cp = get_safety_CP()
    self.limits = CarControllerParams(cp)
    self.vm = VehicleModel(cp)

  def make_angle_controller(self, speed):
    platform = CAR.SUBARU_WRX_2026
    fw = [structs.CarParams.CarFw(brand="subaru", ecu=kind, address=addr, fwVersion=versions[0])
          for (kind, addr, _), versions in FW_VERSIONS[platform].items()]
    cp = CarInterface.get_params(platform, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
    assert not cp.dashcamOnly
    ci = CarInterface(cp)
    ci.update([])
    ci.CS.out = structs.CarState(vEgo=speed, vEgoRaw=speed)
    return ci

  def test_angle_filter_speed_schedule(self):
    for speed, tau in ((0.0, 0.3), (5.0, 0.3), (7.5, 0.2), (10.0, 0.1), (15.0, 0.05), (20.0, 0.0), (25.0, 0.0)):
      with self.subTest(speed=speed):
        ci = self.make_angle_controller(speed)
        cc = structs.CarControl(latActive=True)
        cc.actuators.steeringAngleDeg = 0.1
        actuators, _ = ci.CC.update(cc.as_reader(), ci.CS, 0)
        self.assertAlmostEqual(actuators.steeringAngleDeg, 0.1 * 0.01 / (tau + 0.01))

  def test_lateral_accel_limit(self):
    commanded_accel = 6.0  # m/s^2
    for speed in np.arange(2.0, 40.5, 0.5).tolist():
      for sign in (1, -1):
        with self.subTest(kmh=round(speed * 3.6), turn="left" if sign > 0 else "right"):
          ci = self.make_angle_controller(speed)
          vm_car = VehicleModel(ci.CP)
          requested = sign * math.degrees(vm_car.get_steer_from_curvature(commanded_accel / speed ** 2, speed, 0.0))

          cc = structs.CarControl(latActive=True)
          cc.actuators.steeringAngleDeg = requested

          worst = 0.0
          for _ in range(600):
            actuators, _ = ci.CC.update(cc.as_reader(), ci.CS, 0)
            curvature = self.vm.calc_curvature(math.radians(actuators.steeringAngleDeg), speed, 0.0)
            worst = max(worst, abs(curvature) * speed ** 2)

          self.assertLessEqual(worst, MAX_LATERAL_ACCEL + 1e-3)

class TestSubaruCruiseState(unittest.TestCase):
  def test_angle_cruise_uses_es_status(self):
    for platform in CAR:
      if not platform.config.flags & SubaruFlags.MANUAL:
        continue
      cp = CarInterface.get_non_essential_params(platform)
      cs = CarState(cp)
      parsers = cs.get_can_parsers(cp)
      cruise_parser = parsers[Bus.alt if cp.flags & SubaruFlags.GLOBAL_GEN2 else Bus.cam]
      brake_parser = parsers[Bus.alt if cp.flags & SubaruFlags.GLOBAL_GEN2 else Bus.pt]
      for brake_pressed, status, brake_status in itertools.product((False, True), repeat=3):
        with self.subTest(platform=platform, brake=brake_pressed, status=status, es_brake=brake_status):
          brake_parser.vl["Brake_Status"]["Brake"] = brake_pressed
          cruise_parser.vl["ES_Status"]["Cruise_Activated"] = status
          cruise_parser.vl["ES_Brake"]["Cruise_Activated"] = brake_status
          self.assertEqual(cs.update(parsers).cruiseState.enabled, status)

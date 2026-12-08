import math
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.lateral import MAX_LATERAL_ACCEL, MAX_LATERAL_JERK
from opendbc.car.subaru.carcontroller import wrx_angle_limit_model
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"

  def test_wrx_manual_firmware(self):
    ecu = structs.CarParams.Ecu
    fw = FW_VERSIONS[CAR.SUBARU_WRX_2026]
    abs_fw, = fw[(ecu.abs, 0x7b0, None)]
    engine_fw, = fw[(ecu.engine, 0x7a2, None)]
    abs_ecu = structs.CarParams.CarFw(brand="subaru", ecu=ecu.abs, address=0x7b0, fwVersion=abs_fw)
    engine_ecu = structs.CarParams.CarFw(brand="subaru", ecu=ecu.engine, address=0x7a2, fwVersion=engine_fw)
    for camera_fw in fw[(ecu.fwdCamera, 0x787, None)]:
      camera = structs.CarParams.CarFw(brand="subaru", ecu=ecu.fwdCamera, address=0x787, fwVersion=camera_fw)
      for ecus in ([camera, abs_ecu], [camera, abs_ecu, engine_ecu]):
        assert match_fw_to_car(ecus, "", log=False) == (True, {CAR.SUBARU_WRX_2026})

      assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([camera, engine_ecu], "", log=False)[1]
      unknown_engine = structs.CarParams.CarFw(brand="subaru", ecu=ecu.engine, address=0x7a2, fwVersion=b"other")
      assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([camera, abs_ecu, unknown_engine], "", log=False)[1]

    assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([abs_ecu], "", log=False)[1]
    # A different camera cannot be an exact match, even when engine and ABS match.
    unknown_camera = structs.CarParams.CarFw(brand="subaru", ecu=ecu.fwdCamera, address=0x787, fwVersion=b"other")
    assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([unknown_camera, abs_ecu, engine_ecu], "", allow_fuzzy=False, log=False)[1]


class TestSubaruWrxManual(unittest.TestCase):
  def setUp(self):
    self.car = CAR.SUBARU_WRX_2026
    self.fw = [structs.CarParams.CarFw(brand="subaru", ecu=ecu, address=address, fwVersion=versions[0])
               for (ecu, address, _), versions in FW_VERSIONS[self.car].items()]

  def test_dashcam_only(self):
    fingerprint = gen_empty_fingerprint()
    for release in (False, True):
      cp = CarInterface.get_params(self.car, fingerprint, self.fw, alpha_long=True, is_release=release, docs=False)
      assert cp.dashcamOnly
      CarInterface.get_params_sp(cp, self.car, fingerprint, self.fw, alpha_long=True, is_release_sp=release, docs=False)
      assert cp.dashcamOnly
      assert cp.transmissionType == structs.CarParams.TransmissionType.manual
      self.assertAlmostEqual(cp.minSteerSpeed, 5.0 * CV.MPH_TO_MS, places=6)
      assert not cp.autoResumeSng
      assert not cp.alphaLongitudinalAvailable
      assert not cp.openpilotLongitudinalControl

  def test_unverified_transmission(self):
    tcm = structs.CarParams.CarFw(brand="subaru", ecu=structs.CarParams.Ecu.transmission, address=0x7a3, fwVersion=b"other")
    other_camera = structs.CarParams.CarFw(brand="subaru", ecu=structs.CarParams.Ecu.fwdCamera, address=0x787, fwVersion=b"other")
    auto_can = gen_empty_fingerprint()
    auto_can[CanBus.main][0x48] = 8
    without_camera = [fw for fw in self.fw if fw.ecu != structs.CarParams.Ecu.fwdCamera]
    for fingerprint, fw in ((gen_empty_fingerprint(), [*self.fw, tcm]), (auto_can, self.fw), (gen_empty_fingerprint(), without_camera),
                            (gen_empty_fingerprint(), [*self.fw, other_camera])):
      cp = CarInterface.get_params(self.car, fingerprint, fw, alpha_long=False, is_release=False, docs=False)
      assert cp.dashcamOnly
      assert cp.transmissionType == structs.CarParams.TransmissionType.unknown

  def test_manual_car_state(self):
    cp = CarInterface.get_params(self.car, gen_empty_fingerprint(), self.fw, alpha_long=False, is_release=False, docs=False)
    ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, self.car))
    packer = CANPacker(DBC[self.car][Bus.pt])
    ci.update([])  # subscribe to the signals requested by CarState
    for sample, engaged in enumerate((True, False), start=1):
      messages = [
        packer.make_can_msg("ES_Status", CanBus.alt, {"Cruise_Activated": engaged}),
        packer.make_can_msg("ES_Brake", CanBus.alt, {"Cruise_Activated": not engaged}),
      ]
      cs, _ = ci.update([(sample * 50_000_000, messages)])
      assert cs.cruiseState.enabled == engaged
      assert cs.gearShifter == structs.CarState.GearShifter.unknown

    assert "Transmission" not in ci.can_parsers[Bus.pt].vl
    assert "Brake_Pedal" not in ci.can_parsers[Bus.pt].vl
    assert "CruiseControl" not in ci.can_parsers[Bus.alt].vl

  def make_wrx_interface(self, firmware):
    cp = CarInterface.get_params(self.car, gen_empty_fingerprint(), firmware, alpha_long=False, is_release=False, docs=False)
    ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, self.car))
    ci.update([])
    return ci

  def test_angle_command_tracking(self):
    ci = self.make_wrx_interface(self.fw)
    ci.CS.out = structs.CarState(vEgo=12.0, vEgoRaw=12.0, steeringAngleDeg=2.0)
    cc = structs.CarControl()
    cc.actuators.torque = 1.0
    parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
    frame = 0
    # Exercise lateral permission independently of ACC and the lead display.
    for active, target in ((False, 50.0), (True, -4.0), (True, 4.0), (False, -50.0)):
      cc.latActive = active
      cc.actuators.steeringAngleDeg = target
      for _ in range(300):
        nanos = (frame + 1) * 10_000_000
        out, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), nanos)
        assert out.torque == 0 and out.torqueOutputCan == 0
        if frame % 2 == 0:
          (command,) = sends
          assert command[0] == parser.dbc.name_to_msg["ES_LKAS_ANGLE"].address
          assert command[2] == CanBus.main
          parser.update([(nanos, sends)])
          signals = parser.vl["ES_LKAS_ANGLE"]
          assert bool(signals["LKAS_Request"]) == active
          assert signals["SET_3"] == 3
          self.assertAlmostEqual(signals["LKAS_Output"], out.steeringAngleDeg, delta=0.0051)
        else:
          assert sends == []
        frame += 1
      self.assertAlmostEqual(out.steeringAngleDeg, target if active else ci.CS.out.steeringAngleDeg, places=3)

  def test_angle_limits(self):
    reference = wrx_angle_limit_model()
    self.assertAlmostEqual(reference.l, 2.67, places=6)
    self.assertAlmostEqual(reference.sR, 13.0)
    self.assertAlmostEqual(calc_slip_factor(reference), -0.0006281955319491566, places=9)
    for speed in (3.0, 10.0, 25.0, 40.0):
      for sign in (-1, 1):
        with self.subTest(speed=speed, sign=sign):
          ci = self.make_wrx_interface(self.fw)
          wrx = VehicleModel(ci.CP)
          ci.CS.out = structs.CarState(vEgo=speed, vEgoRaw=speed)
          cc = structs.CarControl(latActive=True)
          cc.actuators.steeringAngleDeg = sign * 400.0
          previous_angle = previous_accel = 0.0
          for frame in range(300):
            out, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), frame * 10_000_000)
            if sends:
              angle = out.steeringAngleDeg
              accel = wrx.calc_curvature(math.radians(angle), speed, 0.0) * speed ** 2
              assert abs(angle) <= 190 and abs(angle - previous_angle) <= 5.001
              assert abs(accel) <= MAX_LATERAL_ACCEL + 0.001
              assert abs(accel - previous_accel) / (2 * DT_CTRL) <= MAX_LATERAL_JERK + 0.001
              previous_angle, previous_accel = angle, accel
          assert previous_angle * sign > 0
          if speed == 3.0:
            self.assertAlmostEqual(previous_angle, sign * 190.0)

  def test_infeasible_angle_handoff(self):
    ci = self.make_wrx_interface(self.fw)
    cc = structs.CarControl(latActive=True).as_reader()
    parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
    for frame, (measured, expected_request) in enumerate(((80, False), (80, False), (80, False), (0, False), (0, False), (0, False), (0, True))):
      ci.CS.out = structs.CarState(vEgo=30.0, vEgoRaw=30.0, steeringAngleDeg=measured)
      nanos = (frame + 1) * 10_000_000
      _, sends = ci.apply(cc, structs.CarControlSP(), nanos)
      if sends:
        parser.update([(nanos, sends)])
        assert bool(parser.vl["ES_LKAS_ANGLE"]["LKAS_Request"]) == expected_request
        self.assertAlmostEqual(parser.vl["ES_LKAS_ANGLE"]["LKAS_Output"], measured, places=2)

  def test_saturated_measurement_never_enables(self):
    # A disable request may arrive on a control tick with no steering transmission.
    for inactive_ticks in (0, 1, 2):
      for sign in (-1, 1):
        with self.subTest(inactive_ticks=inactive_ticks, sign=sign):
          ci = self.make_wrx_interface(self.fw)
          cc = structs.CarControl()
          parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
          for frame, absolute_angle in enumerate([0.0] + [300.0] * 11 + [15.0] * 3):
            cc.latActive = not (1 <= frame < 1 + inactive_ticks)
            measured = sign * absolute_angle
            ci.CS.out = structs.CarState(vEgo=3.0, vEgoRaw=3.0, steeringAngleDeg=measured)
            nanos = (frame + 1) * 10_000_000
            _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), nanos)
            if sends:
              parser.update([(nanos, sends)])
              signals = parser.vl["ES_LKAS_ANGLE"]
              assert bool(signals["LKAS_Request"]) == (frame in (0, 14))
              if 0 < frame < 12:
                self.assertAlmostEqual(signals["LKAS_Output"], sign * 190.0)
              if frame >= 12:
                assert abs(signals["LKAS_Output"] - measured) <= 5.01

  def test_disengage_between_steering_transmissions(self):
    for interruption in ("latActive", "steeringAngleDeg", "vEgo", "vEgoRaw"):
      with self.subTest(interruption=interruption):
        ci = self.make_wrx_interface(self.fw)
        cc = structs.CarControl()
        parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
        # The driver turns the wheel after the first active transmission. A one-tick
        # disable, sensor loss or speed drop must reach the bus before a new handoff.
        for frame, measured in enumerate((0.0, 0.0, 30.0, 30.0, 30.0)):
          cc.latActive = not (interruption == "latActive" and frame == 1)
          ci.CS.out = structs.CarState(vEgo=3.0, vEgoRaw=3.0, steeringAngleDeg=measured)
          if frame == 1 and interruption != "latActive":
            value = float("nan") if interruption == "steeringAngleDeg" else ci.CP.minSteerSpeed - 0.01
            setattr(ci.CS.out, interruption, value)
          cc.actuators.steeringAngleDeg = measured
          nanos = (frame + 1) * 10_000_000
          _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), nanos)
          if frame % 2 == 0:
            parser.update([(nanos, sends)])
            assert bool(parser.vl["ES_LKAS_ANGLE"]["LKAS_Request"]) == (frame != 2)
            self.assertAlmostEqual(parser.vl["ES_LKAS_ANGLE"]["LKAS_Output"], measured)
          else:
            assert sends == []

  def test_min_steer_speed(self):
    for filtered_offset in (-0.01, 0.0, 0.01):
      for raw_offset in (-0.01, 0.0, 0.01):
        with self.subTest(filtered_offset=filtered_offset, raw_offset=raw_offset):
          ci = self.make_wrx_interface(self.fw)
          minimum = ci.CP.minSteerSpeed
          ci.CS.out = structs.CarState(vEgo=minimum + filtered_offset, vEgoRaw=minimum + raw_offset, steeringAngleDeg=-2.0)
          cc = structs.CarControl(latActive=True)
          cc.actuators.steeringAngleDeg = 2.0
          _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), 10_000_000)
          (command,) = sends
          parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
          assert command[0] == parser.dbc.name_to_msg["ES_LKAS_ANGLE"].address
          parser.update([(10_000_000, sends)])
          signals = parser.vl["ES_LKAS_ANGLE"]
          allowed = filtered_offset > 0 and raw_offset > 0
          assert bool(signals["LKAS_Request"]) == allowed
          if allowed:
            assert signals["LKAS_Output"] > ci.CS.out.steeringAngleDeg
          else:
            self.assertAlmostEqual(signals["LKAS_Output"], ci.CS.out.steeringAngleDeg)

  def test_invalid_inputs_and_steering_faults(self):
    for field in ("vEgo", "vEgoRaw", "steeringAngleDeg", "target"):
      for value in (float("nan"), float("inf"), float("-inf")):
        with self.subTest(field=field, value=value):
          ci = self.make_wrx_interface(self.fw)
          ci.CS.out = structs.CarState(vEgo=10, vEgoRaw=10, steeringAngleDeg=2)
          cc = structs.CarControl(latActive=True)
          if field == "target":
            cc.actuators.steeringAngleDeg = value
          else:
            setattr(ci.CS.out, field, value)
          _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), 10_000_000)
          if field == "steeringAngleDeg":
            assert sends == []
          else:
            parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
            parser.update([(10_000_000, sends)])
            assert not parser.vl["ES_LKAS_ANGLE"]["LKAS_Request"]
            assert parser.vl["ES_LKAS_ANGLE"]["LKAS_Output"] == 2.0

    for field in ("standstill", "steerFaultTemporary", "steerFaultPermanent"):
      with self.subTest(field=field):
        ci = self.make_wrx_interface(self.fw)
        ci.CS.out = structs.CarState(vEgo=10, vEgoRaw=10, steeringAngleDeg=2, **{field: True})
        cc = structs.CarControl(latActive=True)
        _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), 10_000_000)
        parser = CANParser(DBC[self.car][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.main)
        parser.update([(10_000_000, sends)])
        assert not parser.vl["ES_LKAS_ANGLE"]["LKAS_Request"]
        assert parser.vl["ES_LKAS_ANGLE"]["LKAS_Output"] == 2.0

  def test_unknown_wrx_and_torque_subaru(self):
    cc = structs.CarControl(latActive=True)
    cc.actuators.torque = 0.5
    unknown = self.make_wrx_interface([])
    _, sends = unknown.apply(cc.as_reader(), structs.CarControlSP(), 0)
    assert sends == []

    car = CAR.SUBARU_OUTBACK
    cp = CarInterface.get_non_essential_params(car)
    ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, car))
    ci.update([])
    out, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
    assert out.torque > 0
    parser = CANParser(DBC[car][Bus.pt], [("ES_LKAS", 50), ("ES_LKAS_ANGLE", 50)], CanBus.main)
    parser.update([(10_000_000, sends)])
    assert parser.vl["ES_LKAS"]["LKAS_Request"]
    assert not parser.vl_all["ES_LKAS_ANGLE"]["LKAS_Request"]

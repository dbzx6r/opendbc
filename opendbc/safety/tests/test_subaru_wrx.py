from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruSafetyFlags
from opendbc.safety.tests import common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP


class TestSubaruWrxAngleBench(common.SafetyTestBase):
  SAFETY_MODEL = structs.CarParams.SafetyModel.noOutput
  DBC = DBC[CAR.SUBARU_WRX_2026][Bus.pt]

  def fill_feedback(self, speed_mmps, angle_centideg=0):
    for _ in range(common.MAX_SAMPLE_VALS):
      self.safety.wrx_test_angle_feedback(speed_mmps, angle_centideg)

  def test_permission_and_speed_floor(self):
    allowed = self.safety.wrx_test_angle_allowed
    self.safety.set_controls_allowed_lateral(True)
    assert not allowed(0, True)  # no wheel-speed observations
    self.fill_feedback(2235)  # 5 mph is 2235.2 mm/s
    assert not allowed(0, True)
    for _ in range(common.MAX_SAMPLE_VALS - 1):
      self.safety.wrx_test_angle_feedback(2236, 0)
      assert not allowed(0, True)
    self.safety.wrx_test_angle_feedback(2236, 0)
    assert allowed(0, True)
    self.safety.set_controls_allowed_lateral(False)
    assert not allowed(0, True)  # zero angle still requests steering
    self.safety.set_controls_allowed(True)
    assert allowed(0, True)
    self.safety.wrx_test_angle_feedback(2235, 0)
    assert not allowed(0, True)

  def test_angle_limits_and_inactive_tracking(self):
    allowed = self.safety.wrx_test_angle_allowed
    self.safety.set_controls_allowed_lateral(True)
    for sign in (-1, 1):
      self.fill_feedback(25000)
      self.safety.set_desired_angle_last(0)
      assert allowed(sign, True)
      assert not allowed(sign * 500, True)  # below absolute angle limit, excessive step at speed
      self.safety.set_desired_angle_last(sign * 10000)
      assert not allowed(sign * 10000, True)  # zero step, excessive lateral acceleration

      self.fill_feedback(3000)
      self.safety.set_desired_angle_last(sign * 19000)
      assert allowed(sign * 19000, True)
      assert not allowed(sign * 19001, True)

      self.fill_feedback(0, sign * 2000)
      assert allowed(sign * 2000, False)
      assert not allowed(sign * 2010, False)

  def test_command_burst(self):
    self.safety.set_controls_allowed_lateral(True)
    self.fill_feedback(12000)
    self.safety.set_timer(0)
    assert self.safety.wrx_test_angle_allowed(0, True)
    # Even zero-angle requests cannot be sent a second's worth at a single timestamp.
    assert not all(self.safety.wrx_test_angle_allowed(0, True) for _ in range(50))

  def test_controller_frames_against_c_checker(self):
    car = CAR.SUBARU_WRX_2026
    firmware = [structs.CarParams.CarFw(brand="subaru", ecu=ecu, address=address, fwVersion=versions[0])
                for (ecu, address, _), versions in FW_VERSIONS[car].items()]
    cp = CarInterface.get_params(car, gen_empty_fingerprint(), firmware, alpha_long=False, is_release=True, docs=False)
    assert cp.dashcamOnly
    for speed in (3, 12, 30):
      with self.subTest(speed=speed):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed_lateral(True)
        assert not self.safety.get_controls_allowed()
        ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, car))
        ci.update([])
        ci.CS.out = structs.CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=0)
        parser = CANParser(self.DBC, [("ES_LKAS_ANGLE", 50)], CanBus.main)
        self.fill_feedback(speed * 1000)
        frame = 0
        for target in (None, 300, -300, None):
          cc = structs.CarControl(latActive=target is not None)
          cc.actuators.steeringAngleDeg = target or 0
          for _ in range(240):
            nanos = (frame + 1) * 10_000_000
            self.safety.set_timer(nanos // 1000)
            _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), nanos)
            if frame % 2 == 0:
              self.safety.wrx_test_angle_feedback(speed * 1000, 0)
              (command,) = sends
              addr, data, bus = command
              parser.update([(nanos, sends)])
              signals = parser.vl["ES_LKAS_ANGLE"]
              active = bool(signals["LKAS_Request"])
              centideg = round(signals["LKAS_Output"] * 100)
              assert active == cc.latActive
              assert self.safety.wrx_test_angle_allowed(centideg, active), (speed, frame, centideg)
              assert not self._tx(libsafety_py.make_CANPacket(addr, bus, data))
            else:
              assert not sends
            frame += 1
          if target:
            assert target * centideg > 0  # controller actually steered in each requested direction

  def test_device_hooks_reject_wrx_angle(self):
    model = structs.CarParams.SafetyModel
    configs = ((model.noOutput, 0), (model.subaru, 0), (model.subaru, SubaruSafetyFlags.GEN2),
               (model.subaruPreglobal, 0), (model.subaruPreglobal, SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE))
    release = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(release=True))
    for safety in (self.safety, release):
      for safety_model, param in configs:
        for param_sp in (0, SubaruSafetyFlagsSP.STOP_AND_GO):
          with self.subTest(release=safety is release, model=safety_model, param=param, param_sp=param_sp):
            safety.set_current_safety_param_sp(param_sp)
            status = safety.set_safety_hooks(safety_model, param)
            if safety is release and safety_model == model.subaruPreglobal:
              assert status == -1  # preglobal hooks are available only in debug builds
              continue
            assert status == 0
            safety.init_tests()
            safety.set_controls_allowed(True)
            safety.set_controls_allowed_lateral(True)
            if safety_model == model.subaru:
              # Confirm that these hooks can distinguish the allowed neutral torque frame.
              neutral = self.packer.make_can_msg_safety("ES_LKAS", CanBus.main, {"LKAS_Output": 0, "LKAS_Request": False})
              assert safety.safety_tx_hook(neutral)
            for bus in (CanBus.main, CanBus.alt, CanBus.camera):
              for request in (False, True):
                packet = self.packer.make_can_msg_safety("ES_LKAS_ANGLE", bus, {"LKAS_Output": 1.0, "LKAS_Request": request, "SET_3": 3})
                assert not safety.safety_tx_hook(packet)

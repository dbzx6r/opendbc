#!/usr/bin/env python3
import enum
import unittest

import numpy as np

from opendbc.car import gen_empty_fingerprint
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.values import CAR, CarControllerParams, SubaruSafetyFlags
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.wrx_cruise import WrxCruiseSwitch
from opendbc.car.structs import CarParams, CarControl, CarState
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE as ALT
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from functools import partial


class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_LKAS_ANGLE     = 0x124
  ES_Distance       = 0x221
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  WRX_ES_Alerts     = 0x3c4


SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus, lkas_msg=SubaruMsg.ES_LKAS):
  return [[lkas_msg,                    SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def fwd_blacklisted_addr(lkas_msg=SubaruMsg.ES_LKAS):
  return {SUBARU_CAM_BUS: [lkas_msg, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)


class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)


class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 40
  MAX_RATE_DOWN = 40
  MAX_TORQUE_LOOKUP = [0], [1000]


class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)


class TestSubaruAngleSafetyBase(TestSubaruSafetyBase, common.AngleSteeringSafetyTest):
  STEER_ANGLE_MAX = 190
  DEG_TO_CAN = 100

  ANGLE_RATE_BP = None
  ANGLE_RATE_UP = None
  ANGLE_RATE_DOWN = None

  LATERAL_FREQUENCY = 50

  def setUp(self):
    self.cnt_angle_cmd = 0
    super().setUp()
    cp = get_safety_CP()
    self.VM = VehicleModel(cp)
    self.limits = CarControllerParams(cp)

  def _speed_msg(self, speed):
    speed_kph = speed * 3.6
    values = {s: speed_kph for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    values = {"LKAS_Output": angle, "LKAS_Request": enabled, "SET_3": 3}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ES_LKAS_ANGLE", SUBARU_MAIN_BUS, values)

  def _angle_meas_msg(self, angle):
    values = {"Steering_Angle": angle}
    return self.packer.make_can_msg_safety("Steering_2", SUBARU_MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("ES_Status", self.ALT_MAIN_BUS, values)

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, self.limits)

  def test_rx_wrong_bus(self):
    for make_msg, get_value in ((self._angle_meas_msg, self.safety.get_angle_meas_max),
                                (self._pcm_status_msg, self.safety.get_controls_allowed)):
      for bus in range(3):
        with self.subTest(message=make_msg.__name__, bus=bus):
          self.setUp()
          msg = make_msg(1)
          if bus != msg[0].bus:
            msg[0].bus = bus
            self._rx(msg)
            self.assertEqual(get_value(), 0)

  def test_torque_status_cannot_engage_angle_mode(self):
    self._rx(self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, {"Cruise_Activated": 1}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stale_es_brake_cannot_engage(self):
    self._rx(self._speed_msg(0))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self._rx(self._user_brake_msg(False))
    # ES_Brake may remain high after ACC cancels at a stop.
    self._rx(self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, {"Cruise_Activated": 1}))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_controller_angle_continuity(self):
    platform = CAR.SUBARU_WRX_2026
    # Engagement above the nominal bound, and a speed increase that lowers the bound.
    for start_speed, end_speed, measured, desired in ((13.24, 13.24, 51.59, 46.21), (13.0, 13.5, 46.75, 46.75)):
      for sign in (-1, 1):
        with self.subTest(sign=sign, start_speed=start_speed, end_speed=end_speed):
          self.setUp()
          fw = [CarParams.CarFw(brand="subaru", ecu=kind, address=addr, fwVersion=versions[0])
                for (kind, addr, _), versions in FW_VERSIONS[platform].items()]
          cp = CarInterface.get_params(platform, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
          self.assertFalse(cp.dashcamOnly)
          ci = CarInterface(cp)
          ci.update([])
          angle = sign * measured
          for _ in range(6):
            self._rx(self._angle_meas_msg(angle))
          cc = CarControl()
          cc.actuators.steeringAngleDeg = sign * desired
          angle_messages = 0
          for frame in range(100):
            speed = start_speed if frame < 20 else end_speed
            ci.CS.out = CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=angle)
            self._reset_speed_measurement(speed)
            cc.latActive = frame not in (0, 50)
            self.safety.set_controls_allowed(cc.latActive)
            self.safety.set_timer(frame * 10000)
            _, messages = ci.CC.update(cc.as_reader(), ci.CS, frame * 10000000)
            for addr, data, bus in messages:
              if addr == SubaruMsg.ES_LKAS_ANGLE:
                angle_messages += 1
                self.assertEqual(bool(data[1] & 0x10), cc.latActive)
                self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, data)), f"frame {frame}")
          self.assertEqual(angle_messages, 50)

  def test_angle_cmd_when_enabled(self):
    for speed in np.linspace(0, 50, 101):
      self._reset_speed_measurement(speed)
      # Use the decoded wheel speed, including safety's 1 m/s tolerance.
      limit_speed = max(self.safety.get_vehicle_speed_min() - 1, 1)
      for sign in (-1, 1):
        for jerk in (False, True):
          get_limit = get_max_angle_delta_vm if jerk else get_max_angle_vm
          limit = get_limit(limit_speed, self.VM, self.limits)
          # Bracket the boundary with room for C float rounding and the one CAN-unit tolerance.
          for offset, allowed in ((-1, True), (2, False)):
            angle_can = int(limit * self.DEG_TO_CAN) + offset
            if angle_can > self.STEER_ANGLE_MAX * self.DEG_TO_CAN:
              continue
            with self.subTest(speed=speed, sign=sign, jerk=jerk, offset=offset):
              self.safety.set_controls_allowed(True)
              self.safety.set_desired_angle_last(0 if jerk else angle_can * sign)
              self.assertEqual(allowed, self._tx(self._angle_cmd_msg(angle_can / self.DEG_TO_CAN * sign, True)))


class TestSubaruGen2AngleStockLongitudinalSafety(TestSubaruAngleSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE
  TX_MSGS = [msg for msg in lkas_tx_msgs(SUBARU_ALT_BUS, SubaruMsg.ES_LKAS_ANGLE) if msg[0] != SubaruMsg.ES_Distance]
  TX_MSGS.append([SubaruMsg.WRX_ES_Alerts, SUBARU_MAIN_BUS])
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.WRX_ES_Alerts)}
  FWD_BLACKLISTED_ADDRS = {bus: [*addrs, SubaruMsg.WRX_ES_Alerts] for bus, addrs in fwd_blacklisted_addr(SubaruMsg.ES_LKAS_ANGLE).items()}

  def test_wrx_2024_acc_authority(self):
    platform = CAR.SUBARU_WRX_2024
    fw = [CarParams.CarFw(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in FW_VERSIONS[platform].items()]
    cp = CarInterface.get_params(platform, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, self.SAFETY_PARAM)
    ci = CarInterface(cp)
    ci.update([])
    switch = WrxCruiseSwitch()
    # Hold lateral intent high across ACC loss. Only real ES_Status edges can
    # arm stock Panda, and an earlier request must fail after ACC drops.
    cc = CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = 1.0
    previous_request = None
    for i, (main, pulse, acc, available) in enumerate((
      (False, False, False, False), (True, True, False, False), (True, False, False, True),
      (True, False, True, True), (True, False, True, True), (True, True, False, True),
      (True, False, False, True), (False, False, False, False),
    )):
      now = (i + 1) * 50_000_000
      self.safety.set_timer(now // 1000)
      values = {
        "ES_Status": {"Cruise_Activated": acc}, "ES_Distance": {"Cruise_Cancel": pulse},
        "ES_DashStatus": {"Cruise_On": main}, "Cruise_Status": {"WRX_Gear_Indicator": 4},
        "WRX_Direction": {f"State_{j}": 1 for j in range(1, 5)},
        "Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 72),
      }
      frames = [self.packer.make_can_msg(st.name, parser.bus, values.get(st.name, {}))
                for parser in ci.can_parsers.values() for st in parser.message_states.values()]
      frames.append(self.packer.make_can_msg("WRX_Cruise_Status", SUBARU_ALT_BUS, {"Cruise_On": main, "Cruise_Cancel": pulse}))
      for addr, dat, bus in frames:
        self.assertTrue(self._rx(libsafety_py.make_CANPacket(addr, bus, dat)))
      cs = ci.update([(now, frames)])
      switch.update(now, frames, cs.canValid and not cs.canTimeout)
      self.assertEqual(switch.main_available, available)
      self.assertEqual(cs.cruiseState.enabled, acc)
      self.assertEqual(self.safety.get_controls_allowed(), acc)
      if previous_request is not None and not acc:
        self.assertFalse(self._tx(previous_request))
        previous_request = None
      cc.enabled = acc
      for tick in range(5):
        t = now + tick * 10_000_000
        self.safety.set_timer(t // 1000)
        _, sends = ci.apply(cc.as_reader(), t)
        self.assertFalse(any(addr == SubaruMsg.ES_Distance for addr, _, _ in sends))
        angles = [dat for addr, dat, bus in sends if addr == SubaruMsg.ES_LKAS_ANGLE and bus == SUBARU_MAIN_BUS]
        self.assertEqual(len(angles), int((5 * i + tick) % 2 == 0))
        for angle in angles:
          self.assertEqual(bool(angle[1] & 0x10), acc)
          packet = libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS_ANGLE, SUBARU_MAIN_BUS, angle)
          self.assertTrue(self._tx(packet))
          if acc:
            previous_request = packet

  def test_eyesight_owns_distance(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for bus in (SUBARU_MAIN_BUS, SUBARU_ALT_BUS, SUBARU_CAM_BUS):
        values = {"Cruise_Cancel": 1, "Cruise_Throttle": self.INACTIVE_GAS}
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("ES_Distance", bus, values)))


class WrxMadsFixture(unittest.TestCase):
  def start(self, bsd=True, mode=ALT.ENABLE_MADS):
    self.safety = libsafety_py.libsafety
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, 0x109 if bsd else 0x209), 0)
    self.safety.init_tests()
    self.assertTrue(self.safety.wrx_mads_init(mode, bsd))
    self.safety.safety_heartbeat_mads(True)
    self.pack = common.CANPackerSafety("subaru_global_2017_generated").make_can_msg_safety
    self.pack_tx = common.CANPackerSafety("subaru_global_2017_generated").make_can_msg_safety
    self.time_us = 0
    self.bsd = bsd

  def rx(self, name, bus, **values):
    self.assertTrue(self.safety.safety_rx_hook(self.pack(name, bus, values)))

  def cycle(self, main=True, pulse=False, direction=(1, 1, 1, 1), moving=False, speed_kph=50, *, neutral=False, clutch=None, brake=False, lkas=0):
    self.time_us += 50000
    self.safety.set_timer(self.time_us)
    self.rx("Throttle", 0, Engine_RPM=1200, Neutral=neutral)
    self.rx("Steering_Torque", 0)
    self.rx("Steering_2", 0)
    self.rx("BodyInfo", 0)
    if self.bsd:
      self.rx("BSD_RCTA", 0)
    self.rx("Wheel_Speeds", 1, **dict.fromkeys(("FL", "FR", "RL", "RR"), speed_kph if moving else 0))
    self.rx("Brake_Status", 1, Brake=brake)
    self.rx("ES_Brake", 1)
    self.rx("Cruise_Status", 1, Clutch_Depressed=not moving if clutch is None else clutch, WRX_Gear_Indicator=2 if moving else 0)
    self.rx("WRX_Direction", 1, **{f"State_{i}": v for i, v in enumerate(direction, 1)})
    self.rx("ES_LKAS_ANGLE", 2)
    if lkas is not None:
      self.rx("ES_LKAS_State", 2, LKAS_Dash_State=lkas)
    self.rx("ES_DashStatus", 2, Cruise_On=main, Display_Own_Car=main)
    self.rx("ES_Status", 1)
    self.rx("ES_Distance", 1, Cruise_Cancel=pulse)
    self.rx("WRX_Cruise_Status", 1, Cruise_On=main, Cruise_Cancel=pulse)

  def request(self, active=True, angle=0):
    return self.safety.safety_tx_hook(self.pack_tx("ES_LKAS_ANGLE", 0, {"LKAS_Request": active, "LKAS_Output": angle, "SET_3": 3}))

  def slow_session(self, bsd=True):
    self.start(bsd=bsd)
    for main, pulse in ((False, False), (False, False), (False, False), (True, True), (True, False)):
      self.cycle(main, pulse, moving=True, speed_kph=14)
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.assertTrue(self.request(False))

  def stop(self, **kwargs):
    self.start(**kwargs)
    for _ in range(3):
      self.cycle(main=False, moving=True)
    self.cycle(pulse=True, moving=True)
    self.cycle(moving=True)
    self.assertTrue(self.request())
    self.cycle()
    self.cycle(direction=(1, 1, 3, 1))
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.safety.safety_a.state.wrx_request_prev)
    self.assertFalse(self.request())


class TestWrxTouch(WrxMadsFixture):
  """A brief, light touch may continue an existing request. Nothing else may."""
  def steering(self, acc=False):
    self.start()
    for _ in range(3):
      self.cycle(main=False, moving=True)
    self.cycle(pulse=True, moving=True)
    self.cycle(moving=True)
    if acc:
      self.rx("ES_Status", 1, Cruise_Activated=1)
      self.rx("ES_Distance", 1)
      self.rx("WRX_Cruise_Status", 1, Cruise_On=1)
    self.assertTrue(self.request())

  def torque(self, torque, ms=20):
    self.time_us += ms * 1000
    self.safety.set_timer(self.time_us)
    self.rx("Steering_Torque", 0, Steer_Torque_Sensor=torque)

  def relax(self, ms):
    # The torque stream alone cannot keep the other inputs fresh.
    for _ in range(ms // 50):
      self.cycle(moving=True)

  def check(self, active):
    self.assertEqual(self.request(), active)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertEqual(state.wrx_request_prev, active)

  def test_brief_touch(self):
    for torque in (81, -81, 150, -150):
      with self.subTest(torque=torque):
        self.steering()
        for _ in range(5):  # 0-80 ms
          self.torque(torque)
          self.check(libsafety_py.WRX_CONTINUITY)
        self.torque(0)
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)

  def test_sustained_touch(self):
    self.steering()
    for _ in range(5):
      self.torque(81)
      self.check(libsafety_py.WRX_CONTINUITY)
    self.torque(81)  # 100 ms
    self.check(False)
    self.torque(0)
    self.assertFalse(self.request())  # still needs an inactive command
    self.assertTrue(self.request(False))
    self.assertTrue(self.request())

  def test_deadline_without_a_new_torque_sample(self):
    self.steering()
    self.torque(81)
    self.check(libsafety_py.WRX_CONTINUITY)
    self.time_us += 99_999
    self.safety.set_timer(self.time_us)
    self.check(libsafety_py.WRX_CONTINUITY)
    self.time_us += 1
    self.safety.set_timer(self.time_us)
    self.check(False)

  def test_hard_push_releases_immediately(self):
    for torque in (151, -151):
      for first in (0, 81):
        with self.subTest(torque=torque, first=first):
          self.steering()
          self.torque(first)
          self.torque(torque)
          self.check(False)
          self.torque(0)
          self.assertFalse(self.request())

  def test_repeated_touches_share_one_deadline(self):
    self.steering()
    for i in range(3):
      self.torque(90 if i % 2 == 0 else -90)
      self.check(libsafety_py.WRX_CONTINUITY)
      self.torque(80)
      if not libsafety_py.WRX_CONTINUITY:
        self.assertTrue(self.request(False))
      self.assertTrue(self.request())
    self.torque(-90)  # 120 ms after the first
    self.check(False)

  def test_relaxing_starts_a_new_touch(self):
    self.steering()
    self.torque(90)
    self.check(libsafety_py.WRX_CONTINUITY)
    self.relax(100)
    self.assertTrue(self.request(False))
    self.assertTrue(self.request())
    self.torque(90)
    self.check(libsafety_py.WRX_CONTINUITY)

  def test_touch_cannot_start_or_resume_steering(self):
    self.steering()
    self.assertTrue(self.request(False))
    self.torque(81)
    self.check(False)
    self.torque(0)
    self.assertTrue(self.request(False))
    self.assertTrue(self.request())

  def test_touch_follows_the_drive_rule(self):
    # Shifts under ACC keep the first-sample withdrawal.
    for name, bus, values in (("Cruise_Status", 1, {"WRX_Gear_Indicator": 2, "Clutch_Depressed": 1}),
                              ("Cruise_Status", 1, {"WRX_Gear_Indicator": 0}),
                              ("Throttle", 0, {"Engine_RPM": 1200, "Neutral": 1})):
      for acc in (False, True):
        with self.subTest(values=values, acc=acc):
          self.steering(acc=acc)
          self.torque(81)
          self.rx(name, bus, **values)
          self.check(libsafety_py.WRX_CONTINUITY and not acc)

  def test_touch_during_acc(self):
    self.steering(acc=True)
    self.torque(81)
    self.check(libsafety_py.WRX_CONTINUITY)
    self.torque(151)
    self.check(False)


class TestWrxMadsStop(WrxMadsFixture):
  def test_first_request_after_stop_obeys_sender_limits(self):
    # The speed history still includes standstill, where the vehicle model
    # alone would allow a much larger step. Exercise each bound separately.
    for sign in (-1, 1):
      for previous, measured, requested, allowed in (
        (0, 0, 5, True), (0, 1, 5.01, False), (1, 0, 5.01, False),
        (189, 190, 190, True), (189, 190, 190.01, False), (190, 190.01, 190, False),
        (190, 205, 190, False),
      ):
        with self.subTest(sign=sign, previous=previous, measured=measured, requested=requested):
          self.slow_session()
          self.cycle()
          self.cycle(moving=True, speed_kph=33)
          self.rx("Steering_2", 0, Steering_Angle=sign * previous)
          self.assertTrue(self.request(False, sign * previous))
          self.rx("Steering_2", 0, Steering_Angle=sign * measured)
          self.assertEqual(bool(self.request(True, sign * requested)), allowed)
          self.assertEqual(self.safety.safety_a.state.wrx_request_prev, allowed)
          self.assertTrue(self.safety.safety_controls_allowed_mads())

  def test_inactive_angle_and_acc_handoff(self):
    self.slow_session()
    self.assertFalse(self.request(False, 1))
    self.assertTrue(self.request(False, 0))
    # ACC uses the stock policy even below the independent restart speed.
    self.rx("ES_Status", 1, Cruise_Activated=1)
    self.rx("ES_Distance", 1)
    self.rx("WRX_Cruise_Status", 1, Cruise_On=1)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.request(True, 0.1))

  @unittest.skipIf(libsafety_py.WRX_CONTINUITY, "the driving build uses the LKAS button")
  def test_lkas_ready_needs_off_then_inactive_camera(self):
    for bsd in (False, True):
      with self.subTest(bsd=bsd):
        self.slow_session(bsd)
        # Six Ready reports over 550 ms, with an inactive camera throughout.
        for i in range(11):
          self.cycle(moving=True, speed_kph=14, lkas=1 if i % 2 == 0 else None)
          self.assertFalse(self.safety.safety_controls_allowed_mads())
          self.assertFalse(self.request())
          self.assertTrue(self.request(False))
        self.cycle(moving=True, speed_kph=14)
        self.assertFalse(self.safety.safety_controls_allowed_mads())
        self.rx("ES_LKAS_ANGLE", 2)
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)
        self.cycle(moving=True, speed_kph=15)
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)
        self.cycle(moving=True, speed_kph=29)
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)
        self.cycle(moving=True, speed_kph=33)
        self.assertTrue(self.request())

  @unittest.skipIf(libsafety_py.WRX_CONTINUITY, "the driving build uses the LKAS button")
  def test_lkas_ready_cannot_mask_withdrawal(self):
    for name, bus, fields in (
      ("ES_LKAS_State", 2, {"LKAS_Dash_State": 2}), ("ES_LKAS_State", 2, {"LKAS_Dash_State": 3}),
      ("ES_LKAS_State", 2, {"LKAS_Dash_State": 1, "LKAS_ACTIVE": 1}), ("ES_LKAS_ANGLE", 2, {"LKAS_Request": 1}),
      ("ES_DashStatus", 2, {"Cruise_On": 1}), ("ES_Status", 1, {"Cruise_Activated": 1}),
      ("WRX_Cruise_Status", 1, {"Cruise_On": 0}), ("ES_Distance", 1, {"Cruise_Cancel": 1}),
      ("Steering_Torque", 0, {"Steer_Torque_Sensor": 81}), ("Steering_Torque", 0, {"Steer_Error_1": 1}),
      ("BodyInfo", 0, {"WRX_Reverse": 1}), ("Brake_Status", 1, {"Brake": 1}),
      ("Cruise_Status", 1, {"Clutch_Depressed": 1}), ("Cruise_Status", 1, {"Clutch_Depressed": 1, "WRX_Gear_Indicator": 1}),
      ("Throttle", 0, {"Engine_RPM": 900, "Neutral": 1}),
      ("WRX_Direction", 1, {"State_1": 3, "State_2": 1, "State_3": 1, "State_4": 1}),
      ("Wheel_Speeds", 1, {}), ("Wheel_Speeds", 1, dict.fromkeys(("FL", "FR", "RL", "RR"), 26)),
    ):
      with self.subTest(name=name, fields=fields):
        self.slow_session()
        self.cycle(moving=True, speed_kph=14, lkas=1)
        self.rx(name, bus, **fields)
        self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)
        self.cycle(moving=True, speed_kph=14)
        self.cycle(moving=True)
        self.assertFalse(self.safety.safety_controls_allowed_mads())
        self.assertFalse(self.request())

  @unittest.skipIf(libsafety_py.WRX_CONTINUITY, "the driving build uses the LKAS button")
  def test_lkas_ready_never_grants_or_refreshes(self):
    for loss in ("startup", "heartbeat", "timeout", "late_off", "bad_counter", "bad_checksum", "takeover_after_off", "speed", "active"):
      with self.subTest(loss=loss):
        if loss == "startup":
          self.start()
          for main, pulse in ((False, False), (False, False), (True, True), (True, False)):
            self.cycle(main, pulse, moving=True, speed_kph=14, lkas=1)
        else:
          self.slow_session()
          if loss in ("speed", "active"):
            self.cycle(moving=True)
            if loss == "active":
              self.assertTrue(self.request())
              self.rx("Wheel_Speeds", 1, **dict.fromkeys(("FL", "FR", "RL", "RR"), 14))
          self.rx("ES_LKAS_State", 2, LKAS_Dash_State=1)
        if loss == "heartbeat":
          self.safety.safety_heartbeat_mads(False)
          self.safety.safety_heartbeat_mads(True)
        elif loss == "timeout":
          for _ in range(39):
            self.cycle(moving=True, speed_kph=14, lkas=1)
          self.assertTrue(self.safety.safety_a.state.wrx_main_qualified)
          self.cycle(moving=True, speed_kph=14)
        elif loss == "late_off":
          for _ in range(3):
            self.cycle(moving=True, speed_kph=14, lkas=None)
          self.safety.set_timer(self.time_us + 1)
          self.rx("ES_LKAS_State", 2)
        elif loss == "bad_counter":
          self.pack("ES_LKAS_State", 2, {})
          self.rx("ES_LKAS_State", 2)
        elif loss == "bad_checksum":
          off = self.pack("ES_LKAS_State", 2, {})
          off[0].data[0] ^= 1
          self.assertFalse(self.safety.safety_rx_hook(off))
        elif loss == "takeover_after_off":
          self.rx("ES_LKAS_State", 2)
          self.rx("ES_LKAS_ANGLE", 2, LKAS_Request=1)
        self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)
        self.cycle(moving=True, speed_kph=14)
        self.cycle(moving=True)
        self.assertFalse(self.safety.safety_controls_allowed_mads())
        self.assertFalse(self.request())

  @unittest.skipIf(libsafety_py.WRX_CONTINUITY, "the driving build uses the LKAS button")
  def test_lkas_ready_requires_consistent_prior_state(self):
    # Simulate loss of a prerequisite before the first Ready frame, even
    # when main qualification has not yet caught up with the changed input.
    for loss in ("main", "grant", "heartbeat", "acc", "withdrawal"):
      with self.subTest(loss=loss):
        self.slow_session()
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          if loss == "main":
            state.wrx_cruise.main_on = False
          elif loss == "grant":
            state.controls_allowed_lateral = False
          elif loss == "heartbeat":
            state.heartbeat_engaged_mads = False
          elif loss == "acc":
            state.wrx_cruise.acc = True
          else:
            state.wrx_override_pending = True
        self.rx("ES_LKAS_State", 2, LKAS_Dash_State=1)
        self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)
        self.assertFalse(self.safety.safety_b.state.wrx_main_qualified)

  @unittest.skipIf(libsafety_py.WRX_CONTINUITY, "the driving build uses the LKAS button")
  def test_lkas_ready_both_copies_required(self):
    self.slow_session()
    self.safety.safety_b.state.controls_allowed_lateral = False
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.slow_session()
    self.safety.safety_redundancy_fault = True
    try:
      self.assertFalse(self.safety.safety_controls_allowed_mads())
    finally:
      self.safety.safety_redundancy_fault = False
    self.rx("ES_LKAS_State", 2, LKAS_Dash_State=1)
    self.safety.safety_a.state.wrx_lkas_hold = self.safety.WRX_LKAS_CLEAR
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.safety.safety_heartbeat_mads(False)
    self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)
    self.assertFalse(self.safety.safety_b.state.wrx_main_qualified)

  @unittest.skipIf(libsafety_py.WRX_CONTINUITY, "the driving build uses the LKAS button")
  def test_lkas_ready_cancel_requires_another_main_cycle(self):
    self.slow_session()
    self.rx("ES_LKAS_State", 2, LKAS_Dash_State=1)
    self.rx("ES_LKAS_State", 2)
    self.rx("WRX_Cruise_Status", 1, Cruise_On=0, Cruise_Cancel=1)
    self.rx("ES_LKAS_ANGLE", 2)
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.rx("ES_Distance", 1, Cruise_Cancel=1)
    self.rx("ES_Status", 1)
    for _ in range(3):
      self.cycle(main=False, moving=True)
    self.assertFalse(self.request())
    self.cycle(pulse=True, moving=True)
    self.assertFalse(self.request())
    self.cycle(moving=True)
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.assertTrue(self.request())

  def test_stopped_repeat_retains_session_but_cannot_release_steering(self):
    for repeat in (False, True):
      with self.subTest(repeat=repeat):
        self.stop()
        self.assertTrue(self.request(False))
        # Model the H7 callback after cancelling a stationary inactive TX.
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          state.wrx_stopped_repeat = repeat
          state.wrx_override_pending = True
        self.rx("Throttle", 0, Engine_RPM=1200)
        self.assertEqual(self.safety.safety_controls_allowed_mads(), repeat)
        self.cycle()
        self.cycle(moving=True)
        self.assertFalse(self.request())
        self.assertTrue(self.safety.safety_a.state.wrx_override_pending)
        self.assertTrue(self.request(False))
        self.assertFalse(self.safety.safety_a.state.wrx_stopped_repeat)
        self.assertEqual(self.request(), repeat)

  def test_stopped_direction_retains_only_session(self):
    for bsd in (True, False):
      with self.subTest(bsd=bsd):
        self.stop(bsd=bsd)
        for _ in range(6):
          self.cycle(direction=(3, 1, 3, 1))
          self.assertTrue(self.safety.safety_controls_allowed_mads())
          self.assertFalse(self.request())
          self.assertTrue(self.request(False))
        self.cycle()
        self.assertFalse(self.request())
        self.cycle(moving=True)
        self.assertTrue(self.request())

  def test_stopped_repeat_does_not_mask_driver_override(self):
    self.stop()
    self.assertTrue(self.request(False))
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      state.wrx_stopped_repeat = True
      state.wrx_override_pending = True
    self.rx("Steering_Torque", 0, Steer_Torque_Sensor=81)
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.safety.safety_a.state.wrx_stopped_repeat)
    self.assertFalse(self.safety.safety_b.state.wrx_stopped_repeat)

  def test_repeated_neutral_stops_with_clutch_release(self):
    for bsd in (True, False):
      with self.subTest(bsd=bsd):
        self.stop(bsd=bsd)
        for _ in range(5):
          # At rest the direction bits can remain mixed through multiple
          # clutch releases. Neutral is a separate switch on the throttle frame.
          for clutch in (True, False, True, False, True):
            self.cycle(direction=(1, 1, 3, 1), neutral=True, clutch=clutch, brake=True)
            self.assertTrue(self.safety.safety_controls_allowed_mads())
            self.assertFalse(self.request())
            self.assertTrue(self.request(False))
          self.cycle(direction=(1, 1, 3, 1))
          self.cycle()
          self.assertFalse(self.request())
          self.cycle(moving=True, speed_kph=1)
          self.assertFalse(self.request())
          self.cycle(moving=True, speed_kph=4)
          self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)
          self.cycle(moving=True, speed_kph=29)
          self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)
          self.cycle(moving=True)
          self.assertTrue(self.request())
          self.cycle()
          self.assertFalse(self.request())

  def test_stopped_neutral_cannot_mask_withdrawal(self):
    for name, bus, fields in (
      ("Throttle", 0, {"Engine_RPM": 1200, "Neutral": 0}),
      ("Cruise_Status", 1, {"WRX_Gear_Indicator": 1}),
      ("BodyInfo", 0, {"WRX_Reverse": 1}), ("BSD_RCTA", 0, {"WRX_Reverse": 1}),
      ("WRX_Cruise_Status", 1, {"Cruise_On": 0}), ("ES_Distance", 1, {"Cruise_Cancel": 1}),
      ("ES_LKAS_ANGLE", 2, {"LKAS_Request": 1}), ("Steering_Torque", 0, {"Steer_Error_1": 1}),
      *(("Wheel_Speeds", 1, {wheel: 0.057}) for wheel in ("FL", "FR", "RL", "RR")),
    ):
      with self.subTest(name=name, fields=fields):
        self.stop()
        self.cycle(direction=(1, 1, 3, 1), neutral=True, clutch=False)
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        self.rx(name, bus, **fields)
        self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)
        self.assertFalse(self.request())
        self.cycle()
        self.cycle(moving=True)
        self.assertFalse(self.request())

  def test_forward_restart_requires_entry_speed(self):
    self.stop()
    self.cycle()
    # Forward gear alone after a stop cannot use the lower hold threshold.
    for speed in (1, 8, 15, 29, 32):
      self.cycle(moving=True, speed_kph=speed)
      self.assertTrue(self.safety.safety_controls_allowed_mads())
      self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY and speed != 1)
      self.assertTrue(self.request(False))
    self.cycle(moving=True, speed_kph=33)
    self.assertTrue(self.request())

  def test_ambiguity_cannot_start_session(self):
    self.start()
    for main, pulse in ((False, False), (False, False), (True, True), (True, False)):
      self.cycle(main, pulse, direction=(1, 1, 3, 1))
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.cycle()
    self.cycle(moving=True)
    self.assertFalse(self.request())

  def test_rollback_with_clutch_down_revokes_even_without_reverse_gear(self):
    for wheel in ("FL", "FR", "RL", "RR"):
      with self.subTest(wheel=wheel):
        self.stop()
        self.cycle(direction=(3, 3, 3, 3))
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        self.assertFalse(self.request())
        # A single nonzero wheel count is enough, before the next direction sample.
        self.rx("Wheel_Speeds", 1, **{wheel: 0.057})
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.request())
        self.cycle()
        self.cycle(moving=True)
        self.assertFalse(self.request())

  def test_revoke_during_ambiguity(self):
    for name, bus, fields in (
      ("Cruise_Status", 1, {}), ("Cruise_Status", 1, {"Clutch_Depressed": 1, "WRX_Gear_Indicator": 1}),
      ("BodyInfo", 0, {"WRX_Reverse": 1}), ("BSD_RCTA", 0, {"WRX_Reverse": 1}),
      ("WRX_Cruise_Status", 1, {"Cruise_On": 0}), ("ES_Distance", 1, {"Cruise_Cancel": 1}),
      ("ES_Status", 1, {"Cruise_Activated": 1}), ("ES_LKAS_ANGLE", 2, {"LKAS_Request": 1}),
      ("Steering_Torque", 0, {"Steer_Error_1": 1}), ("ES_Brake", 1, {"AEB_Status": 1}),
      *(("WRX_Direction", 1, {"State_1": code, "State_2": 1, "State_3": 3, "State_4": 1}) for code in (0, 2)),
    ):
      with self.subTest(name=name, fields=fields):
        self.stop()
        self.rx(name, bus, **fields)
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)
        self.assertFalse(self.request())

  def test_stale_or_lost_session_during_ambiguity(self):
    for neutral in (False, True):
      for loss in ("stale", "heartbeat", "pause_brake", "disengage_brake"):
        with self.subTest(loss=loss, neutral=neutral):
          mode = {"pause_brake": ALT.MADS_PAUSE_LATERAL_ON_BRAKE, "disengage_brake": ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE}.get(loss, 0)
          self.stop(mode=ALT.ENABLE_MADS | mode)
          if neutral:
            self.cycle(direction=(1, 1, 3, 1), neutral=True, clutch=False)
            self.assertTrue(self.safety.safety_controls_allowed_mads())
          if loss == "stale":
            self.safety.set_timer(self.time_us + 150001)
          if loss == "heartbeat":
            self.safety.safety_heartbeat_mads(False)
          self.rx("Brake_Status", 1, Brake=bool(mode))
          self.assertFalse(self.safety.get_controls_allowed_lateral())
          self.assertFalse(self.request())


class TestSubaruReleaseSafety(unittest.TestCase):
  def test_angle_commands_blocked(self):
    safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(release=True))
    for gen2 in (0, SubaruSafetyFlags.GEN2):
      with self.subTest(gen2=bool(gen2)):
        self.assertEqual(safety.set_safety_hooks(CarParams.SafetyModel.subaru, gen2 | SubaruSafetyFlags.LKAS_ANGLE), 0)
        safety.init_tests()
        safety.set_controls_allowed(True)
        self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS_ANGLE, SUBARU_MAIN_BUS, b"\x00" * 8)))


if __name__ == "__main__":
  unittest.main()

"""Rolling forward counts as Drive for independent WRX steering, whatever the clutch, gear or neutral switch reads."""
from itertools import product
import unittest

from opendbc.safety import ALTERNATIVE_EXPERIENCE as ALT
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_subaru import WrxMadsFixture

# Every combination the driveline can report at speed: gear, clutch, neutral.
DRIVELINE = tuple(product(range(7), (False, True), (False, True)))
COASTING = ((2, True, False), (0, True, False), (0, True, True), (0, False, True), (0, False, False))


class TestWrxDrive(WrxMadsFixture):
  def driveline(self, gear, clutch=False, neutral=False):
    self.rx("Throttle", 0, Engine_RPM=1200, Neutral=neutral)
    self.rx("Cruise_Status", 1, WRX_Gear_Indicator=gear, Clutch_Depressed=clutch)

  def wheels(self, raw):
    self.rx("Wheel_Speeds", 1, **dict.fromkeys(("FL", "FR", "RL", "RR"), raw * 0.057))

  def rolling(self, mode=ALT.ENABLE_MADS, request=True):
    self.start(mode=mode)
    for main, pulse in ((False, False), (False, False), (False, False), (True, True), (True, False)):
      self.cycle(main, pulse, moving=True)
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    if request:
      self.assertTrue(self.request())
      self.wheels(600)  # A later moving sample confirms the independent request.

  def check(self, allowed, coasting=True):
    # Only the development application treats a rolling car as in Drive.
    expected = allowed and (libsafety_py.WRX_CONTINUITY or not coasting)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.request(), expected)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertEqual(state.wrx_request_prev, expected)

  def test_every_driveline_state_rolling_forward(self):
    for requested in (False, True):
      for gear, clutch, neutral in DRIVELINE:
        with self.subTest(requested=requested, gear=gear, clutch=clutch, neutral=neutral):
          self.rolling(request=requested)
          self.driveline(gear, clutch, neutral)
          self.check(True, coasting=clutch or neutral or not gear)

  def test_brake_with_clutch_in_either_order(self):
    for brake_first in (False, True):
      with self.subTest(brake_first=brake_first):
        self.rolling()
        steps = [lambda: self.rx("Brake_Status", 1, Brake=1), lambda: self.driveline(0, True)]
        for step in steps if brake_first else reversed(steps):
          step()
        for speed_kph in (110, 50, 17, 16, 5, 1.1):
          for state in COASTING:
            self.cycle(moving=True, speed_kph=speed_kph, brake=True)
            self.driveline(*state)
            self.check(True)

  def test_other_brake_modes_still_withdraw(self):
    for mode in (ALT.ENABLE_MADS | ALT.MADS_PAUSE_LATERAL_ON_BRAKE, ALT.ENABLE_MADS | ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE):
      with self.subTest(mode=mode):
        self.rolling(mode)
        self.driveline(0, True)
        self.rx("Brake_Status", 1, Brake=1)
        self.check(False)

  def test_brake_cannot_start_steering(self):
    self.rolling(request=False)
    self.driveline(0, True)
    self.rx("Brake_Status", 1, Brake=1)
    self.check(False)
    self.rx("Brake_Status", 1, Brake=0)
    self.check(True)

  def test_coasting_has_no_time_limit(self):
    self.rolling()
    for _ in range(200):  # 10 s
      self.cycle(moving=True, clutch=True, neutral=True, brake=True)
      self.check(True)

  def test_speed_floors(self):
    for state in COASTING:
      with self.subTest(state=state):
        self.rolling()
        self.driveline(*state)
        self.wheels(19)
        self.check(True)
        self.wheels(18)
        self.check(False)
        self.assertTrue(self.request(False))
        for raw, allowed in ((1, False), (18, False), (19, True), (282, True)):
          self.wheels(raw)
          self.check(allowed)

  def test_first_start_needs_no_prior_steering(self):
    # A session that has never steered starts at the same speed as any other.
    self.rolling(request=False)
    for raw, allowed in ((0, False), (18, False), (19, True)):
      self.wheels(raw)
      self.check(allowed)

  def test_steering_returns_at_once_after_an_interruption(self):
    for raw in (19, 84, 200, 283):
      with self.subTest(raw=raw):
        self.rolling()
        self.wheels(raw)
        self.assertTrue(self.request(False))
        self.check(True)

  def test_rollback_from_rest_never_steers(self):
    # Even if the direction report were late, it only matters from raw 19.
    for state in COASTING:
      with self.subTest(state=state):
        self.rolling()
        self.driveline(*state)
        for raw in (0, 12, 18):
          self.wheels(raw)
          self.check(False)
          self.assertTrue(self.request(False))
        self.rx("WRX_Direction", 1, State_1=3, State_2=3, State_3=3, State_4=3)
        for raw in (18, 19, 85):
          self.wheels(raw)
          self.check(False)

  def test_brake_cannot_start_steering_after_a_near_stop(self):
    self.rolling()
    self.wheels(18)
    self.assertTrue(self.request(False))
    self.rx("Brake_Status", 1, Brake=1)
    self.wheels(142)
    self.check(False)
    self.rx("Brake_Status", 1, Brake=0)
    self.check(True)

  def test_near_stop_cannot_restore_a_lost_session(self):
    for name, bus, fields in (("WRX_Cruise_Status", 1, {"Cruise_On": 0}), ("WRX_Direction", 1, dict.fromkeys(("State_1", "State_2", "State_3", "State_4"), 3)),
                              ("BodyInfo", 0, {"WRX_Reverse": 1})):
      with self.subTest(name=name):
        self.rolling()
        self.wheels(18)
        self.assertTrue(self.request(False))
        self.rx(name, bus, **fields)
        self.wheels(142)
        self.check(False)

  def test_brief_dip_between_commands_is_a_new_start(self):
    # Even if the host missed the dip, the first command must stay near the wheel.
    for angle, allowed in ((0, True), (6, False)):
      with self.subTest(angle=angle):
        self.rolling()
        self.driveline(0, True)
        self.wheels(18)
        self.wheels(200)
        self.rx("Steering_2", 0, Steering_Angle=angle)
        self.check(allowed)

  def test_launch_with_the_clutch_slipping(self):
    self.rolling()
    self.driveline(0, True)
    self.wheels(0)
    self.assertTrue(self.request(False))
    for raw, allowed in ((18, False), (19, True), (142, True), (600, True)):
      self.wheels(raw)
      self.check(allowed)

  def test_direction_and_reverse_still_required(self):
    # The recorded WRX reads 3 on every wheel when rolling back, with or without the reverse light.
    for state in COASTING:
      for direction in ((0,) * 4, (2,) * 4, (3,) * 4, (1, 1, 1, 3)):
        with self.subTest(state=state, direction=direction):
          self.rolling()
          self.driveline(*state)
          self.rx("WRX_Direction", 1, **{f"State_{i}": v for i, v in enumerate(direction, 1)})
          self.check(False)
          self.assertFalse(self.safety.safety_controls_allowed_mads())
      for name in ("BodyInfo", "BSD_RCTA"):
        with self.subTest(state=state, name=name):
          self.rolling()
          self.driveline(*state)
          self.rx(name, 0, WRX_Reverse=1)
          self.check(False)
          self.assertFalse(self.safety.safety_controls_allowed_mads())

  def direction(self, *states):
    self.rx("WRX_Direction", 1, **{f"State_{i}": v for i, v in enumerate(states, 1)})

  def first_roll(self, *states, moving=True):
    self.rolling()
    if not moving:
      self.wheels(0)
      self.assertFalse(self.request())
      self.assertTrue(self.request(False))
    self.direction(*states)

  def test_startup_dropout_pauses_once(self):
    # Recorded on the first roll after startup, 2 to 3 mph, for one report.
    self.first_roll(0, 1, 1, 1)
    self.check(False)
    self.assertEqual(self.safety.safety_controls_allowed_mads(), libsafety_py.WRX_CONTINUITY)
    self.direction(1, 1, 1, 1)
    # Resuming is a new start. It needs a command near the wheel and no brake.
    self.rx("Brake_Status", 1, Brake=1)
    self.check(False)
    self.rx("Brake_Status", 1, Brake=0)
    self.assertFalse(self.request(True, 6))
    self.check(True, coasting=True)
    # The exception cannot be used again until the next startup.
    self.direction(0, 1, 1, 1)
    self.check(False)
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.direction(1, 1, 1, 1)
    self.check(False)

  def test_dropout_must_end_forward(self):
    for states in ((0, 1, 1, 1), (3, 3, 3, 3), (3, 1, 1, 1), (2, 1, 1, 1), (0, 3, 3, 3)):
      with self.subTest(states=states):
        self.first_roll(0, 1, 1, 1)
        self.direction(*states)
        self.check(False)
        self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_dropout_while_not_steering(self):
    # Either never started, or interrupted by speed with no inactive command yet.
    for interrupted in (False, True):
      with self.subTest(interrupted=interrupted):
        self.rolling(request=interrupted)
        if interrupted:
          self.wheels(18)
          self.wheels(30)
        self.direction(0, 1, 1, 1)
        self.check(False)
        self.direction(1, 1, 1, 1)
        self.check(True)

  def test_missing_report_after_a_dropout_withdraws(self):
    self.first_roll(0, 1, 1, 1)
    self.time_us += 150_001
    self.safety.set_timer(self.time_us)
    self.check(False)
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_only_the_recorded_dropout_is_excused(self):
    for states in ((1, 0, 1, 1), (1, 1, 0, 1), (1, 1, 1, 0), (2, 1, 1, 1), (0, 0, 1, 1), (0, 3, 3, 3), (0, 1, 1, 3), (0, 0, 0, 0)):
      with self.subTest(states=states):
        self.first_roll(*states)
        self.check(False)
        self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.first_roll(0, 1, 1, 1, moving=False)
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_dropout_does_not_excuse_other_faults(self):
    for name, bus, values in (("BodyInfo", 0, {"WRX_Reverse": 1}), ("ES_LKAS_ANGLE", 2, {"LKAS_Request": 1}),
                              ("WRX_Cruise_Status", 1, {"Cruise_On": 0}), ("Cruise_Status", 1, {"WRX_Gear_Indicator": 7})):
      with self.subTest(name=name):
        self.first_roll(0, 1, 1, 1)
        self.rx(name, bus, **values)
        self.direction(1, 1, 1, 1)
        self.check(False)
        self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_unknown_gear_code_and_stopped_engine_revoke(self):
    for name, bus, values in (("Cruise_Status", 1, {"WRX_Gear_Indicator": 7, "Clutch_Depressed": 1}), ("Throttle", 0, {"Neutral": 1})):
      with self.subTest(name=name):
        self.rolling()
        self.driveline(0, True)
        self.rx(name, bus, **values)
        self.check(False)
        self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_missing_driveline_reports_withdraw(self):
    self.rolling()
    self.driveline(0, True)
    self.time_us += 150_001
    self.safety.set_timer(self.time_us)
    self.check(False)

  def test_touch_and_push_while_coasting(self):
    for state in COASTING:
      for torque in (81, 150, 151, -81, -150, -151):
        with self.subTest(state=state, torque=torque):
          self.rolling()
          self.driveline(*state)
          self.check(True)
          for allowed in (abs(torque) <= 150, abs(torque) <= 150, False):
            self.rx("Steering_Torque", 0, Steer_Torque_Sensor=torque)
            self.check(allowed)
            self.time_us += 50_000
            self.safety.set_timer(self.time_us)

  def test_other_vetoes_while_coasting(self):
    for event in ("main", "heartbeat", "eyesight", "aeb", "angle"):
      with self.subTest(event=event):
        self.rolling()
        self.driveline(0, True)
        self.check(True)
        if event == "main":
          self.rx("WRX_Cruise_Status", 1, Cruise_On=0)
        elif event == "heartbeat":
          self.safety.safety_heartbeat_mads(False)
        elif event == "eyesight":
          self.rx("ES_LKAS_ANGLE", 2, LKAS_Request=1)
        elif event == "aeb":
          self.rx("ES_Brake", 1, AEB_Status=8)
        if event == "angle":
          self.assertFalse(self.request(True, 30))
        else:
          self.check(False)


@unittest.skipUnless(libsafety_py.WRX_CONTINUITY, "driving build only")
class TestLkasButton(WrxMadsFixture):
  """The camera's LKAS setting is the only trace of the button. It starts and ends the main-switch session."""
  def ready(self, main=True, mode=ALT.ENABLE_MADS, lkas=0, **kwargs):
    # Cruise main was already on before startup, so it has not started a session.
    self.start(mode=mode)
    for _ in range(4):
      self.cycle(main, moving=True, lkas=lkas, **kwargs)
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def press(self, lkas):
    self.rx("ES_LKAS_State", 2, LKAS_Dash_State=lkas)

  def check(self, allowed):
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertEqual(state.wrx_main_qualified, allowed)
    self.assertEqual(self.safety.safety_controls_allowed_mads(), allowed)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.request(), allowed)

  def test_each_press_switches(self):
    self.ready()
    for on in (1, 0, 1, 0, 1):
      self.press(on)
      self.check(bool(on))
      for _ in range(3):
        self.cycle(moving=True, lkas=on)
        self.check(bool(on))
        self.assertTrue(self.request(bool(on)))

  def test_on_keeps_and_off_ends_a_main_switch_session(self):
    self.slow_session()
    self.assertTrue(self.request())
    for on in (1, 0, 1, 0):
      self.press(on)
      self.check(bool(on))

  def test_setting_follows_the_main_switch(self):
    # Recorded: with LKAS left on, the dash state goes off and on with cruise main.
    self.ready()
    self.press(1)
    self.check(True)
    for _ in range(2):
      for main, pulse in ((False, True), (False, False), (False, False), (True, True), (True, False)):
        self.cycle(main, pulse, moving=True, lkas=int(main))
        if not main:
          self.check(False)
      self.check(True)

  def test_steering_and_ready_are_the_same_setting(self):
    self.ready()
    self.press(1)
    for state in (2, 1, 2, 2, 1):
      self.press(state)
      self.check(True)
    self.press(2)
    self.press(0)
    self.check(False)

  def test_setting_already_on_is_not_a_press(self):
    for lkas in (1, 2):
      self.ready(lkas=lkas)
      self.press(lkas)
      self.check(False)

  def test_needs_cruise_main(self):
    self.ready(main=False)
    self.press(1)
    self.check(False)
    self.ready()
    self.press(1)
    self.rx("WRX_Cruise_Status", 1, Cruise_On=0)
    self.check(False)
    # Main on alone does not restore it.
    for _ in range(4):
      self.cycle(moving=True, lkas=1)
    self.check(False)

  def test_not_while_direction_is_unclear(self):
    self.ready()
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      state.wrx_direction_ambiguous = True
    self.press(1)
    self.assertFalse(self.safety.safety_a.state.wrx_main_qualified)

  def test_fault_consumes_the_press(self):
    for name, bus, fault, clear in (("BodyInfo", 0, {"WRX_Reverse": 1}, {}), ("Steering_Torque", 0, {"Steer_Warning": 1}, {}),
                                    ("ES_LKAS_State", 2, {"LKAS_Dash_State": 3}, {}), ("ES_LKAS_State", 2, {"LKAS_ACTIVE": 1}, {})):
      with self.subTest(name=name, fault=fault):
        self.ready()
        self.rx(name, bus, **fault)
        self.press(1)
        self.rx(name, bus, **clear)
        for _ in range(4):
          self.cycle(moving=True, lkas=1)
        self.check(False)

  def test_bad_frame_is_not_a_press(self):
    self.ready()
    msg = self.pack("ES_LKAS_State", 2, {"LKAS_Dash_State": 1})
    msg[0].data[0] ^= 1
    self.assertFalse(self.safety.safety_rx_hook(msg))
    self.check(False)

  def test_brake_blocks_steering_but_keeps_the_press(self):
    self.ready(brake=True)
    self.press(1)
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.request())
    self.cycle(moving=True, lkas=1)
    self.check(True)
    self.ready(mode=ALT.ENABLE_MADS | ALT.MADS_PAUSE_LATERAL_ON_BRAKE, brake=True)
    self.press(1)
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.request())
    self.cycle(moving=True, lkas=1)
    self.check(True)
    self.ready(mode=ALT.ENABLE_MADS | ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE, brake=True)
    self.press(1)
    self.check(False)
    self.cycle(moving=True, lkas=1)
    self.check(False)

  def test_held_wheel_blocks_steering_but_keeps_the_press(self):
    self.ready()
    self.rx("Steering_Torque", 0, Steer_Torque_Sensor=200)
    self.press(1)
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.request())
    self.rx("Steering_Torque", 0)
    self.check(True)

  def test_press_at_a_stop_then_pull_away(self):
    self.start()
    for _ in range(4):
      self.cycle(brake=True)
    self.press(1)
    self.assertFalse(self.request())
    self.cycle(lkas=1)
    self.assertFalse(self.request())  # still stopped
    self.cycle(moving=True, speed_kph=2, lkas=1)
    self.check(True)

  def test_camera_request_needs_the_setting(self):
    self.ready()
    self.press(1)
    for _ in range(50):
      self.cycle(moving=True, lkas=2)
      self.rx("ES_LKAS_ANGLE", 2, LKAS_Request=1)
      self.check(True)
    # It may finish shortly after the setting goes off, and never later.
    self.press(0)
    for elapsed, inhibited in ((1_999_999, False), (2_000_000, True)):
      self.ready()
      self.press(1)
      stamp = self.time_us
      self.press(0)
      while self.time_us - stamp < 1_950_000:
        self.cycle(moving=True)
      self.safety.set_timer(stamp + elapsed)
      self.rx("ES_LKAS_ANGLE", 2, LKAS_Request=1)
      self.assertEqual(self.safety.safety_a.state.wrx_inhibits != 0, inhibited)
    self.slow_session()
    self.rx("ES_LKAS_ANGLE", 2, LKAS_Request=1)
    self.check(False)

  def acc(self, *states):
    for acc in states:
      self.rx("ES_Status", 1, Cruise_Activated=acc)
      self.rx("ES_Distance", 1)
      self.rx("WRX_Cruise_Status", 1, Cruise_On=1)

  def test_button_releases_acc_steering(self):
    self.ready()
    self.acc(0, 1)
    self.press(0)  # Off since the ignition is not a press.
    self.assertTrue(self.request())
    for on in (2, 0, 1, 0, 0, 1):
      self.press(on)
      self.assertEqual(self.safety.safety_controls_allowed_mads(), bool(on))
      self.assertEqual(self.request(), bool(on))
      self.assertTrue(self.request(False))

  def test_released_until_lkas_is_on_again(self):
    self.ready()
    self.press(1)
    self.press(0)
    self.acc(0, 1)  # Setting cruise again does not bring it back.
    self.assertFalse(self.request())
    # The host has disengaged by now, so its heartbeat ended ordinary control.
    self.safety.set_controls_allowed(False)
    self.press(1)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.request())

  def test_lkas_on_never_grants_control_without_acc(self):
    for acc, brake in ((False, False), (True, True)):
      self.ready()
      self.press(1)
      self.press(0)
      if acc:
        self.acc(0, 1)
      self.safety.set_controls_allowed(False)
      for state in (self.safety.safety_a.state, self.safety.safety_b.state):
        state.brake_pressed = brake
      self.press(1)
      self.assertFalse(self.safety.get_controls_allowed())

  def test_lkas_on_after_other_disengagement_grants_nothing(self):
    self.ready()
    self.acc(0, 1)
    self.press(1)
    self.safety.set_controls_allowed(False)
    self.press(2)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.request())

  def test_both_copies_and_no_fault_required(self):
    self.ready()
    self.press(1)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      state.controls_allowed_lateral = False
      self.assertFalse(self.safety.safety_controls_allowed_mads())
      state.controls_allowed_lateral = True
      state.heartbeat_engaged_mads = False
      self.assertFalse(self.safety.safety_controls_allowed_mads())
      state.heartbeat_engaged_mads = True
    self.safety.safety_redundancy_fault = True
    try:
      self.assertFalse(self.safety.safety_controls_allowed_mads())
    finally:
      self.safety.safety_redundancy_fault = False

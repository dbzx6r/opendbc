"""Challenge independent WRX steering permission at the TX hook."""
from opendbc.safety import ALTERNATIVE_EXPERIENCE as ALT
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_subaru import WrxMadsFixture


class TestWrxTransmit(WrxMadsFixture):
  # First wheel code at the selected restart speed (0.3 m/s or 5 mph).
  restart_code = 19 if libsafety_py.WRX_CONTINUITY else 142

  def active(self, brake_mode=0):
    self.start(mode=ALT.ENABLE_MADS | brake_mode)
    for _ in range(3):
      self.cycle(main=False, moving=True)
    self.cycle(pulse=True, moving=True)
    self.cycle(moving=True)
    self.assertTrue(self.request())
    self.assertFalse(self.safety.get_controls_allowed())

  def stopped(self, clutch=True, neutral=False):
    # Wheel speeds precede the gear report in a cycle. Confirm zero speed
    # with the new gear before testing a restart.
    for _ in range(2):
      self.cycle(clutch=clutch, neutral=neutral)
      self.assertFalse(self.request())
      self.assertTrue(self.request(False))

  def test_restart_boundary_after_accepted_moving_request(self):
    for clutch, neutral in ((False, False), (True, False), (False, True)):
      with self.subTest(clutch=clutch, neutral=neutral):
        self.active()
        self.cycle(moving=True)
        self.stopped(clutch, neutral)
        self.cycle(moving=True, speed_kph=(self.restart_code - 1) * 0.057)
        self.assertFalse(self.request())
        self.cycle(moving=True, speed_kph=self.restart_code * 0.057)
        # The development application has one speed for every start.
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY or (libsafety_py.WRX_RESTART_REPLAY and (clutch or neutral)))
        self.cycle(moving=True, speed_kph=33)
        self.assertTrue(self.request())
        self.cycle(moving=True, speed_kph=25)
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)  # Below the legacy hold speed.

  def launch(self):
    self.active()
    self.cycle(moving=True)
    self.stopped()
    self.cycle(moving=True, speed_kph=self.restart_code * 0.057)
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_entry_hold_and_rolling_withdrawal(self):
    for bsd in (True, False):
      with self.subTest(bsd=bsd):
        self.slow_session(bsd)
        # Adjacent raw codes straddle 0.3 m/s, the only limit.
        for code, allowed in ((1, False), (18, False), (19, True), (84, True), (283, True), (19, True),
                              (18, False), (19, True)):
          self.cycle(moving=True, speed_kph=code * 0.057)
          expected = allowed and libsafety_py.WRX_CONTINUITY
          self.assertEqual(self.request(), expected, code)
          for state in (self.safety.safety_a.state, self.safety.safety_b.state):
            self.assertEqual(state.wrx_request_prev, expected)
          if not expected:
            self.assertTrue(self.request(False))

  def test_hold_requires_uninterrupted_independent_authorization(self):
    for reason in ("heartbeat", "acc", "brake", "rejection", "inactive", "speed", "override"):
      with self.subTest(reason=reason):
        self.active()
        self.cycle(moving=True)
        if reason == "heartbeat":
          self.safety.safety_heartbeat_mads(False)
          self.safety.safety_heartbeat_mads(True)
        elif reason == "acc":
          self.rx("ES_Status", 1, Cruise_Activated=1)
          self.rx("ES_Distance", 1)
          self.rx("WRX_Cruise_Status", 1, Cruise_On=1)
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self.request())
        elif reason == "rejection":
          self.assertFalse(self.request(True, 6))
        elif reason == "speed":
          self.cycle(moving=True, speed_kph=18 * 0.057)
        elif reason == "override":
          self.rx("Steering_Torque", 0, Steer_Torque_Sensor=libsafety_py.WRX_OVERRIDE_TORQUE)
          self.rx("Steering_Torque", 0)
        else:
          self.assertTrue(self.request(False))
        self.cycle(moving=True, speed_kph=10, brake=reason == "brake")
        self.assertFalse(self.safety.get_controls_allowed())
        # Below the legacy hold speed, only the development application may
        # continue or start again. An override still needs an inactive command
        # first, and the brake still cannot start steering.
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY and reason not in ("override", "brake"))
        self.assertTrue(self.request(False))
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY and reason != "brake")

  def test_heartbeat_gap_requires_fresh_handback(self):
    for event in ("brake", "measured", "valid"):
      with self.subTest(event=event):
        self.active()
        self.cycle(moving=True)
        self.safety.safety_heartbeat_mads(False)
        self.safety.safety_heartbeat_mads(True)
        # No inactive TX before speed recovers or the wheel moves.
        if event == "brake":
          self.rx("Brake_Status", 1, Brake=1)
        elif event == "measured":
          self.rx("Steering_2", 0, Steering_Angle=30)
        self.assertEqual(self.request(), event == "valid")

  def test_mads_heartbeat_does_not_withdraw_acc(self):
    self.active()
    self.rx("ES_Status", 1, Cruise_Activated=1)
    self.rx("ES_Distance", 1)
    self.rx("WRX_Cruise_Status", 1, Cruise_On=1)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.request())
    self.safety.safety_heartbeat_mads(False)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertTrue(state.wrx_request_prev)
    self.assertTrue(self.request())

  def test_launch_exit_and_braked_hold(self):
    self.launch()
    self.assertEqual(self.request(), libsafety_py.WRX_RESTART_REPLAY)
    self.cycle(moving=True, speed_kph=283 * 0.057)
    self.assertEqual(self.request(), libsafety_py.WRX_RESTART_REPLAY)
    self.cycle(moving=True, speed_kph=85 * 0.057, brake=True)
    self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)
    self.assertTrue(self.request(False))
    self.assertFalse(self.request())
    self.cycle(moving=True, speed_kph=85 * 0.057)
    self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)

  def test_no_inactive_command_before_restart(self):
    # A stationary sample breaks physical continuity even if no inactive
    # command reached the TX hook. Challenge the brake and wheel independently.
    for brake, angle in ((True, 0), (False, 30), (True, 30)):
      with self.subTest(brake=brake, angle=angle):
        self.active()
        self.cycle(moving=True)
        self.cycle(clutch=True)
        self.cycle(clutch=True)
        self.cycle(moving=True, speed_kph=12, brake=brake)
        self.rx("Steering_2", 0, Steering_Angle=angle)
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        self.assertFalse(self.request(True, 0))
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          self.assertFalse(state.wrx_request_prev)

  def eyesight(self):
    # LKAS that is only ready withdraws in the earlier builds. In the driving build it is the button.
    active = libsafety_py.WRX_CONTINUITY
    self.rx("ES_LKAS_State", 2, LKAS_Dash_State=2 if active else 1, LKAS_ACTIVE=active)

  def test_interrupted_request_cannot_mask_override_or_eyesight(self):
    self.active()
    self.eyesight()
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.active()
    self.cycle(moving=True, speed_kph=14)
    self.rx("Steering_Torque", 0, Steer_Torque_Sensor=libsafety_py.WRX_OVERRIDE_TORQUE)
    self.rx("Steering_Torque", 0)
    self.cycle(moving=True)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertTrue(state.wrx_override_pending)
    self.assertFalse(self.request())
    self.assertTrue(self.request(False))
    self.assertTrue(self.request())

  def test_interrupted_hold_still_observes_eyesight_and_override(self):
    for event in ("eyesight", "override"):
      with self.subTest(event=event):
        self.active()
        self.cycle(moving=True)
        self.cycle(moving=True, speed_kph=18 * 0.057)
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          self.assertFalse(state.wrx_request_prev)
          self.assertTrue(state.wrx_interrupted)
        if event == "eyesight":
          self.eyesight()
          self.assertFalse(self.safety.safety_controls_allowed_mads())
        else:
          self.rx("Steering_Torque", 0, Steer_Torque_Sensor=81)
          self.rx("Steering_Torque", 0)
          for state in (self.safety.safety_a.state, self.safety.safety_b.state):
            self.assertTrue(state.wrx_override_pending)
        self.cycle(moving=True)
        self.assertFalse(self.request())
        self.assertTrue(self.request(False))
        self.assertEqual(self.request(), event == "override")

  def test_no_inactive_command_during_creep(self):
    self.launch()
    self.assertEqual(self.request(), libsafety_py.WRX_RESTART_REPLAY)
    self.cycle(moving=True, speed_kph=(self.restart_code - 1) * 0.057)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertFalse(state.wrx_request_prev)
    self.cycle(moving=True, speed_kph=self.restart_code * 0.057)
    self.rx("Steering_2", 0, Steering_Angle=30)
    self.assertFalse(self.request(True, 0))
    self.assertTrue(self.request(False, 30))
    self.assertEqual(self.request(True, 30), libsafety_py.WRX_RESTART_REPLAY)

  def test_launch_first_angle_limits(self):
    # Challenge Panda directly while the VM speed history still includes zero.
    # Vary the last command and wheel separately to isolate the two step checks.
    for sign in (-1, 1):
      for previous, measured, desired, allowed in (
        (0, 0, 5, True), (0, 1, 5.01, False), (1, 0, 5.01, False),
        (185, 190, 190, True), (189, 190, 190.01, False), (190, 190.01, 190, False),
      ):
        with self.subTest(sign=sign, previous=previous, measured=measured, desired=desired):
          self.launch()
          self.rx("Steering_2", 0, Steering_Angle=sign * previous)
          self.assertTrue(self.request(False, sign * previous))
          self.rx("Steering_2", 0, Steering_Angle=sign * measured)
          expected = libsafety_py.WRX_RESTART_REPLAY and allowed
          self.assertEqual(self.request(True, sign * desired), expected)
          for state in (self.safety.safety_a.state, self.safety.safety_b.state):
            self.assertEqual(state.wrx_request_prev, expected)

  def test_launch_next_angle_step(self):
    for sign in (-1, 1):
      for desired in (10, 10.01):
        with self.subTest(sign=sign, desired=desired):
          self.launch()
          self.assertEqual(self.request(True, sign * 5), libsafety_py.WRX_RESTART_REPLAY)
          self.safety.set_timer(self.time_us + 20_000)
          self.rx("Steering_2", 0, Steering_Angle=sign * 6)
          self.assertEqual(self.request(True, sign * desired), libsafety_py.WRX_RESTART_REPLAY and desired == 10)

  def test_launch_switch_withdrawal(self):
    for first in ("main_off", "main_pulse", "distance_pulse"):
      with self.subTest(first=first):
        self.launch()
        self.assertEqual(self.request(True, 1), libsafety_py.WRX_RESTART_REPLAY)
        # Main-off alone or either copy of a cancel pulse must block the
        # same in-range request before the other status frames arrive.
        main = first != "main_off"
        status = ("WRX_Cruise_Status", {"Cruise_On": main, "Cruise_Cancel": main})
        distance = ("ES_Distance", {"Cruise_Cancel": main})
        leading, trailing = (distance, status) if first == "distance_pulse" else (status, distance)
        self.rx(leading[0], 1, **leading[1])
        self.assertFalse(self.request(True, 1))
        self.assertEqual(self.safety.safety_controls_allowed_mads(), main)
        self.rx("ES_Status", 1)
        self.rx(trailing[0], 1, **trailing[1])
        self.assertTrue(self.request(False))
        self.cycle(main=main, moving=True, speed_kph=142 * 0.057)
        # Releasing the button cannot restore the launch. The development
        # application makes a new start instead, while main stays on.
        self.assertEqual(self.request(True, 1), main and libsafety_py.WRX_CONTINUITY)

  def test_second_stop_requires_its_own_confirmation(self):
    for speed in (1, 12):
      for clutch in (False, True):
        with self.subTest(speed=speed, clutch=clutch):
          self.active()
          self.cycle(moving=True)
          self.stopped()
          self.cycle(moving=True, speed_kph=speed)
          self.assertEqual(self.request(), libsafety_py.WRX_RESTART_REPLAY and speed == 12)
          self.stopped(clutch=clutch)
          self.cycle(moving=True, speed_kph=12)
          self.assertTrue(self.safety.safety_controls_allowed_mads())
          self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY or (libsafety_py.WRX_RESTART_REPLAY and clutch))

  def test_restart_cannot_borrow_a_previous_grant(self):
    for loss in ("withdrawal", "heartbeat_gap", "missing_heartbeat", "acc", "cancel"):
      with self.subTest(loss=loss):
        self.active()
        if loss == "withdrawal":
          self.assertTrue(self.request(False))
        elif loss in ("heartbeat_gap", "missing_heartbeat"):
          self.safety.safety_heartbeat_mads(False)
          if loss == "missing_heartbeat":
            self.rx("Steering_2", 0)
          self.safety.safety_heartbeat_mads(True)
        elif loss == "acc":
          # Simulate controls permission preceding the next ES_Status.
          self.safety.set_controls_allowed(True)
          self.rx("Steering_2", 0)
          self.safety.set_controls_allowed(False)
        else:
          self.cycle(moving=True, pulse=True)
        self.cycle(moving=True)
        self.stopped()
        self.cycle(moving=True, speed_kph=12)
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        # The development application needs no history, only forward motion.
        self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)

  def test_override_before_moving_sample(self):
    self.active()
    # Torque can arrive after TX but before the next wheel report. The
    # pending withdrawal invalidates that request even after torque drops.
    self.rx("Steering_Torque", 0, Steer_Torque_Sensor=libsafety_py.WRX_OVERRIDE_TORQUE)
    self.rx("Steering_Torque", 0)
    self.rx("Wheel_Speeds", 1, **dict.fromkeys(("FL", "FR", "RL", "RR"), 50))
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertTrue(state.wrx_override_pending)
      self.assertEqual(state.wrx_restart, 0)
    self.assertTrue(self.request(False))
    self.stopped()
    self.cycle(moving=True, speed_kph=12)
    self.assertEqual(self.request(), libsafety_py.WRX_CONTINUITY)

  def test_tick_revokes_stale_grant(self):
    self.active()
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_controls_allowed_mads())
    self.safety.set_timer(self.time_us + 1_000_001)
    self.safety.safety_tick()
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertTrue(state.safety_rx_checks_invalid)
      self.assertFalse(state.wrx_main_qualified)
    self.assertFalse(self.request())

  def test_withdrawn_heartbeat_blocks_first_request(self):
    self.active()
    self.safety.safety_heartbeat_mads(False)
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.request())
    for count in range(1, 4):
      self.safety.safety_heartbeat_check()
      self.assertEqual(self.safety.get_controls_allowed_lateral(), count < 3)
    self.safety.safety_heartbeat_mads(True)
    self.assertFalse(self.request())

  def test_secondary_heartbeat_vetoes_same_command(self):
    self.active()
    self.addCleanup(setattr, self.safety, "safety_redundancy_fault", False)
    self.safety.wrx_test_drop_secondary_heartbeat()
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.request())
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.safety.safety_heartbeat_mads(True)
    self.assertFalse(self.request())
    self.assertTrue(self.safety.safety_redundancy_fault)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertFalse(state.wrx_main_qualified)
      self.assertFalse(state.controls_allowed_lateral)
      self.assertFalse(state.wrx_request_prev)
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_secondary_profile_alone_requires_agreement(self):
    # Inject a disagreement while the primary can steer with cruise.
    # The secondary still requires the missing independent heartbeat.
    self.active()
    self.addCleanup(setattr, self.safety, "safety_redundancy_fault", False)
    self.safety.set_controls_allowed(True)
    self.safety.safety_a.state.m_mads_state.system_enabled = False
    self.safety.safety_heartbeat_mads(False)
    self.assertFalse(self.request())
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_brake_cannot_start_a_request(self):
    for mode in (0, ALT.MADS_PAUSE_LATERAL_ON_BRAKE, ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE):
      with self.subTest(mode=mode):
        self.active(mode)
        self.rx("Brake_Status", 1, Brake=1)
        self.assertEqual(self.request(), mode == 0)
        self.assertTrue(self.request(False))
        self.assertFalse(self.request())
        self.rx("Brake_Status", 1, Brake=0)
        self.assertEqual(self.request(), mode != ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE)

  def test_current_inputs_can_veto_a_granted_session(self):
    for name, bus, fields in (
      ("Steering_Torque", 0, {"Steer_Torque_Sensor": libsafety_py.WRX_OVERRIDE_TORQUE}),
      ("ES_DashStatus", 2, {"Cruise_On": 1, "Display_Own_Car": 0}),
      # The development application steers through these while rolling forward.
      *(() if libsafety_py.WRX_CONTINUITY else (
        ("Throttle", 0, {"Engine_RPM": 1000, "Neutral": 1}),
        ("Cruise_Status", 1, {"WRX_Gear_Indicator": 0}),
        ("Cruise_Status", 1, {"WRX_Gear_Indicator": 2, "Clutch_Depressed": 1}))),
    ):
      with self.subTest(message=name, fields=fields):
        self.active()
        self.rx(name, bus, **fields)
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        self.assertFalse(self.request())
        self.assertTrue(self.request(False))

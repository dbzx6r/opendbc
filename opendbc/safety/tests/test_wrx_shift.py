"""Exercise WRX clutch transitions through the real RX and TX hooks."""
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_subaru import WrxMadsFixture


class TestWrxShift(WrxMadsFixture):
  # First equal-wheel code at or above 10 mph on C3, 16 mph on the legacy replay.
  SHIFT_MIN = 283 if libsafety_py.WRX_CONTINUITY else 452

  def gear(self, gear, clutch):
    self.rx("Cruise_Status", 1, WRX_Gear_Indicator=gear, Clutch_Depressed=clutch)

  def wheels(self, raw):
    self.rx("Wheel_Speeds", 1, **dict.fromkeys(("FL", "FR", "RL", "RR"), raw * 0.057))

  def rolling(self, gear=2):
    self.slow_session()
    self.cycle(moving=True)
    self.gear(gear, False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.request())
    self.wheels(600)  # A later moving sample confirms the independent request.

  def check_shift(self, allowed=True):
    expected = libsafety_py.WRX_SHIFT_REPLAY and allowed
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.request(), expected)
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertEqual(state.wrx_request_prev, expected)

  def shifting(self):
    self.rolling()
    self.gear(0, True)
    self.check_shift()

  def test_forward_gears_and_neutral_during_clutch_hold(self):
    for gear in range(1, 7):
      for indicated in (0, gear):
        with self.subTest(gear=gear, indicated=indicated):
          self.rolling(gear)
          self.gear(indicated, True)
          self.check_shift()
          self.rx("Throttle", 0, Engine_RPM=1200, Neutral=1)
          self.gear(0, True)
          self.check_shift()
          self.rx("Throttle", 0, Engine_RPM=1200)
          self.gear(gear % 6 + 1, False)
          self.assertTrue(self.request())
          self.wheels(600)
          self.gear(0, True)
          self.check_shift()

  def test_no_initial_activation_with_clutch_down(self):
    for initial_request in (False, True):
      with self.subTest(initial_request=initial_request):
        self.slow_session()
        self.cycle(moving=True)
        if initial_request:
          self.assertTrue(self.request())
        self.gear(2, True)
        self.wheels(600)  # Too late to qualify the clutch edge.
        self.check_shift(False)

  def test_clutch_must_precede_loss_of_gear_or_neutral(self):
    for neutral in (False, True):
      with self.subTest(neutral=neutral):
        self.rolling()
        if neutral:
          self.rx("Throttle", 0, Engine_RPM=1200, Neutral=1)
        else:
          self.gear(0, False)
        self.gear(0, True)
        self.check_shift(False)

  def test_inconsistent_armed_state_cannot_grant_a_shift(self):
    # Fault injection. Normal RX or TX would already have disarmed the
    # shift. The clutch edge must still validate the preceding inputs.
    for field, value in (("wrx_request_prev", False), ("wrx_clutch", True), ("wrx_gear", False), ("wrx_neutral", True)):
      with self.subTest(field=field):
        self.rolling()
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          setattr(state, field, value)
        self.gear(2, True)
        self.check_shift(False)

  def test_restart_below_normal_entry_speed_cannot_arm_a_shift(self):
    self.rolling()
    self.gear(0, True)
    self.wheels(0)
    self.assertTrue(self.request(False))
    self.gear(1, False)
    for raw in (282, 283, 452):
      with self.subTest(raw=raw):
        self.wheels(raw)
        self.assertEqual(self.request(), libsafety_py.WRX_RESTART_REPLAY)
        self.wheels(raw)
        self.gear(0, True)
        self.check_shift(libsafety_py.WRX_CONTINUITY and raw >= self.SHIFT_MIN)
        self.gear(1, False)

  def test_hold_speed_boundary_at_entry_and_during_shift(self):
    for entered in (False, True):
      for raw in (282, 283, 451, 452):
        with self.subTest(entered=entered, raw=raw):
          if entered:
            self.shifting()
          else:
            self.rolling()
          self.wheels(raw)
          self.gear(2, True)
          self.check_shift(raw >= self.SHIFT_MIN)

  def test_speed_recovery_does_not_start_a_shift(self):
    self.rolling()
    self.wheels(self.SHIFT_MIN - 1)
    self.gear(0, True)
    self.wheels(self.SHIFT_MIN)
    self.check_shift(False)

  def test_prior_active_request_age_at_entry_and_during_shift(self):
    for entered in (False, True):
      for age in (99_999, 100_000):
        with self.subTest(entered=entered, age=age):
          if entered:
            self.shifting()
          else:
            self.rolling()
          self.safety.set_timer(self.time_us + age)
          if not entered:
            self.gear(2, True)
          self.check_shift(age < 100_000)

  def test_held_clutch_cannot_extend_three_seconds(self):
    self.shifting()
    start = self.time_us
    for _ in range(59):
      self.cycle(moving=True, clutch=True, neutral=True)
      self.check_shift()
    self.safety.set_timer(start + 2_999_999)
    self.check_shift()
    self.safety.set_timer(start + 3_000_000)
    self.check_shift(False)
    self.gear(2, True)
    self.check_shift(False)

  def test_brake_before_or_during_shift(self):
    for entered in (False, True):
      with self.subTest(entered=entered):
        if entered:
          self.shifting()
        else:
          self.rolling()
        self.rx("Brake_Status", 1, Brake=1)
        if not entered:
          # The default brake policy permits continued in-gear steering.
          self.assertTrue(self.request())
          self.gear(2, True)
        self.check_shift(False)

  def test_transient_withdrawals_cannot_rearm_held_clutch(self):
    # Interrupt and clear the signal between two TX calls. No rejected
    # request should be necessary to notice the withdrawal.
    for event in ("brake", "speed", "heartbeat", "inactive", "neutral_release", "gear_release", "override"):
      with self.subTest(event=event):
        self.shifting()
        if event == "brake":
          self.rx("Brake_Status", 1, Brake=1)
          self.rx("Brake_Status", 1)
        elif event == "speed":
          self.wheels(self.SHIFT_MIN - 1)
          self.wheels(600)
        elif event == "heartbeat":
          self.safety.safety_heartbeat_mads(False)
          self.safety.safety_heartbeat_mads(True)
        elif event == "inactive":
          self.assertTrue(self.request(False))
        elif event == "neutral_release":
          self.rx("Throttle", 0, Engine_RPM=1200, Neutral=1)
          self.gear(0, False)
          self.gear(0, True)
        elif event == "gear_release":
          self.gear(2, False)
          self.gear(2, True)
        else:
          self.rx("Steering_Torque", 0, Steer_Torque_Sensor=81)
          self.rx("Steering_Torque", 0)
        self.check_shift(False)
        self.assertTrue(self.request(False))
        self.cycle(moving=True, clutch=True)
        self.check_shift(False)
        self.cycle(moving=True)
        self.assertTrue(self.request())
        self.wheels(600)
        self.gear(2, True)
        self.check_shift()

  def test_missed_withdrawal_cannot_carry_through_shift_or_speed_dip(self):
    for event in ("brake", "release", "speed"):
      with self.subTest(event=event):
        self.rolling()
        if event == "speed":
          # Cross the in-gear hold boundary, independently of clutch carry.
          threshold = 85 if libsafety_py.WRX_CONTINUITY else 452
          self.wheels(threshold - 1)
          self.wheels(threshold)
        else:
          self.gear(0, True)
          if event == "brake":
            self.rx("Brake_Status", 1, Brake=1)
          else:
            self.gear(0, False)
          self.gear(2, False)
        # No inactive TX between interruption and gear/speed recovery.
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          self.assertFalse(state.wrx_request_prev)
        self.rx("Steering_2", 0, Steering_Angle=30 if event == "release" else 0)
        self.assertFalse(self.request())
        self.rx("Steering_2", 0)
        self.assertTrue(self.request(False))
        self.cycle(moving=True)
        self.assertTrue(self.request())

  def test_first_inhibiting_frame_blocks_shift(self):
    for name, bus, fields in (
      ("Cruise_Status", 1, {"WRX_Gear_Indicator": 7, "Clutch_Depressed": 1}),
      ("WRX_Direction", 1, {"State_1": 1, "State_2": 1, "State_3": 3, "State_4": 1}),
      ("WRX_Cruise_Status", 1, {"Cruise_On": 0}),
      ("WRX_Cruise_Status", 1, {"Cruise_On": 1, "Cruise_Cancel": 1}),
      ("ES_Distance", 1, {"Cruise_Cancel": 1}),
      ("ES_LKAS_ANGLE", 2, {"LKAS_Request": 1}),
      ("Steering_Torque", 0, {"Steer_Torque_Sensor": -81}),
    ):
      with self.subTest(name=name, fields=fields):
        self.shifting()
        self.rx(name, bus, **fields)
        self.check_shift(False)

  def test_stale_inputs_revoke_session_during_shift(self):
    self.shifting()
    self.safety.set_timer(self.time_us + 150_001)
    self.check_shift(False)
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_acc_handoff_cannot_preserve_independent_shift(self):
    self.shifting()
    self.rx("ES_Status", 1, Cruise_Activated=1)
    self.rx("ES_Distance", 1)
    self.rx("WRX_Cruise_Status", 1, Cruise_On=1)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.request())  # Normal ACC authorization is separate.
    self.cycle(moving=True, clutch=True)
    self.check_shift(False)

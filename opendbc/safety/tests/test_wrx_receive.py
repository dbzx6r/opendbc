"""Receive-side protections shared by the standard and restart replay WRX profiles."""
from opendbc.safety import ALTERNATIVE_EXPERIENCE as ALT
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_subaru import WrxMadsFixture


class TestWrxReceive(WrxMadsFixture):
  def assert_revoked(self):
    for state in (self.safety.safety_a.state, self.safety.safety_b.state):
      self.assertFalse(state.wrx_main_qualified)
      self.assertFalse(state.wrx_request_prev)
      self.assertFalse(state.m_mads_state.controls_requested_lateral)
    self.assertFalse(self.safety.safety_controls_allowed_mads())
    self.assertFalse(self.request())

  def test_receive_health_loss_before_next_sample(self):
    # Inject the same fault into both copies to test freshness independently
    # of the redundancy check. One wrong counter is already too many here.
    for field, value in (("msg_seen", False), ("valid_checksum", False), ("valid_quality_flag", False),
                         ("lagging", True), ("wrong_counters", 1)):
      with self.subTest(field=field):
        self.slow_session()
        for state in (self.safety.safety_a.state, self.safety.safety_b.state):
          setattr(state.rx_status[0], field, value)
        self.rx("ES_LKAS_State", 2)
        self.assert_revoked()

  def test_fault_cannot_be_cleared_by_ready(self):
    for fault in ("safety_rx_checks_invalid", "relay_malfunction", "safety_redundancy_fault"):
      with self.subTest(fault=fault):
        self.slow_session()
        if fault == "safety_redundancy_fault":
          self.safety.safety_redundancy_fault = True
        else:
          for state in (self.safety.safety_a.state, self.safety.safety_b.state):
            setattr(state, fault, True)
        try:
          self.rx("ES_LKAS_State", 2, LKAS_Dash_State=1)
          self.assert_revoked()
        finally:
          self.safety.safety_redundancy_fault = False

  def test_malformed_monitored_frame(self):
    for field in ("data_len_code", "returned", "rejected", "extended"):
      with self.subTest(field=field):
        self.slow_session()
        msg = self.pack("ES_LKAS_State", 2, {})
        setattr(msg[0], field, 7 if field == "data_len_code" else 1)
        self.safety.safety_rx_hook(msg)
        self.assert_revoked()

  def test_brief_override_requires_inactive_command(self):
    for sign in (-1, 1):
      with self.subTest(sign=sign):
        self.slow_session()
        self.cycle(moving=True)
        self.rx("Steering_Torque", 0, Steer_Torque_Sensor=sign * 80)
        self.assertTrue(self.request())
        self.rx("Steering_Torque", 0, Steer_Torque_Sensor=sign * libsafety_py.WRX_OVERRIDE_TORQUE)
        self.rx("Steering_Torque", 0)
        self.assertTrue(self.safety.safety_controls_allowed_mads())
        self.assertFalse(self.request())
        self.assertTrue(self.request(False))
        self.assertTrue(self.request())

  def test_disengage_on_brake_does_not_leave_a_deferred_request(self):
    self.start(mode=ALT.ENABLE_MADS | ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE)
    for _ in range(3):
      self.cycle(main=False, moving=True)
    self.cycle(pulse=True, moving=True)
    self.cycle(moving=True)
    self.assertTrue(self.request())
    for brake in (True, True, False):
      self.cycle(moving=True, brake=brake)
      for state in (self.safety.safety_a.state, self.safety.safety_b.state):
        self.assertTrue(state.wrx_main_qualified)
        self.assertFalse(state.m_mads_state.controls_requested_lateral)
      self.assertFalse(self.safety.safety_controls_allowed_mads())
      self.assertFalse(self.request())

  def test_inhibit_requires_clear_sample_and_new_session(self):
    for name, bus, fault, clear in (
      ("Steering_Torque", 0, {"Steer_Error_2": 1}, {}),
      ("Steering_Torque", 0, {"Steer_Warning": 1}, {}),
      ("Cruise_Status", 1, {"WRX_Gear_Indicator": 7}, {"WRX_Gear_Indicator": 6}),
      ("ES_DashStatus", 2, {"Cruise_Fault": 1}, {"Cruise_On": 1, "Display_Own_Car": 1}),
      ("ES_DashStatus", 2, {"Conventional_Cruise": 1}, {"Cruise_On": 1, "Display_Own_Car": 1}),
    ):
      with self.subTest(name=name, fault=fault):
        self.slow_session()
        self.cycle(moving=True)
        self.assertTrue(self.request())
        self.rx(name, bus, **(clear | fault))
        self.assert_revoked()
        inhibited = self.safety.safety_a.state.wrx_inhibits
        self.assertNotEqual(inhibited, 0)
        self.rx("Steering_2", 0)
        self.assertEqual(self.safety.safety_a.state.wrx_inhibits, inhibited)
        self.rx(name, bus, **clear)
        self.assertEqual(self.safety.safety_a.state.wrx_inhibits, 0)
        self.cycle(moving=True)
        self.assert_revoked()

  def test_main_release_during_inhibit_does_not_arm_later(self):
    for condition in ("direction", "brake", "torque"):
      with self.subTest(condition=condition):
        self.start()
        for _ in range(3):
          self.cycle(main=False, moving=True)
        self.cycle(pulse=True, moving=True)
        self.rx("ES_Status", 1)
        self.rx("ES_Distance", 1)
        if condition == "brake":
          self.rx("Brake_Status", 1, Brake=1)
        elif condition == "torque":
          self.rx("Steering_Torque", 0, Steer_Torque_Sensor=-81)
        else:
          # A direction frame before the release would itself revoke the
          # pending cycle. Isolate the release's own check of this state.
          for state in (self.safety.safety_a.state, self.safety.safety_b.state):
            state.wrx_direction_ambiguous = True
        self.rx("WRX_Cruise_Status", 1, Cruise_On=1)
        self.assert_revoked()
        self.cycle(moving=True)
        self.assert_revoked()

  def test_stopped_ambiguity_requires_dashboard_and_independent_grant(self):
    for loss in ("dashboard", "acc", "lateral"):
      with self.subTest(loss=loss):
        self.stop()
        if loss == "dashboard":
          self.rx("ES_DashStatus", 2, Cruise_On=1, Display_Own_Car=0)
        else:
          # Change the permission independently of cruise frame ordering.
          for state in (self.safety.safety_a.state, self.safety.safety_b.state):
            if loss == "acc":
              state.controls_allowed = True
            else:
              state.controls_allowed_lateral = False
          self.rx("Steering_2", 0)
        self.assert_revoked()
        self.cycle()
        self.cycle(moving=True)
        self.assert_revoked()

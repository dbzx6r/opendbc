import unittest

from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE as ALT
from opendbc.safety.tests import common
from opendbc.safety.tests.libsafety import libsafety_py


class TestWrxMadsSetup(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.subaru
  SAFETY_PARAM = 0x109

  def assert_rejected(self, mode=ALT.ENABLE_MADS):
    # Failure must leave the RX checks and both copies of the existing state untouched.
    before = [common.state_buffer(copy)[:] for copy in ("safety_a", "safety_b")]
    self.assertFalse(self.safety.wrx_test_configure(mode))
    self.assertEqual(before, [common.state_buffer(copy)[:] for copy in ("safety_a", "safety_b")])
    self.assertFalse(self.safety.safety_controls_allowed_mads())

  def test_supported_modes_and_blind_spot_monitor(self):
    for param, bsd in ((0x109, True), (0x209, False)):
      for brake in (0, ALT.MADS_PAUSE_LATERAL_ON_BRAKE, ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE):
        with self.subTest(param=param, brake=brake):
          self.assertEqual(self.safety.set_safety_hooks(self.SAFETY_MODEL, param), 0)
          mode = ALT.ENABLE_MADS | brake
          self.safety.set_alternative_experience(mode)
          self.assertTrue(self.safety.wrx_test_configure(mode))
          for copy in (self.safety.safety_a, self.safety.safety_b):
            mads = copy.state.m_mads_state
            self.assertTrue(mads.system_enabled)
            self.assertEqual(mads.pause_lateral_on_brake, brake == ALT.MADS_PAUSE_LATERAL_ON_BRAKE)
            self.assertEqual(mads.disengage_lateral_on_brake, brake == ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE)
            cfg = copy.setup.current_safety_config
            addresses = {cfg.rx_checks[i].msg[0].addr for i in range(cfg.rx_checks_len)}
            self.assertEqual(0x228 in addresses, bsd)
            self.assertIn(0x124, addresses)
          self.assert_rejected(mode)  # already configured

  def test_invalid_or_mismatched_mode(self):
    self.assert_rejected()  # init_tests has selected DEFAULT
    for mode in (ALT.DEFAULT, ALT.ENABLE_MADS | ALT.MADS_PAUSE_LATERAL_ON_BRAKE | ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE):
      with self.subTest(mode=mode):
        self.safety.set_alternative_experience(mode)
        self.assert_rejected(mode)

  def test_wrong_model_or_steering_configuration(self):
    for model, param in ((CarParams.SafetyModel.noOutput, 0x109), (self.SAFETY_MODEL, 0x101), (self.SAFETY_MODEL, 0x9)):
      with self.subTest(model=model, param=param):
        self.assertEqual(self.safety.set_safety_hooks(model, param), 0)
        self.safety.set_alternative_experience(ALT.ENABLE_MADS)
        self.assert_rejected()

  def test_setup_after_first_rx(self):
    self.safety.set_alternative_experience(ALT.ENABLE_MADS)
    packer = common.CANPackerSafety("subaru_global_2017_generated")
    self.assertTrue(self.safety.safety_rx_hook(packer.make_can_msg_safety("Steering_2", 0, {})))
    self.assert_rejected()

  def test_redundancy_fault(self):
    self.safety.set_alternative_experience(ALT.ENABLE_MADS)
    self.safety.safety_redundancy_fault = True
    try:
      self.assert_rejected()
    finally:
      self.safety.safety_redundancy_fault = False

  def test_inconsistent_copies(self):
    self.safety.set_alternative_experience(ALT.ENABLE_MADS)
    self.safety.safety_heartbeat_mads(True)
    self.safety.wrx_test_drop_secondary_heartbeat()
    try:
      self.assert_rejected()
    finally:
      self.safety.safety_heartbeat_mads(False)


class TestMadsState(unittest.TestCase):
  # These unit tests call the shared state machine on the selected copy.
  # Reset both copies afterwards so the single-copy inputs cannot affect other tests.
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, 0x109), 0)
    self.addCleanup(self.safety.set_safety_hooks, CarParams.SafetyModel.subaru, 0x109)
    self.safety.init_tests()
    self.state = self.safety.safety_a.state
    self.mads = self.state.m_mads_state

  def update(self, *, main=True, acc=False, brake=False, disengage=False):
    self.safety.mads_state_update(True, main, acc, brake, disengage)
    return self.state.controls_allowed_lateral

  def test_disabled_never_authorizes(self):
    self.safety.mads_set_system_state(False, False, False)
    self.assertFalse(self.update())
    self.assertFalse(self.update(acc=True))

  def test_button_edges_and_steering_disengagement(self):
    self.assertTrue(self.safety.wrx_mads_init(ALT.ENABLE_MADS, True))
    self.assertTrue(self.update())
    self.assertTrue(self.update(acc=True))  # already allowed on main
    self.assertFalse(self.update(disengage=True))
    self.assertFalse(self.update())
    self.state.mads_button_press = 1
    self.assertTrue(self.update())
    self.assertFalse(self.update(disengage=True))
    self.assertFalse(self.update())  # held button
    self.state.mads_button_press = 0
    self.assertFalse(self.update())
    self.state.mads_button_press = 1
    self.assertTrue(self.update())
    self.assertFalse(self.update(main=False))

  def test_disengage_on_brake_requires_new_request(self):
    self.safety.mads_set_system_state(True, True, False)
    self.assertTrue(self.update())
    self.assertFalse(self.update(brake=True))
    self.assertFalse(self.update())
    self.assertTrue(self.update(acc=True))

  def test_pause_only_resumes_for_brake_alone(self):
    self.safety.mads_set_system_state(True, False, True)
    self.assertTrue(self.update())
    self.assertFalse(self.update(brake=True))
    self.assertFalse(self.update(brake=True))
    self.assertTrue(self.update())
    self.assertFalse(self.update(brake=True))
    self.assertFalse(self.update(brake=True, disengage=True))
    self.assertFalse(self.update())  # second reason while paused
    self.assertTrue(self.update(acc=True))
    self.assertFalse(self.update(brake=True, disengage=True))
    self.assertFalse(self.update())  # steering disengaged before pause could start

  def test_heartbeat_misses_must_be_consecutive(self):
    self.safety.mads_set_system_state(True, False, False)
    self.assertTrue(self.update())
    for _ in range(2):
      self.safety.mads_heartbeat_engaged_check()
      self.assertTrue(self.state.controls_allowed_lateral)
    self.safety.safety_heartbeat_mads(True)
    self.safety.mads_heartbeat_engaged_check()
    self.assertEqual(self.state.heartbeat_engaged_mads_mismatches, 0)
    self.safety.safety_heartbeat_mads(False)
    for count in (1, 2, 3):
      self.safety.mads_heartbeat_engaged_check()
      self.assertEqual(self.state.heartbeat_engaged_mads_mismatches, count)
      self.assertEqual(self.state.controls_allowed_lateral, count < 3)
    self.safety.safety_heartbeat_mads(True)
    self.safety.mads_heartbeat_engaged_check()
    self.assertEqual(self.state.heartbeat_engaged_mads_mismatches, 0)
    self.assertFalse(self.update())

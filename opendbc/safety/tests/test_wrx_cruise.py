"""Exercise the three-message WRX switch decoder independently of the common RX filter."""
import unittest

from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

# WrxCruiseOutcome in modes/subaru_wrx.h
NO_CHANGE, MAIN_ON, MAIN_OFF, ACC_TO_STANDBY, MAIN_ON_RELEASE = range(5)


class TestWrxCruise(unittest.TestCase):
  def setUp(self):
    self.pack = CANPackerSafety("subaru_global_2017_generated").make_can_msg_safety
    self.state = libsafety_py.ffi.new("WrxCruiseMonitor *")

  def frames(self, counter, *, main=False, acc=False, pulse=False, distance=None):
    return (
      self.pack("WRX_Cruise_Status", 1, {"COUNTER": counter, "Cruise_On": main, "Cruise_Cancel": pulse}),
      self.pack("ES_Status", 1, {"COUNTER": counter, "Cruise_Activated": acc}),
      self.pack("ES_Distance", 1, {"COUNTER": counter, "Cruise_Cancel": pulse if distance is None else distance}),
    )

  def rx(self, msg, expected=NO_CHANGE, now=0):
    self.assertEqual(libsafety_py.libsafety.wrx_test_cruise_frame(self.state, msg, now), expected)

  def cycle(self, counter, expected=NO_CHANGE, now=0, **values):
    main, status, distance = self.frames(counter, **values)
    self.rx(main, now=now)
    self.rx(status, now=now)
    self.rx(distance, expected, now)
    self.assertEqual(self.state.seen, 0)

  def test_held_pulse_and_counter_wrap(self):
    self.cycle(14)
    self.cycle(15, pulse=True)
    self.assertTrue(self.state.pending)
    self.cycle(0, MAIN_ON, main=True, pulse=True)
    self.cycle(1, main=True, pulse=True)
    self.cycle(2, MAIN_ON_RELEASE, main=True)
    self.cycle(3, main=True)
    self.cycle(4, MAIN_OFF, pulse=True)
    self.cycle(5)

  def test_cancel_does_not_imply_main_edge(self):
    self.cycle(0, main=True)
    self.cycle(1, main=True, pulse=True)
    self.cycle(2, main=True)  # Cancel pulse with no status change.
    self.assertFalse(self.state.pending)
    self.cycle(3, main=True, pulse=True, acc=True)  # ACC rise cannot arm main.
    self.cycle(4, main=True, acc=True)
    self.cycle(5, ACC_TO_STANDBY, main=True, pulse=True)
    self.cycle(6, main=True)
    self.cycle(7, main=True, acc=True)
    self.cycle(8, pulse=True)  # Simultaneous ACC and main fall is not standby.
    self.assertFalse(self.state.main_on)

  def test_ignore_unrelated_and_echoed_frames(self):
    self.cycle(0)
    main, status, distance = self.frames(1, main=True, pulse=True)
    self.rx(status)
    self.rx(self.pack("ES_Brake", 1, {}))
    for field in ("bus", "returned", "rejected", "extended"):
      with self.subTest(field=field):
        invalid = self.frames(1)[0]
        setattr(invalid, field, 0 if field == "bus" else 1)
        self.rx(invalid)
        self.assertEqual(self.state.seen, 2)
    self.rx(distance)
    self.rx(main, MAIN_ON)

  def test_malformed_cycle_discards_pending_edge(self):
    for defect in ("length", "checksum", "fault", "duplicate", "mismatched_pulse", "acc_without_main"):
      with self.subTest(defect=defect):
        self.cycle(0)
        self.cycle(1, pulse=True)
        self.assertTrue(self.state.pending)
        if defect == "mismatched_pulse":
          self.cycle(2, main=True, pulse=True, distance=False)
        elif defect == "acc_without_main":
          self.cycle(2, acc=True, pulse=True)
        else:
          main, status, _ = self.frames(2, main=True, pulse=True)
          self.rx(main)
          if defect == "length":
            status.data_len_code = 7
          elif defect == "checksum":
            status.data[0] ^= 1
          elif defect == "fault":
            status = self.pack("ES_Status", 1, {"COUNTER": 2, "Cruise_Fault": 1})
          else:
            status = main
          self.rx(status)
        self.assertFalse(self.state.previous_valid)
        self.assertFalse(self.state.pending)
        self.assertEqual(self.state.seen, 0)
        self.cycle(3, main=True, pulse=True)
        self.cycle(4, main=True)
        self.cycle(5, MAIN_OFF, pulse=True)

  def test_counter_gap_cannot_complete_an_old_pulse(self):
    self.cycle(0)
    self.rx(self.frames(1, pulse=True)[0])
    self.cycle(2, main=True, pulse=True)
    self.assertTrue(self.state.previous_valid)
    self.assertTrue(self.state.previous_main)
    self.cycle(3, main=True)
    self.cycle(5, pulse=True)
    self.assertFalse(self.state.previous_main)

  def test_timeout_across_clock_wrap(self):
    for elapsed, outcome in ((150_000, MAIN_ON), (150_001, NO_CHANGE)):
      with self.subTest(elapsed=elapsed):
        self.cycle(0, now=2**32 - 100_000)
        self.cycle(1, outcome, now=elapsed - 100_000, main=True, pulse=True)
        self.assertTrue(self.state.previous_valid)
        self.assertEqual(self.state.main_on_held, outcome == MAIN_ON)

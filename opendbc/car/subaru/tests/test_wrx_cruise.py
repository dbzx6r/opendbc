import unittest
from itertools import permutations, product

from opendbc.can import CANPacker
from opendbc.car.subaru.wrx_cruise import CruiseOutcome, WrxCruiseSwitch

DBC = "subaru_global_2017_generated"


class TestWrxCruiseSwitch(unittest.TestCase):
  def setUp(self):
    self.pack = CANPacker(DBC).make_can_msg

  @staticmethod
  def observe(switch, now_ns, frames, valid=True):
    switch.update(now_ns, frames, valid)
    return switch.outcome

  def cycle(self, counter, main=False, acc=False, pulse=False, *, split=False, fault=False):
    return (
      self.pack("WRX_Cruise_Status", 1, {"COUNTER": counter, "Cruise_On": main, "Cruise_Cancel": pulse, "Cruise_Fault": fault}),
      self.pack("ES_Status", 1, {"COUNTER": counter, "Cruise_Activated": acc}),
      self.pack("ES_Distance", 1, {"COUNTER": counter, "Cruise_Cancel": pulse != split}),
    )

  def test_signals(self):
    # Check the bit positions independently of the generated DBC decoder.
    address, data, bus = self.cycle(9, main=True, pulse=True, fault=True)[0]
    self.assertEqual((address, bus, data[1], data[7]), (0x22C, 1, 0xA9, 1))
    for gear in range(8):
      address, data, bus = self.pack("Cruise_Status", 1, {"WRX_Gear_Indicator": gear, "Clutch_Depressed": 1})
      self.assertEqual((address, bus, data[4], data[5]), (0x241, 1, gear << 3, 0x80))

  def test_acc_after_withdrawal_needs_one_complete_new_cycle(self):
    switch = WrxCruiseSwitch()
    self.observe(switch, 1_000_000, self.cycle(0))
    old, new = (self.cycle(i, main=True, acc=True) for i in (1, 2))
    self.observe(switch, 50_000_000, old[:1])
    withdrawal = 55_000_000
    self.observe(switch, 60_000_000, old[1:])
    self.assertFalse(switch.acc_active_since(withdrawal))
    self.observe(switch, 100_000_000, new[:1])
    self.assertFalse(switch.acc_active_since(withdrawal))
    self.observe(switch, 110_000_000, new[1:])
    self.assertTrue(switch.acc_active_since(withdrawal))
    self.assertFalse(switch.acc_active_since(100_000_000))
    self.observe(switch, 150_000_000, self.cycle(3, main=True, acc=True, pulse=True))
    self.assertFalse(switch.acc_active_since(withdrawal))

  def test_switch_order(self):
    # All six arrival orders, including a delayed state change and a 4-bit counter wrap.
    for order, delay in product(permutations(range(3)), (False, True)):
      cycle = self.cycle
      frames = [cycle(14), cycle(15, not delay, False, True), cycle(0, True, False, True),
                cycle(1, True), cycle(2, True, True), cycle(3, True, delay, True), cycle(4, True, False, True),
                cycle(5, True), cycle(6, delay, False, True), cycle(7, False, False, True), cycle(8)]
      expected = {1 + delay: CruiseOutcome.MAIN_ON, 3: CruiseOutcome.MAIN_ON_RELEASE,
                  5 + delay: CruiseOutcome.ACC_TO_STANDBY, 8 + delay: CruiseOutcome.MAIN_OFF}
      switch = WrxCruiseSwitch()
      self.observe(switch, 1_000_000, cycle(13))
      for i, packets in enumerate(frames):
        for j, k in enumerate(order):
          now = ((i + 1) * 50 + j * 5) * 1_000_000
          outcome = self.observe(switch, now, [packets[k]])
          self.assertEqual(outcome, expected.get(i, CruiseOutcome.NONE) if j == 2 else CruiseOutcome.NONE, (i, order, delay))
        self.assertEqual(switch.in_standby_pulse, 5 + delay <= i <= 6 or (i == 8 and delay) or 1 + delay <= i <= 2)

  def test_main_available_follows_main_not_acc(self):
    switch = WrxCruiseSwitch()
    cycles = [self.cycle(0, True), self.cycle(1), self.cycle(2, True, pulse=True), self.cycle(3, True),
              self.cycle(4, True, True), self.cycle(5, True, True, True), self.cycle(6, True, False, True), self.cycle(7, True)]
    for i, frames in enumerate(cycles):
      switch.update((i + 1) * 50_000_000, frames, True)
      self.assertEqual(switch.main_available, i >= 3)
    # The first raw main-off sample wins, even without a pulse or matching status yet.
    switch.update(450_000_000, [self.cycle(8)[0]], True)
    self.assertFalse(switch.main_available)

  def test_invalid_input_cannot_rearm(self):
    main, status, distance = self.cycle(3, True)
    addr, data, bus = main
    bad = (addr, bytes([data[0] ^ 1]) + data[1:], bus)
    cases = ((200, [bad], True), (200, [(addr, data[:-1], bus)], True), (200, [status, status], True),
             (200, self.cycle(3, True, fault=True), True), (200, [self.cycle(4, True)[2]], True),
             (301, [], True), (149, [], True), (200, [main, status, distance], False))
    for ms, frames, valid in cases:
      with self.subTest(ms=ms, frames=frames):
        switch = WrxCruiseSwitch()
        for i, batch in enumerate((self.cycle(0), self.cycle(1, True, pulse=True), self.cycle(2, True))):
          switch.update((i + 1) * 50_000_000, batch, True)
        self.assertTrue(switch.main_available)
        switch.update(ms * 1_000_000, frames, valid)
        self.assertFalse(switch.main_available)
        for i in range(4, 8):
          switch.update((ms + 50 * (i - 3)) * 1_000_000, self.cycle(i, True), True)
          self.assertFalse(switch.main_available)

  def test_switch_recovers_after_partial_cycle(self):
    # A partial cycle at reconnect must not poison all subsequent cycles.
    for order, missing, cancel in product(permutations(range(3)), (1, 2), (False, True)):
      with self.subTest(order=order, missing=missing, cancel=cancel):
        switch = WrxCruiseSwitch()
        self.observe(switch, 1_000_000, self.cycle(12))
        groups = (self.cycle(13), self.cycle(14, cancel, cancel), self.cycle(15, cancel, cancel),
                  self.cycle(0, True, False, True), self.cycle(1, True))
        expected = {3: CruiseOutcome.ACC_TO_STANDBY if cancel else CruiseOutcome.MAIN_ON}
        if not cancel:
          expected[4] = CruiseOutcome.MAIN_ON_RELEASE
        for i, packets in enumerate(groups):
          for j, k in enumerate(order):
            if i == 0 and j < missing:
              continue
            now = ((i + 1) * 50 + j * 2) * 1_000_000
            outcome = self.observe(switch, now, [packets[k]])
            self.assertEqual(outcome, expected.get(i, CruiseOutcome.NONE) if j == 2 else CruiseOutcome.NONE, (i, j))

  def test_main_release_requires_uninterrupted_standby(self):
    for case in ("valid", "acc", "off", "acc_at_release", "off_at_release", "split", "fault", "skipped", "timeout", "invalid"):
      with self.subTest(case=case):
        switch = WrxCruiseSwitch()
        frames = [self.cycle(0), self.cycle(1, True, False, True),
                  self.cycle(2, case != "off", case == "acc", True, split=case == "split", fault=case == "fault"),
                  self.cycle(4 if case == "skipped" else 3, case != "off_at_release", case == "acc_at_release"),
                  self.cycle(5 if case == "skipped" else 4, True)]
        for i, packets in enumerate(frames):
          now = (i + 1) * 50_000_000 + (100_000_001 if i >= 3 and case == "timeout" else 0)
          outcome = self.observe(switch, now, packets, valid=not (case == "invalid" and i == 2))
          expected = CruiseOutcome.MAIN_ON if i == 1 else CruiseOutcome.NONE
          if case == "valid" and i == 3:
            expected = CruiseOutcome.MAIN_ON_RELEASE
          self.assertEqual(outcome, expected, i)

  def test_switch_discards_incomplete_history(self):
    for case in ("valid", "split", "missed", "fault", "duplicate", "timeout", "corrupt", "contradiction", "unpaired", "startup"):
      with self.subTest(case=case):
        switch = WrxCruiseSwitch()
        if case != "startup":
          self.observe(switch, 100_000_000, self.cycle(0))
        main, status, distance = self.cycle(1, True, case == "contradiction", True, split=case == "unpaired", fault=case == "fault")
        if case == "missed":
          status = self.cycle(2)[1]
        if case == "corrupt":
          status = (status[0], bytes([status[1][0] ^ 1]) + status[1][1:], status[2])
        if case == "split":
          self.assertEqual(self.observe(switch, 140_000_000, [main, distance]), CruiseOutcome.NONE)
        batch = [status] if case == "split" else [main, distance, status]
        if case == "duplicate":
          batch.append(main)
        now = 251_000_000 if case == "timeout" else 150_000_000
        expected = CruiseOutcome.MAIN_ON if case in ("valid", "split") else CruiseOutcome.NONE
        self.assertEqual(self.observe(switch, now, batch), expected)
        self.assertEqual(self.observe(switch, now + 1, []), CruiseOutcome.NONE)

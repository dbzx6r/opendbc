"""Outcomes of the shared CRUISE switch observed on the 2024 manual WRX.

All three messages share a rolling counter on the recorded car. The two
Cruise_Cancel fields also pulse when turning main on. Track the state
change and the end of that pulse separately. Neither is a steering grant.
"""
from enum import IntEnum

from opendbc.can import CANParser
from opendbc.car import Bus, CanData
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR, DBC, CanBus

WRX_INPUT_TIMEOUT_NS = 150_000_000


def wrx_samples(parser, message, signal):
  # Keep transient vetoes visible through the whole drained CAN batch.
  return parser.vl_all[message][signal] or [parser.vl[message][signal]]


def wrx_standby_drive(cs, pt: CANParser, alt: CANParser, has_bsm: bool, can_packets) -> bool:
  """Check forward gear independently of ACC and its shift grace periods."""
  return (not cs.carNotReady and wrx_standby_motion(cs, pt, alt, has_bsm, can_packets) and
          not any(wrx_samples(pt, "Throttle", "Neutral")) and
          not any(wrx_samples(alt, "Cruise_Status", "Clutch_Depressed")) and
          all(1 <= g <= 6 for g in wrx_samples(alt, "Cruise_Status", "WRX_Gear_Indicator")))


def wrx_standby_motion(cs, pt: CANParser, alt: CANParser, has_bsm: bool, can_packets) -> bool:
  """Validate motion and direction without inferring a gear."""
  if not can_packets or cs.standstill:
    return False
  now = can_packets[-1][0]
  reverse = ("BodyInfo", "BSD_RCTA") if has_bsm else ("BodyInfo",)
  required = ((pt, ("Throttle", *reverse)), (alt, ("Cruise_Status", "WRX_Direction", "Wheel_Speeds")))
  addresses = set()
  for parser, messages in required:
    for name in messages:
      stamp = parser.ts_nanos[name]["COUNTER"]
      if stamp <= 0 or not 0 <= now - stamp <= WRX_INPUT_TIMEOUT_NS:
        return False
      addresses.add((parser.dbc.name_to_msg[name].address, parser.bus))
  # A parser can retain a previous valid sample after a corrupt frame.
  for stamp, frames in can_packets:
    for addr, data, bus in frames:
      if (addr, bus) in addresses and (not 0 <= now - stamp <= WRX_INPUT_TIMEOUT_NS or
                                      len(data) != 8 or data[0] != subaru_checksum(addr, None, bytearray(data))):
        return False
  wheels = (wrx_samples(alt, "Wheel_Speeds", wheel) for wheel in ("FL", "FR", "RL", "RR"))
  return (all(any(speeds) for speeds in zip(*wheels, strict=True)) and
          not any(any(wrx_samples(pt, m, "WRX_Reverse")) for m in reverse) and
          min(wrx_samples(pt, "Throttle", "Engine_RPM")) > 0 and
          all(d == 1 for i in range(1, 5) for d in wrx_samples(alt, "WRX_Direction", f"State_{i}")))


class CruiseOutcome(IntEnum):
  NONE = 0
  MAIN_ON = 1
  MAIN_OFF = 2
  ACC_TO_STANDBY = 3
  MAIN_ON_RELEASE = 4


class WrxCruiseSwitch:
  MESSAGES = ("WRX_Cruise_Status", "ES_Status", "ES_Distance")

  def __init__(self):
    # Keep this input independent of the stock interface's lazy subscriptions.
    self.parser = CANParser(DBC[CAR.SUBARU_WRX_2024][Bus.pt], [(name, 20) for name in self.MESSAGES], CanBus.alt)
    self.main_available = False
    self.outcome = CruiseOutcome.NONE
    self._parts: dict[str, tuple[int, bool, bool]] = {}
    self._counter = -1
    self._stamp = 0
    self._cycle_start = 0
    self._last_update = 0
    self._previous: tuple[bool, bool, bool] | None = None
    self._pending = False
    self._main_on_pulse = False

  def acc_active_since(self, stamp_ns: int) -> bool:
    """Require a complete, uncancelled ACC cycle received after withdrawal."""
    return self._previous == (True, True, False) and self._cycle_start > stamp_ns

  @property
  def main_on(self) -> bool:
    return self._previous is not None and self._previous[0]

  @property
  def in_standby_pulse(self) -> bool:
    return self._previous == (True, False, True) and all(c == (self._counter + 1) % 16 for c, _, _ in self._parts.values())

  def reset(self) -> None:
    self.main_available = False
    self._parts.clear()
    self._previous = None
    self._pending = False
    self._main_on_pulse = False
    self.outcome = CruiseOutcome.NONE

  def update(self, now_ns: int, frames: list[CanData], valid: bool) -> None:
    """Decode one CAN batch. main_available is the input to MadsMainCruiseAllowed."""
    self.outcome = CruiseOutcome.NONE
    relevant = [f for f in frames if f[2] == CanBus.alt and f[0] in self.parser.addresses]
    previous_time, self._last_update = self._last_update, now_ns
    if not valid or now_ns <= 0 or now_ns < previous_time or any(len(data) != 8 for _, data, _ in relevant):
      self.reset()
      return
    if now_ns - self._stamp > WRX_INPUT_TIMEOUT_NS:
      self.reset()
    if not relevant:
      return
    # A rejected checksum must invalidate the observation even before can_valid
    # times out. Each of the three messages can occur at most once per batch.
    received = self.parser.update([(now_ns, relevant)])
    if len(received) != len(relevant) or not self.parser.can_valid:
      self.reset()
      return

    batch_counter = None
    for name in self.MESSAGES:
      samples = self.parser.vl_all[name]
      counters = samples["COUNTER"]
      if not counters:
        continue
      # The parser keeps only the last timestamp per message. Don't
      # invent an order for multiple cycles delivered in one update.
      if len(counters) != 1 or samples["Cruise_Fault"][0]:
        self.reset()
        return
      counter = int(counters[0])
      if self._previous is not None and counter != (self._counter + 1) % 16:
        self.reset()
      if batch_counter is not None and counter != batch_counter:
        self.reset()
        return
      batch_counter = counter
      # A partial older cycle cannot consume the first sample of every
      # subsequent cycle. Discard its history and start a new baseline.
      if self._parts and next(iter(self._parts.values()))[0] != counter:
        self.reset()
      if name in self._parts:
        self.reset()
        return
      if self._previous is None and not self._parts:
        self._stamp = now_ns
      state = False
      if name == "WRX_Cruise_Status":
        state = bool(samples["Cruise_On"][0])
        if not state:
          # Main off is authoritative even before the other messages arrive.
          self.main_available = False
      elif name == "ES_Status":
        state = bool(samples["Cruise_Activated"][0])
      pulse = name != "ES_Status" and bool(samples["Cruise_Cancel"][0])
      self._parts[name] = (counter, state, pulse)

    if len(self._parts) != 3:
      return
    (counter, main, pulse), (status_counter, acc, _), (distance_counter, _, distance_pulse) = (self._parts[name] for name in self.MESSAGES)
    self._parts.clear()
    if counter != status_counter or counter != distance_counter or pulse != distance_pulse or (acc and not main):
      self.reset()
      return

    previous = self._previous
    self._previous = main, acc, pulse
    self._cycle_start = min(self.parser.ts_nanos[m]["COUNTER"] for m in self.MESSAGES)
    self._counter, self._stamp = counter, now_ns
    if previous is None:
      self._pending = False
      self._main_on_pulse = False
      return

    prev_main, prev_acc, prev_pulse = previous
    # A completed main-on pulse starts with both functions off, then
    # stays in standby through the first matching pair of clear frames.
    # A second state change consumes the observation, even if it reverses.
    if not main or acc:
      self._main_on_pulse = False
    if not pulse:
      if self._main_on_pulse:
        self.outcome = CruiseOutcome.MAIN_ON_RELEASE
        self.main_available = True
      self._main_on_pulse = False
      self._pending = False
      return

    # Main or ACC can lag the first paired pulse. Qualify at most one
    # observed change per pulse, and discard an unchanged pulse on release.
    if not prev_pulse:
      self._pending = True
    if self._pending and (prev_main, prev_acc) != (main, acc):
      self._pending = False
      if not prev_acc and not acc:
        self.outcome = CruiseOutcome.MAIN_ON if main else CruiseOutcome.MAIN_OFF
        self._main_on_pulse = main
      elif prev_acc and main and not acc:
        self.outcome = CruiseOutcome.ACC_TO_STANDBY

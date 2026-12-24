"""WRX interface for a separately configured independent lateral safety policy."""
from enum import Enum
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.safety import ALTERNATIVE_EXPERIENCE as ALT
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import DBC, CanBus, SubaruFlags
from opendbc.car.subaru.wrx_cruise import WRX_INPUT_TIMEOUT_NS, WrxCruiseSwitch, wrx_samples as _samples, wrx_standby_motion

Gear = structs.CarState.GearShifter

# pandad reports bus 0 submissions and rejections on separate virtual buses.
WRX_ANGLE_RETURNED = 0x80
WRX_ANGLE_REJECTED = 0xC0


class Restart(Enum):
  """Independent stop history, separate from steering permission."""
  WAIT = 0
  REQUESTED = 1
  MOVING = 2
  STOPPED = 3
  LAUNCH = 4
  CREEP = 5


class Shift(Enum):
  IDLE = 0
  FIRST = 1
  NEUTRAL = 2
  SECOND = 3
  RELEASE = 4


# Index matches sunnypilot MadsSteeringMode. Require an exact match,
# including the brake policy, on both sides of the host/Panda boundary.
WRX_MADS_MODES = (ALT.ENABLE_MADS, ALT.ENABLE_MADS | ALT.MADS_PAUSE_LATERAL_ON_BRAKE,
                  ALT.ENABLE_MADS | ALT.MADS_DISENGAGE_LATERAL_ON_BRAKE)


def wrx_mads_param(cp):
  # Stock angle parameter 9 is shared with the 2026. The independent
  # profile additionally identifies the validated reverse-signal set.
  return 0x109 if cp.flags & SubaruFlags.HAS_BSM else 0x209


class _WrxMadsController(CarController):
  standby = False
  inhibited = True
  _steer_phase = 0
  camera_frame = -2
  recovering = False
  # The rack answers a new request about 80 ms late. A command that is already
  # far ahead snaps the wheel, and the torque sensor reads that as the driver.
  # Engineering limits from recorded starts: 0.1 deg per 20 ms command for
  # 100 ms, then 0.05 deg more each command. This only reduces a command.
  START_STEP = 0.1
  START_STEP_GAIN = 0.05
  START_COMMANDS = 5
  _commands = 0

  def _limit_start(self, angle, wheel, cc):
    self._commands = self._commands + 1 if self.last_angle_request else 1
    if not cc.wrxMadsMonoTime:
      return angle  # ACC steering keeps the stock start.
    step = self.START_STEP + self.START_STEP_GAIN * max(0, self._commands - self.START_COMMANDS)
    # Start from the wheel itself. While it is still turning, for example after
    # the driver lets go, let the command follow it instead of holding it back.
    last = self.apply_angle_last if self.last_angle_request else wheel
    return min(max(angle, min(last, wheel) - step), max(last, wheel) + step)

  def _steer_due(self, lat_active):
    if self.frame % self.p.STEER_STEP != self._steer_phase:
      return False
    # Inactive ticks during braking must not consume the timing adjustment.
    if self.recovering and lat_active:
      self.recovering = False
      # Only shift the first eligible retry after an inactive echo.
      # Waiting one tick moves the 50 Hz sender onto the camera's tick
      # without advancing a request, delaying withdrawal or queuing a target.
      if self.camera_frame == self.frame - 1:
        self._steer_phase = (self.frame + 1) % self.p.STEER_STEP
        return False
    return True

  def _wrx_cruise_allowed(self, cs, cc):
    if self.inhibited:
      return False
    if cc.wrxMadsMonoTime:
      return self.standby
    return cc.enabled and super()._wrx_cruise_allowed(cs, cc)


class WrxMadsInterface(CarInterface):
  CarController = _WrxMadsController
  ENTRY_SPEED = 20 * CV.MPH_TO_MS
  HOLD_SPEED = 16 * CV.MPH_TO_MS
  SHIFT_SPEED = HOLD_SPEED
  RESTART_SPEED = 5 * CV.MPH_TO_MS

  def __init__(self, CP):
    super().__init__(CP)
    if (self.wrx_main_switch is None or CP.alternativeExperience not in WRX_MADS_MODES or len(CP.safetyConfigs) != 1 or
        CP.safetyConfigs[0].safetyModel != structs.CarParams.SafetyModel.subaru or CP.safetyConfigs[0].safetyParam != wrx_mads_param(CP)):
      raise ValueError("Expected an exact stock 2024 or 2026 WRX 6MT firmware profile")
    self.switch = WrxCruiseSwitch()
    self.camera = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_LKAS_ANGLE", 50)], CanBus.camera)
    self.mads_active = self.lateral_allowed = False
    self.brake_mode = WRX_MADS_MODES.index(CP.alternativeExperience)
    self._holding = False
    self._oldest = self._now = 0
    self._clear = False
    self._override_pending = False
    self._touch_held = False
    self._angle_rejected = False
    self._retime_after_echo = False
    self._last_withdrawal = 0
    self._last_source = 0
    self.restart = Restart.WAIT

  def _restart_samples(self, can_packets, pt, alt, gear, clutch, neutral, speed):
    # Panda sees the driveline state at the instant of each wheel report.
    # Iterate decoded samples in wire order, even across one host CAN drain.
    status, speeds = alt.vl_all["Cruise_Status"], alt.vl_all["Wheel_Speeds"]
    gears = zip(status["WRX_Gear_Indicator"], status["Clutch_Depressed"], strict=True)
    neutrals = iter(pt.vl_all["Throttle"]["Neutral"])
    wheels = zip(*(speeds[w] for w in ("FL", "FR", "RL", "RR")), strict=True)
    # Record the clutch edge in wire order. A later wheel report cannot
    # qualify an earlier edge, even if card drains both in one iteration.
    in_drive = not clutch and not neutral and 1 <= gear <= 6
    shift_start = None
    for stamp, frames in can_packets:
      for addr, _, bus in frames:
        if bus == pt.bus and addr == 0x40:
          neutral = next(neutrals)
          in_drive &= not neutral
          self._shift_sample(stamp, gear, clutch, neutral, False)
        elif bus == alt.bus and addr == 0x241:
          old_gear = gear
          gear, clutch = next(gears)
          start = in_drive and clutch and self.restart == Restart.MOVING and speed >= self.SHIFT_SPEED
          if start:
            shift_start = stamp
          self._shift_sample(stamp, gear, clutch, neutral, start, old_gear)
          if not clutch:
            shift_start = None
          in_drive &= not clutch and 1 <= gear <= 6
        elif bus == alt.bus and addr == 0x13A:
          speed = sum(next(wheels)) * CV.KPH_TO_MS / 4
          rolling = self.restart in (Restart.CREEP, Restart.LAUNCH)
          if speed:
            if self.restart == Restart.REQUESTED and self._holding:
              self.restart = Restart.WAIT if self._override_pending else Restart.MOVING
            elif self.restart == Restart.STOPPED or rolling:
              if speed >= self.ENTRY_SPEED:
                self.restart = Restart.MOVING
              else:
                self.restart = Restart.LAUNCH if speed >= self.RESTART_SPEED else Restart.CREEP
          elif self.restart == Restart.REQUESTED:
            self.restart = Restart.WAIT
          elif self.restart == Restart.MOVING or rolling:
            self.restart = Restart.STOPPED if not gear and (clutch or neutral) else Restart.MOVING
    return shift_start

  def _shift_sample(self, stamp, gear, clutch, neutral, start, old_gear=None):
    pass

  def _brake_allows_standby(self, cs):
    # Remain Active can continue a request through braking. After a
    # withdrawal, both controlsd and the sender must wait for release.
    return not cs.brakePressed or (self.brake_mode == 0 and self._holding and not self._angle_rejected)

  def _standby_minimum(self, cs):
    return self.HOLD_SPEED if self._holding else self.ENTRY_SPEED

  def _standby_shift(self, prev, cs, can_packets, shift_start):
    # Earlier WRX firmware always requires a confirmed gear.
    return False

  def _driver_override(self):
    # Earlier WRX firmware withdraws on the first sample above the threshold.
    return any(abs(t) > 80 for t in self.can_parsers[Bus.pt].vl_all["Steering_Torque"]["Steer_Torque_Sensor"])

  def update(self, can_packets):
    prev = self.CS.out
    pt, alt, cam = (self.can_parsers[b] for b in (Bus.pt, Bus.alt, Bus.cam))
    status = alt.vl["Cruise_Status"]
    prior = status["WRX_Gear_Indicator"], status["Clutch_Depressed"], pt.vl["Throttle"]["Neutral"], prev.vEgoRaw
    cs = super().update(can_packets)
    if self.camera.update(can_packets):
      self.CC.camera_frame = self.CC.frame
    now = can_packets[-1][0] if can_packets else 0
    healthy = cs.canValid and not cs.canTimeout and self.camera.can_valid
    main_clear = True
    was_available = self.switch.main_available
    for stamp, frames in can_packets:
      self.switch.update(stamp, frames, healthy)
      main = self.switch.parser.vl["WRX_Cruise_Status"]
      main_clear &= bool(main["Cruise_On"] and not main["Cruise_Fault"] and not main["Cruise_Cancel"])
    if not can_packets:
      self.switch.reset()

    reverse = ["BodyInfo"] + (["BSD_RCTA"] if self.CP.flags & SubaruFlags.HAS_BSM else [])
    required = ((pt, ("Throttle", "Steering_2", "Steering_Torque", *reverse)), (cam, ("ES_LKAS_State", "ES_DashStatus")),
                (alt, ("WRX_Direction", "Cruise_Status", "Wheel_Speeds", "Brake_Status", "ES_Brake", "ES_Distance", "ES_Status")),
                (self.camera, ("ES_LKAS_ANGLE",)), (self.switch.parser, ("WRX_Cruise_Status",)))
    self._now = now
    self._oldest = min(p.ts_nanos[m]["COUNTER"] for p, names in required for m in names)
    healthy &= self._oldest > 0 and 0 <= now - self._oldest <= WRX_INPUT_TIMEOUT_NS
    # The stock parser can ignore a malformed frame and retain the old value.
    for _, frames in can_packets:
      for addr, data, bus in frames:
        # Panda can require an inactive frame after cancellation even while
        # the session remains authorized. Keep sending measured-angle withdrawals
        # at the normal cadence until one is submitted. Only Panda knows if it
        # was later cancelled and still checks every subsequent request.
        if addr == 0x124:
          if bus == WRX_ANGLE_REJECTED:
            self._angle_rejected = True
            self._retime_after_echo = True
            self.CC.recovering = False
          elif (self._angle_rejected and not self.CC.last_angle_request and bus == WRX_ANGLE_RETURNED and len(data) == 8 and
                not (data[1] & 0x10) and data[0] == subaru_checksum(addr, None, bytearray(data))):
            self._angle_rejected = False
            self.CC.recovering = self._retime_after_echo
            self._retime_after_echo = False
        if any(bus == p.bus and addr in p.addresses for p, _ in required):
          healthy &= len(data) == 8 and data[0] == subaru_checksum(addr, None, bytearray(data))

    cs.stockLkas = any(_samples(self.camera, "ES_LKAS_ANGLE", "LKAS_Request"))
    cs.invalidLkasSetting = any(any(_samples(cam, "ES_LKAS_State", signal)) for signal in ("LKAS_Dash_State", "LKAS_ACTIVE"))
    cs.stockAeb |= any(_samples(alt, "ES_Brake", "AEB_Status"))
    # Preserve a brief override through the next periodic steering message.
    override = self._driver_override()
    self._override_pending |= override
    cs.steeringPressed = override or (cs.steeringPressed and not self._touch_held)
    if cs.steeringPressed and self.switch.main_available and not was_available:
      self.switch.reset()  # Only an existing session may resume on release.
    eps_fault = any(any(_samples(pt, "Steering_Torque", s)) for s in ("Steer_Error_1", "Steer_Error_2", "Steer_Warning"))
    cancel = any(_samples(alt, "ES_Distance", "Cruise_Cancel"))
    fault = (any(_samples(cam, "ES_DashStatus", "Cruise_Fault")) or
             any(any(_samples(alt, m, "Cruise_Fault")) for m in ("ES_Distance", "ES_Status")))
    # Panda discards cruise history on a hard withdrawal. Keep the main
    # switch state intact, but wait for fresh ACC status before requesting.
    revoked = not healthy or fault or eps_fault or cs.stockLkas or cs.invalidLkasSetting or cs.stockAeb or cs.steeringDisengage
    if revoked:
      self._last_withdrawal = now
    self._clear = not revoked and main_clear and not cancel
    dash = cam.vl["ES_DashStatus"]
    shift_start = None
    if (not self._clear or cs.cruiseState.enabled or not self.lateral_allowed or not self.switch.main_available or
        not dash["Cruise_On"] or not dash["Display_Own_Car"]):
      self.restart = Restart.WAIT
    elif self.restart != Restart.WAIT:
      try:
        shift_start = self._restart_samples(can_packets, pt, alt, *prior)
      except (StopIteration, ValueError):
        # Missing or inconsistent decoded samples cannot qualify a restart.
        self.restart = Restart.WAIT
    minimum = self._standby_minimum(cs)
    # A withdrawal is required even across a handoff. Only the owner
    # that saw the rejection may adjust its first retry's timing.
    if prev.cruiseState.enabled != cs.cruiseState.enabled or cs.steeringPressed or not self._clear:
      self._retime_after_echo = self.CC.recovering = False
    if cs.cruiseState.enabled:
      self._clear &= self.switch.acc_active_since(self._last_withdrawal)
      # Stock ACC owns both manual shift timers and the double-clutch gap.
      if cs.blockPcmEnable or not self._clear:
        self._holding = False
        self._retime_after_echo = self.CC.recovering = False
      return cs

    cs.cruiseState.available = self.switch.main_available
    cs.brakePressed |= any(_samples(alt, "Brake_Status", "Brake"))
    cs.carNotReady |= any(_samples(alt, "Cruise_Status", "Clutch_Depressed"))
    if any(any(_samples(pt, m, "WRX_Reverse")) for m in reverse):
      cs.gearShifter = Gear.reverse
    elif any(_samples(pt, "Throttle", "Neutral")):
      cs.gearShifter = Gear.neutral
    elif healthy and cs.wrxStandbyDrive:
      cs.gearShifter = Gear.drive
    cs.wrxStandbyShift = self._standby_shift(prev, cs, can_packets, shift_start)
    # A clipped inactive angle cannot represent the wheel outside the sender's range.
    angle_in_range = abs(cs.steeringAngleDeg) <= self.CC.p.ANGLE_LIMITS.STEER_ANGLE_MAX
    cs.blockPcmEnable |= (not self._clear or not cs.cruiseState.available or not dash["Cruise_On"] or not dash["Display_Own_Car"] or
                          not angle_in_range or cs.cruiseState.nonAdaptive or (cs.gearShifter != Gear.drive and not cs.wrxStandbyShift) or
                          min(cs.vEgoRaw, cs.vEgo) < minimum or
                          cs.seatbeltUnlatched or cs.doorOpen or cs.espDisabled or cs.espActive or cs.parkingBrake)
    # Keep the timing adjustment through a brake-only wait, never across
    # a shift, override, main-off or fault. It carries no steering target.
    if cs.blockPcmEnable:
      self._retime_after_echo = self.CC.recovering = False
    cs.blockPcmEnable |= not self._brake_allows_standby(cs)
    if cs.blockPcmEnable:
      self._holding = False
      cs.wrxStandbyShift = False
    return cs

  def apply(self, c, now_nanos=None):
    cs = self.CS.out
    now = self._now if now_nanos is None else now_nanos
    fresh = self._now <= now <= self._oldest + WRX_INPUT_TIMEOUT_NS
    self.CC.inhibited = cs.steeringPressed or self._override_pending or self._angle_rejected or not self._clear or not fresh
    independent = (self.mads_active and self.lateral_allowed and c.latActive and not c.longActive and not c.cruiseControl.cancel and
                   not self.CC.inhibited and not cs.blockPcmEnable and cs.cruiseState.available and self.brake_mode in (0, 1, 2))
    new_source = self._last_source < c.wrxMadsMonoTime <= now
    if new_source:
      self._last_source = c.wrxMadsMonoTime
    self.CC.standby = (independent and new_source and now - c.wrxMadsMonoTime < 100_000_000 and
                       not cs.cruiseState.enabled and not c.enabled and self._brake_allows_standby(cs))
    result = super().apply(c, now)
    # A brake-driven ACC drop can retain an independent session only after
    # a real request. An intervening non-steering tick cannot start one.
    issued = self._holding
    for addr, data, bus in result[1]:
      if addr == 0x124 and bus == CanBus.main:
        issued = bool(data[1] & 0x10)
        if issued and self.CC.standby and self.restart == Restart.WAIT:
          self.restart = Restart.REQUESTED
        if not issued:
          self._override_pending = False
    acc = not c.wrxMadsMonoTime and cs.cruiseState.enabled and c.enabled and not cs.brakePressed and cs.gearShifter == Gear.drive
    self._holding = issued and independent and (acc or self.CC.standby)
    return result


class WrxRestartInterface(WrxMadsInterface):
  def _standby_minimum(self, cs):
    if self.restart == Restart.LAUNCH:
      return self.RESTART_SPEED
    return super()._standby_minimum(cs)


class WrxShiftInterface(WrxMadsInterface):
  def __init__(self, CP):
    super().__init__(CP)
    self._last_request = 0
    # The stock interface resets its own timer whenever ACC is off.
    self._shift = SimpleNamespace(wrx_shift_start=None, wrx_clutch_release=None)

  def _shift_fresh(self, prev, cs, now):
    return (self._shift.wrx_shift_start is not None and self._last_request > 0 and 0 <= now - self._last_request < 100_000_000 and
            CarInterface._wrx_shift_valid(self._shift, prev, cs, now))

  def _standby_shift(self, prev, cs, can_packets, shift_start):
    if not cs.carNotReady:
      self._shift.wrx_shift_start = None
      return False

    if not self._holding or not self.CC.standby or not self.CC.last_angle_request or not self._shift_inputs(cs, can_packets):
      return False
    if prev.wrxStandbyShift:
      if not all(_samples(self.can_parsers[Bus.alt], "Cruise_Status", "Clutch_Depressed")):
        return False
    else:
      if not prev.wrxStandbyDrive or prev.gearShifter != Gear.drive or prev.brakePressed:
        return False
      self._shift.wrx_shift_start = shift_start
    return self._shift_fresh(prev, cs, self._now)

  def _shift_inputs(self, cs, can_packets):
    pt, alt = (self.can_parsers[b] for b in (Bus.pt, Bus.alt))
    wheels = (_samples(alt, "Wheel_Speeds", wheel) for wheel in ("FL", "FR", "RL", "RR"))
    return (self._clear and self.mads_active and self.lateral_allowed and self.restart == Restart.MOVING and
            not self._override_pending and not self._angle_rejected and not cs.steeringPressed and not cs.brakePressed and
            cs.cruiseState.wrxMainQualified and cs.gearShifter in (Gear.neutral, Gear.unknown) and
            wrx_standby_motion(cs, pt, alt, bool(self.CP.flags & SubaruFlags.HAS_BSM), can_packets) and
            all(0 <= g <= 6 for g in _samples(alt, "Cruise_Status", "WRX_Gear_Indicator")) and
            min(cs.vEgoRaw, cs.vEgo) >= self.SHIFT_SPEED and
            all(sum(values) * CV.KPH_TO_MS / 4 >= self.SHIFT_SPEED for values in zip(*wheels, strict=True)))

  def apply(self, c, now_nanos=None):
    now = self._now if now_nanos is None else now_nanos
    cs = self.CS.out
    # A delayed sender may cross the deadline after the last CAN update.
    if cs.wrxStandbyShift and not self._shift_fresh(cs, cs, now):
      self._clear = False
    result = super().apply(c, now)
    if not self._holding or not self.CC.standby or self.CS.out.brakePressed:
      self._last_request = 0
    elif any(addr == 0x124 and bus == CanBus.main and data[1] & 0x10 for addr, data, bus in result[1]):
      self._last_request = now
    return result


class WrxC2Interface(WrxShiftInterface, WrxRestartInterface):
  """C2 kept the original clutch-down floor despite lowering in-gear speeds."""
  ENTRY_SPEED = 10 * CV.MPH_TO_MS
  HOLD_SPEED = 3 * CV.MPH_TO_MS
  RESTART_SPEED = HOLD_SPEED

  def _standby_minimum(self, cs):
    # A previous ACC request or lost grant cannot supply independent hold history.
    if self.restart == Restart.WAIT:
      return self.ENTRY_SPEED
    return super()._standby_minimum(cs)


class WrxC3Interface(WrxC2Interface):
  # C3 can carry an existing request down to normal entry speed. The
  # lower hold and restart floor still requires confirmed forward gear.
  SHIFT_SPEED = WrxC2Interface.ENTRY_SPEED


class WrxContinuityInterface(WrxC3Interface):
  """C4 preserves one observed shift, without treating a missing gear as drive."""
  NEUTRAL_NS = 150_000_000  # Same double-clutch deadline as ACC.
  RELEASE_NS = 250_000_000  # Four delayed 20 Hz gear reports, expire before the fifth.

  def __init__(self, CP):
    super().__init__(CP)
    self.phase = Shift.IDLE
    self._edge = 0
    self._saw_neutral = self._withdrawn = False

  def _shift_sample(self, stamp, gear, clutch, neutral, start, old_gear=None):
    if start:
      self.phase = Shift.FIRST
      self._shift.wrx_shift_start = stamp
      self._saw_neutral = self._withdrawn = False
    if self.phase in (Shift.FIRST, Shift.SECOND):
      if clutch:
        if gear:
          self._saw_neutral = False
        elif neutral:
          self._saw_neutral = True
      elif old_gear == 0 and not gear and self._saw_neutral and self._holding:
        self._edge = stamp
        if not neutral:
          self.phase = Shift.RELEASE
        elif self.phase == Shift.FIRST:
          self.phase = Shift.NEUTRAL
        else:
          self.phase = Shift.IDLE
      else:
        self.phase = Shift.IDLE
    elif self.phase == Shift.NEUTRAL:
      if gear or not neutral or not 0 <= stamp - self._edge < self.NEUTRAL_NS:
        self.phase = Shift.IDLE
      elif clutch:
        self.phase = Shift.SECOND if self._withdrawn else Shift.IDLE
        self._last_source = max(self._last_source, stamp)
    elif self.phase == Shift.RELEASE and (gear or neutral or clutch):
      self.phase = Shift.IDLE

  def _shift_fresh(self, prev, cs, now):
    if self.phase == Shift.NEUTRAL and not 0 <= now - self._edge < self.NEUTRAL_NS:
      return False
    if self.phase == Shift.RELEASE and not 0 <= now - self._edge < self.RELEASE_NS:
      return False
    start = self._shift.wrx_shift_start
    return (self.phase != Shift.IDLE and start is not None and 0 <= now - start < 3_000_000_000 and
            self._last_request > 0 and 0 <= now - self._last_request < 100_000_000)

  def _standby_shift(self, prev, cs, can_packets, shift_start):
    if self.phase == Shift.IDLE:
      return False
    prior = self._holding and self.CC.standby and self.CC.last_angle_request
    # A non-sender tick can observe neutral before the first inactive
    # transmission. The second press still requires that withdrawal.
    paused = (self.phase == Shift.NEUTRAL and prev.wrxShiftPause) or (self.phase == Shift.SECOND and self._withdrawn)
    entering = prev.wrxStandbyDrive and prev.gearShifter == Gear.drive and not prev.brakePressed and shift_start is not None
    if not ((prev.wrxStandbyShift or prev.wrxShiftPause or entering) and (prior or paused) and
            self._shift_inputs(cs, can_packets) and self._shift_fresh(prev, cs, self._now)):
      self.phase = Shift.IDLE
      return False
    cs.wrxShiftPause = self.phase == Shift.NEUTRAL
    cs.wrxShiftRelease = self.phase == Shift.RELEASE
    return not cs.wrxShiftPause

  def apply(self, c, now_nanos=None):
    cs = self.CS.out
    now = self._now if now_nanos is None else now_nanos
    previous = self._last_request
    result = super().apply(c, now)
    if (cs.wrxShiftPause or cs.wrxStandbyShift) and self._clear and self.mads_active and self.lateral_allowed and not c.cruiseControl.cancel:
      if cs.wrxShiftPause:
        # Record only the withdrawal time, never retain a target angle.
        inactive = any(a == 0x124 and b == CanBus.main and not d[1] & 0x10 for a, d, b in result[1])
        self._withdrawn |= inactive
        self._last_request = now if inactive else previous
      elif self.phase == Shift.SECOND and self._withdrawn:
        if self._last_request:
          self._withdrawn = False
        else:
          self._last_request = previous  # No renewal until a new active request.
    else:
      self.phase = Shift.IDLE
    return result


class WrxTouchInterface(WrxContinuityInterface):
  """C5 keeps steering through a brief, light touch. Holding or pushing harder still overrides."""
  TOUCH_TORQUE = 150
  # Panda allows 100 ms. Withdraw first so its limit is only a backstop.
  TOUCH_NS = 90_000_000
  RELAX_NS = 100_000_000

  def __init__(self, CP):
    super().__init__(CP)
    self._touch_start = self._touch_last = 0

  def _driver_override(self):
    pt, alt = self.can_parsers[Bus.pt], self.can_parsers[Bus.alt]
    torques = _samples(pt, "Steering_Torque", "Steer_Torque_Sensor")
    if any(abs(t) > 80 for t in torques):
      # Repeated pushes share one deadline until the driver relaxes.
      if not self._touch_last or not 0 <= self._now - self._touch_last < self.RELAX_NS:
        self._touch_start = self._now
      self._touch_last = self._now
    # Panda requires the same confirmed gear. Shifts keep the first-sample withdrawal.
    in_gear = (self.phase == Shift.IDLE and all(1 <= g <= 6 for g in _samples(alt, "Cruise_Status", "WRX_Gear_Indicator")) and
               not any(_samples(alt, "Cruise_Status", "Clutch_Depressed")) and not any(_samples(pt, "Throttle", "Neutral")))
    self._touch_held = (self.CC.last_angle_request and not self._angle_rejected and not self._override_pending and in_gear and
                        all(abs(t) <= self.TOUCH_TORQUE for t in torques) and
                        0 <= self._now - self._touch_start < self.TOUCH_NS)
    return not self._touch_held and any(abs(t) > 80 for t in torques)

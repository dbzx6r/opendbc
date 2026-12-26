"""WRX interface for a separately configured independent lateral safety policy."""
from enum import Enum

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
  # Panda takes one command per camera frame. The two clocks drift, so a
  # command can cross the next camera frame and lose its slot.
  crowded = False
  _behind = 0
  # One second. A single late read must not move the sender.
  BEHIND_COMMANDS = 50
  # The rack answers a new request about 80 ms late. A command that is already
  # far ahead snaps the wheel, and the torque sensor reads that as the driver.
  # Engineering limits from recorded starts: 0.1 deg per 20 ms command for
  # 100 ms, then 0.05 deg more each command. This only reduces a command.
  START_STEP = 0.1
  START_STEP_GAIN = 0.05
  START_COMMANDS = 5
  # That growth alone reached 30 deg/s after 0.3 s and threw the wheel 9 deg in
  # a second at 21 mph (route 43, 9:20). Near center, hold it to 15 deg/s until
  # 0.6 s, then let it grow again. A start in a turn is not held back, so the
  # car does not run wide. Chosen by replaying 96 recorded starts.
  START_STEP_MAX = 0.3
  START_HOLD_COMMANDS = 30
  START_CENTER = 12.0
  _commands = 0
  _start_centered = False

  def _limit_start(self, angle, wheel, cc):
    self._commands = self._commands + 1 if self.last_angle_request else 1
    if not cc.wrxMadsMonoTime:
      return angle  # ACC steering keeps the stock start.
    if self._commands == 1:
      self._start_centered = abs(wheel) < self.START_CENTER
    step = self.START_STEP + self.START_STEP_GAIN * max(0, self._commands - self.START_COMMANDS)
    if self._start_centered:
      step = min(step, self.START_STEP_MAX + self.START_STEP_GAIN * max(0, self._commands - self.START_HOLD_COMMANDS))
    # Start from the wheel itself. While it is still turning, for example after
    # the driver lets go, let the command follow it instead of holding it back.
    last = self.apply_angle_last if self.last_angle_request else wheel
    return min(max(angle, min(last, wheel) - step), max(last, wheel) + step)

  def _steer_due(self, lat_active):
    if self.frame % self.p.STEER_STEP != self._steer_phase:
      return False
    behind = self.camera_frame == self.frame - 1
    self._behind = self._behind + 1 if behind else 0
    # Move before a collision. Never hold back a withdrawal.
    move = (self.crowded or self._behind >= self.BEHIND_COMMANDS) and (lat_active or not self.last_angle_request)
    self.crowded = False
    # Inactive ticks during braking must not consume the timing adjustment.
    if self.recovering and lat_active:
      self.recovering = False
      # Shift the first eligible retry after an inactive echo.
      move = True
    # Waiting one tick moves the 50 Hz sender onto the camera's tick
    # without advancing a request, delaying withdrawal or queuing a target.
    if move and behind:
      self._steer_phase = (self.frame + 1) % self.p.STEER_STEP
      self._behind = 0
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
  RESTART_SPEED = 5 * CV.MPH_TO_MS
  # Panda also accepts withdrawals. When it refuses those too, openpilot is not steering.
  REFUSED_NS = 500_000_000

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
    self._refused_since = 0
    self._retime_after_echo = False
    self._last_withdrawal = 0
    self._last_source = 0
    self._sent = None  # last angle payload
    self._accepted = False, 0.0  # request and angle of the last submission echo
    self._camera_counter = self._slot_used = None
    self._missed = False
    self.restart = Restart.WAIT

  def _restart_samples(self, can_packets, pt, alt, gear, clutch, neutral):
    # Panda sees the driveline state at the instant of each wheel report.
    # Iterate decoded samples in wire order, even across one host CAN drain.
    status, speeds = alt.vl_all["Cruise_Status"], alt.vl_all["Wheel_Speeds"]
    gears = zip(status["WRX_Gear_Indicator"], status["Clutch_Depressed"], strict=True)
    neutrals = iter(pt.vl_all["Throttle"]["Neutral"])
    wheels = zip(*(speeds[w] for w in ("FL", "FR", "RL", "RR")), strict=True)
    for _, frames in can_packets:
      for addr, _, bus in frames:
        if bus == pt.bus and addr == 0x40:
          neutral = next(neutrals)
        elif bus == alt.bus and addr == 0x241:
          gear, clutch = next(gears)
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

  def _own_angle(self, data):
    # Panda replaces the counter and checksum. The rest must match our last command.
    return self._sent is not None and len(data) == 8 and not (data[1] ^ self._sent[1]) & 0xF0 and data[2:] == self._sent[2:]

  def _missed_slot(self, data):
    # Panda had already used this camera frame, so the refusal says nothing
    # about permission. Continue once from the last angle that was submitted.
    # Panda still checks that command in full. Another refusal withdraws.
    if (self._missed or not self._holding or not self.CC.standby or not self._accepted[0] or not self._own_angle(data) or
        self._slot_used is None or self._slot_used != self._camera_counter):
      return False
    self._missed = True
    self.CC.apply_angle_last = self._accepted[1]
    return True

  def _brake_allows_standby(self, cs):
    # Remain Active can continue a request through braking. After a
    # withdrawal, both controlsd and the sender must wait for release.
    return not cs.brakePressed or (self.brake_mode == 0 and self._holding and not self._angle_rejected)

  def _lkas_invalid(self, cam):
    # Earlier WRX firmware requires the car's own LKAS to be off.
    return any(any(_samples(cam, "ES_LKAS_State", signal)) for signal in ("LKAS_Dash_State", "LKAS_ACTIVE"))

  def _camera_request_expected(self):
    return False

  def _standby_minimum(self, cs):
    return self.HOLD_SPEED if self._holding else self.ENTRY_SPEED

  def _standby_drive(self, cs, can_packets):
    # Earlier WRX firmware always requires a confirmed gear.
    return cs.wrxStandbyDrive

  def _driver_override(self):
    # Earlier WRX firmware withdraws on the first sample above the threshold.
    return any(abs(t) > 80 for t in self.can_parsers[Bus.pt].vl_all["Steering_Torque"]["Steer_Torque_Sensor"])

  def update(self, can_packets):
    prev = self.CS.out
    pt, alt, cam = (self.can_parsers[b] for b in (Bus.pt, Bus.alt, Bus.cam))
    status = alt.vl["Cruise_Status"]
    prior = status["WRX_Gear_Indicator"], status["Clutch_Depressed"], pt.vl["Throttle"]["Neutral"]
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
    cameras = [data[1] & 0xF for _, frames in can_packets for addr, data, bus in frames
               if addr == 0x124 and bus == CanBus.camera and len(data) == 8]
    # The stock parser can ignore a malformed frame and retain the old value.
    for _, frames in can_packets:
      for addr, data, bus in frames:
        # Panda can require an inactive frame after cancellation even while
        # the session remains authorized. Keep sending measured-angle withdrawals
        # at the normal cadence until one is submitted. Only Panda knows if it
        # was later cancelled and still checks every subsequent request.
        if addr == 0x124:
          if bus == WRX_ANGLE_RETURNED and self._own_angle(data):
            self._accepted = bool(data[1] & 0x10), self.CC.apply_angle_last
            self._slot_used = data[1] & 0xF
            self._missed = False
            # This camera frame arrived after our last read, just before the
            # command. A little more drift and the command would come first.
            self.CC.crowded = self._slot_used in cameras
          if bus == WRX_ANGLE_REJECTED and self._missed_slot(data):
            continue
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

    if cameras:
      self._camera_counter = cameras[-1]
    if not (self._angle_rejected and cs.cruiseState.enabled):
      self._refused_since = 0
    elif not self._refused_since:
      self._refused_since = now
    # Never show steering as active while nothing reaches the car. Without ACC, a
    # refusal is routine while parking with the wheel turned past our limit.
    cs.steerFaultTemporary |= self._refused_since > 0 and now - self._refused_since >= self.REFUSED_NS

    cs.invalidLkasSetting = self._lkas_invalid(cam)
    cs.stockLkas = any(_samples(self.camera, "ES_LKAS_ANGLE", "LKAS_Request")) and not self._camera_request_expected()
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
    if (not self._clear or cs.cruiseState.enabled or not self.lateral_allowed or not self.switch.main_available or
        not dash["Cruise_On"] or not dash["Display_Own_Car"]):
      self.restart = Restart.WAIT
    elif self.restart != Restart.WAIT:
      try:
        self._restart_samples(can_packets, pt, alt, *prior)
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
    cs.wrxStandbyDrive = self._standby_drive(cs, can_packets)
    if healthy and cs.wrxStandbyDrive:
      cs.gearShifter = Gear.drive
      cs.carNotReady = False
    # A clipped inactive angle cannot represent the wheel outside the sender's range.
    angle_in_range = abs(cs.steeringAngleDeg) <= self.CC.p.ANGLE_LIMITS.STEER_ANGLE_MAX
    cs.blockPcmEnable |= (not self._clear or not cs.cruiseState.available or not dash["Cruise_On"] or not dash["Display_Own_Car"] or
                          not angle_in_range or cs.cruiseState.nonAdaptive or cs.gearShifter != Gear.drive or
                          min(cs.vEgoRaw, cs.vEgo) < minimum or
                          cs.seatbeltUnlatched or cs.doorOpen or cs.espDisabled or cs.espActive or cs.parkingBrake)
    # Keep the timing adjustment through a brake-only wait, never across
    # an override, main-off or fault. It carries no steering target.
    if cs.blockPcmEnable:
      self._retime_after_echo = self.CC.recovering = False
    cs.blockPcmEnable |= not self._brake_allows_standby(cs)
    if cs.blockPcmEnable:
      self._holding = False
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
        self._sent = data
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


class WrxDriveInterface(WrxMadsInterface):
  """C12 treats a car rolling forward as in Drive, like sunnypilot's manual cars.

  The clutch, neutral and gear readings do not withdraw steering. Reverse, any
  wheel that does not report forward and unknown gear codes still do. Active
  steering also continues through a brief, light touch. sunnypilot's own
  limit starts, holds and restarts steering.

  The car's LKAS button starts and ends the same session as cruise main, and
  needs main on. Switching LKAS on starts one or keeps it, and off ends it.
  Off also ends openpilot with ACC set, and on brings it back.
  """
  ENTRY_SPEED = HOLD_SPEED = 0.3  # m/s
  TOUCH_TORQUE = 150
  # Panda allows 100 ms. Withdraw first so its limit is only a backstop.
  TOUCH_NS = 90_000_000
  RELAX_NS = 100_000_000
  # The camera keeps requesting briefly after LKAS goes off. Panda uses the same limit.
  LKAS_LINGER_NS = 2_000_000_000
  # Panda's status lags a new session. Only a longer loss means that it ended.
  LOST_NS = 500_000_000

  def __init__(self, CP):
    super().__init__(CP)
    self._touch_start = self._touch_last = 0
    self._lkas: bool | None = None  # last reported setting, None after a fault
    self._lkas_on = 0  # when it was last reported on
    self._released = False  # switched off after having been on
    self._start_pending = False
    self._session_prev = False
    self._granted = 0  # last time a session was permitted, paused or just started

  def _lkas_invalid(self, cam):
    states = _samples(cam, "ES_LKAS_State", "LKAS_Dash_State")
    if any(states):
      self._lkas_on = self._now
    if states:
      self._released = self._lkas_on > 0 and not states[-1]
    return any(s not in (0, 1, 2) for s in states) or any(_samples(cam, "ES_LKAS_State", "LKAS_ACTIVE"))

  def _camera_request_expected(self):
    # Panda drops this steering. With LKAS on and ACC set it is normal.
    return self._lkas_on > 0 and 0 <= self._now - self._lkas_on < self.LKAS_LINGER_NS

  def _set_session(self, on):
    self.switch.main_available = self.wrx_main_switch.main_available = on

  def _lkas_press(self, cs):
    """Follow Panda's rule for each change of the camera's LKAS setting."""
    started = self.switch.main_available and not self._session_prev
    if self._last_withdrawal == self._now:
      self._lkas = None  # A change seen across a fault is not a button press.
      self._start_pending = False
      return
    main_on = self.switch.main_on and self.wrx_main_switch.main_on
    if self.lateral_allowed or self._start_pending or started or (cs.brakePressed and self.brake_mode != 0):
      self._granted = self._now
    if self._start_pending:
      self._start_pending = False
      self._set_session(main_on)
    for state in _samples(self.can_parsers[Bus.cam], "ES_LKAS_State", "LKAS_Dash_State"):
      on = bool(state)
      if self._lkas is not None and on != self._lkas:
        # Panda can have ended the session by itself. Then switching on starts
        # a new one here. A brake pause is not an end.
        running = self.switch.main_available and self._now - self._granted < self.LOST_NS
        forward = all(d == 1 for i in range(1, 5) for d in _samples(self.can_parsers[Bus.alt], "WRX_Direction", f"State_{i}"))
        if not (on and running):
          # Report the session off for one update, so that every start is a new edge.
          self._start_pending = on and main_on and forward and not (cs.brakePressed and self.brake_mode == 2)
          self._set_session(False)
      self._lkas = on

  def update(self, can_packets):
    cs = super().update(can_packets)
    self._lkas_press(cs)
    self._session_prev = self.switch.main_available
    cs.cruiseState.wrxMainQualified = self.wrx_main_switch.main_available
    cs.wrxLkasReleased = self._released
    if cs.cruiseState.enabled:
      if self._released:
        # Withdraw now. Panda rejects any later request on its own.
        cs.blockPcmEnable = True
        self._clear = self._holding = False
        # LKAS on again must pass the same checks as setting cruise.
        self.wrx_acc_armed = True
    else:
      cs.cruiseState.available = self.switch.main_available
      if not cs.cruiseState.available:
        cs.blockPcmEnable = True
        self._holding = False
    return cs

  def _standby_drive(self, cs, can_packets):
    pt, alt = self.can_parsers[Bus.pt], self.can_parsers[Bus.alt]
    return (cs.canValid and not cs.canTimeout and wrx_standby_motion(cs, pt, alt, bool(self.CP.flags & SubaruFlags.HAS_BSM), can_packets) and
            all(0 <= g <= 6 for g in _samples(alt, "Cruise_Status", "WRX_Gear_Indicator")))

  def _driver_override(self):
    pt, alt = self.can_parsers[Bus.pt], self.can_parsers[Bus.alt]
    torques = _samples(pt, "Steering_Torque", "Steer_Torque_Sensor")
    if any(abs(t) > 80 for t in torques):
      # Repeated pushes share one deadline until the driver relaxes.
      if not self._touch_last or not 0 <= self._now - self._touch_last < self.RELAX_NS:
        self._touch_start = self._now
      self._touch_last = self._now
    # Panda uses the same rule. Shifts under ACC keep the first-sample withdrawal.
    drive = (not self.CS.out.cruiseState.enabled or
             (all(1 <= g <= 6 for g in _samples(alt, "Cruise_Status", "WRX_Gear_Indicator")) and
              not any(_samples(alt, "Cruise_Status", "Clutch_Depressed")) and not any(_samples(pt, "Throttle", "Neutral"))))
    self._touch_held = (self.CC.last_angle_request and not self._angle_rejected and not self._override_pending and drive and
                        all(abs(t) <= self.TOUCH_TORQUE for t in torques) and
                        0 <= self._now - self._touch_start < self.TOUCH_NS)
    return not self._touch_held and any(abs(t) > 80 for t in torques)

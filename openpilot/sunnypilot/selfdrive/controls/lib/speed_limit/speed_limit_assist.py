"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import PCM_LONG_REQUIRED_MAX_SET_SPEED, CONFIRM_SPEED_THRESHOLD
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import MANUAL_CONFIRM_TIMEOUT, Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import compare_cluster_target, set_speed_limit_assist_availability

ButtonType = car.CarState.ButtonEvent.Type
EventNameSP = custom.OnroadEventSP.EventName
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ACTIVE_STATES = (SpeedLimitAssistState.active, SpeedLimitAssistState.adapting)
ENABLED_STATES = (SpeedLimitAssistState.preActive, SpeedLimitAssistState.pending, *ACTIVE_STATES)

DISABLED_GUARD_PERIOD = 0.5  # secs.
# secs. Time to wait after activation before considering temp deactivation signal.
PRE_ACTIVE_GUARD_PERIOD = {
  True: 15,
  False: 5,
}
SPEED_LIMIT_CHANGED_HOLD_PERIOD = 1  # secs. Time to wait after speed limit change before switching to preActive.

LIMIT_MIN_ACC = -1.5  # m/s^2 Maximum deceleration allowed for limit controllers to provide.
LIMIT_MAX_ACC = 1.0   # m/s^2 Maximum acceleration allowed for limit controllers to provide while active.
LIMIT_MIN_SPEED = 8.33  # m/s, Minimum speed limit to provide as solution on limit controllers.
LIMIT_SPEED_OFFSET_TH = -1.  # m/s Maximum offset between speed limit and current speed for adapting state.
V_CRUISE_MIN = 8.  # km/h
V_CRUISE_MAX = 145.  # km/h
V_CRUISE_UNSET = 255.

CRUISE_BUTTONS_PLUS = (ButtonType.accelCruise, ButtonType.resumeCruise)
CRUISE_BUTTONS_MINUS = (ButtonType.decelCruise, ButtonType.setCruise)
CRUISE_BUTTON_CONFIRM_HOLD = 0.5  # secs.
ENGAGEMENT_OVERRIDE_BUTTON_TIMEOUT = 1.0  # secs.


class SpeedLimitAssist:
  _speed_limit_final_last: float
  _distance: float
  v_ego: float
  a_ego: float
  v_offset: float

  def __init__(self, CP: car.CarParams, CP_SP: custom.CarParamsSP):
    self.params = Params()
    self.CP = CP
    self.CP_SP = CP_SP
    self.frame = -1
    self.long_engaged_timer = 0
    self.pre_active_timer = 0
    self.is_metric = self.params.get_bool("IsMetric")
    set_speed_limit_assist_availability(self.CP, self.CP_SP, self.params)
    self.mode = self.params.get("SpeedLimitMode", return_default=True)
    self.enabled = self.mode in (Mode.assist, Mode.auto)
    self.long_enabled = False
    self.long_engaged_prev = False
    self.long_override = False
    self.manual_override_guard_timer = 0
    self.is_enabled = False
    self.is_active = False
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = 0.
    self.v_ego = 0.
    self.a_ego = 0.
    self.v_offset = 0.
    self.target_set_speed_conv = 0
    self.prev_target_set_speed_conv = 0
    self.v_cruise_cluster = 0.
    self.v_cruise_cluster_prev = 0.
    self.v_cruise_cluster_conv = 0
    self.prev_v_cruise_cluster_conv = 0
    self._has_speed_limit = False
    self._speed_limit = 0.
    self._speed_limit_final_last = 0.
    self.speed_limit_prev = 0.
    self.manual_prompt_limit_conv = None
    self.manual_prompt_expiry = 0.
    self.speed_limit_final_last_conv = 0
    self.prev_speed_limit_final_last_conv = 0
    self._distance = 0.
    self.state = SpeedLimitAssistState.disabled
    self.pcm_op_long = CP.openpilotLongitudinalControl and CP.pcmCruise

    self._plus_hold = 0.
    self._minus_hold = 0.
    self._release_toggle_prev = 0
    self._buttons_pressed_prev = 0
    self._button_press_times = {}
    self._engagement_override_button_expiry = 0.
    self.manual_prompt_started_at = 0.
    self.manual_prompt_started_frame = -1
    self.manual_pre_prompt_button_release_until = 0.

    # TODO-SP: SLA's own output_a_target for planner
    # Solution functions mapped to respective states
    self.acceleration_solutions = {
      SpeedLimitAssistState.disabled: self.get_current_acceleration_as_target,
      SpeedLimitAssistState.inactive: self.get_current_acceleration_as_target,
      SpeedLimitAssistState.preActive: self.get_current_acceleration_as_target,
      SpeedLimitAssistState.pending: self.get_current_acceleration_as_target,
      SpeedLimitAssistState.adapting: self.get_adapting_state_target_acceleration,
      SpeedLimitAssistState.active: self.get_active_state_target_acceleration,
    }

  @property
  def speed_limit_changed(self) -> bool:
    # Ignore temporary source/map-data gaps and sub-unit fluctuations. A
    # returning limit is a change only if it differs by at least one display
    # unit from the last valid selected limit.
    if self._speed_limit <= 0.:
      return False
    speed_conv = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    return abs(self._speed_limit - self.speed_limit_prev) * speed_conv >= 1.0

  @property
  def v_cruise_cluster_changed(self) -> bool:
    return bool(self.v_cruise_cluster_conv != self.prev_v_cruise_cluster_conv)

  @property
  def manual_cruise_override(self) -> bool:
    # SLC can move the cluster set speed to its target. That controller-owned
    # change must not be mistaken for a driver override. SLC writes the set
    # speed to 0.1 km/h precision, so allow only that rounding difference.
    if self.pcm_op_long:
      return (self.v_cruise_cluster_changed and self.v_cruise_cluster_conv != self.target_set_speed_conv and
              not self.set_speed_moved_toward_target)

    target_error_kph = abs(self.v_cruise_cluster - self._speed_limit_final_last) * CV.MS_TO_KPH
    return self.v_cruise_cluster_changed and target_error_kph > 0.1

  @property
  def set_speed_at_target(self) -> bool:
    # Match the set speed cruise_ext writes for the target: clipped, at 0.1 km/h precision.
    v_cruise_min = V_CRUISE_MIN if self.CP_SP.pcmCruiseSpeed else get_minimum_set_speed(self.is_metric)
    target_kph = min(max(self._speed_limit_final_last * CV.MS_TO_KPH, v_cruise_min), V_CRUISE_MAX)
    return self._has_speed_limit and abs(self.v_cruise_cluster * CV.MS_TO_KPH - target_kph) <= 0.1

  @property
  def set_speed_changed(self) -> bool:
    return abs(self.v_cruise_cluster - self.v_cruise_cluster_prev) * CV.MS_TO_KPH > 0.05

  @property
  def target_set_speed_confirmed(self) -> bool:
    return bool(self.v_cruise_cluster_conv == self.target_set_speed_conv)

  @property
  def v_cruise_cluster_below_confirm_speed_threshold(self) -> bool:
    return bool(self.v_cruise_cluster_conv < CONFIRM_SPEED_THRESHOLD[self.is_metric])

  def get_v_target_from_control(self) -> float:
    if self._has_speed_limit and self.is_active:
      return self._speed_limit_final_last

    # Fallback
    return V_CRUISE_UNSET

  # TODO-SP: SLA's own output_a_target for planner
  def get_a_target_from_control(self) -> float:
    return self.a_ego

  def update_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.is_metric = self.params.get_bool("IsMetric")
      set_speed_limit_assist_availability(self.CP, self.CP_SP, self.params)
      self.mode = self.params.get("SpeedLimitMode", return_default=True)
      self.enabled = self.mode in (Mode.assist, Mode.auto)

  @property
  def auto_accept(self) -> bool:
    return self.mode == Mode.auto

  def update_buttons(self, release_toggle: int, buttons_pressed: int = 0) -> None:
    now = time.monotonic()
    newly_pressed = buttons_pressed & ~self._buttons_pressed_prev
    manual_engagement_buttons = (ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise)
    if (not self.CP.pcmCruise and not self.long_enabled and
        any(newly_pressed & (1 << button) for button in manual_engagement_buttons)):
      self._engagement_override_button_expiry = now + ENGAGEMENT_OVERRIDE_BUTTON_TIMEOUT

    for button in (*CRUISE_BUTTONS_PLUS, *CRUISE_BUTTONS_MINUS):
      if newly_pressed & (1 << button):
        self._button_press_times[button] = now
    self._buttons_pressed_prev = buttons_pressed

    released = self._release_toggle_prev ^ release_toggle
    self._release_toggle_prev = release_toggle
    if not released:
      return

    for buttons, hold_attr in ((CRUISE_BUTTONS_PLUS, "_plus_hold"), (CRUISE_BUTTONS_MINUS, "_minus_hold")):
      released_buttons = [button for button in buttons if released & (1 << button)]
      if released_buttons:
        if (not self.CP.pcmCruise and not self.long_enabled and
            any(button in manual_engagement_buttons for button in released_buttons)):
          self._engagement_override_button_expiry = now + ENGAGEMENT_OVERRIDE_BUTTON_TIMEOUT

        press_times = [self._button_press_times.pop(button, None) for button in released_buttons]
        press_times = [press_time for press_time in press_times if press_time is not None]
        press_started_after_prompt = press_times and max(press_times) >= self.manual_prompt_started_at
        if press_times and not press_started_after_prompt and self.state == SpeedLimitAssistState.preActive:
          self.manual_pre_prompt_button_release_until = max(
            self.manual_pre_prompt_button_release_until, now + CRUISE_BUTTON_CONFIRM_HOLD
          )

        # A short tap can miss the sampled pressed state. Accept its release only
        # after the prompt was already visible for at least one planner update.
        missed_short_tap_during_prompt = (not press_times and self.state == SpeedLimitAssistState.preActive and
                                          self.frame > self.manual_prompt_started_frame)
        if press_started_after_prompt or missed_short_tap_during_prompt:
          setattr(self, hold_attr, max(getattr(self, hold_attr), now + CRUISE_BUTTON_CONFIRM_HOLD))

  def _get_button_release(self, req_plus: bool, req_minus: bool) -> bool:
    now = time.monotonic()
    if req_plus and now <= self._plus_hold:
      self._plus_hold = 0.
      return True
    elif req_minus and now <= self._minus_hold:
      self._minus_hold = 0.
      return True

    # expired
    if now > self._plus_hold:
      self._plus_hold = 0.
    if now > self._minus_hold:
      self._minus_hold = 0.
    return False

  def update_calculations(self, v_cruise_cluster: float) -> None:
    speed_conv = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    self.v_cruise_cluster = v_cruise_cluster

    # Update current velocity offset (error)
    self.v_offset = self._speed_limit_final_last - self.v_ego

    self.speed_limit_final_last_conv = round(self._speed_limit_final_last * speed_conv)
    self.v_cruise_cluster_conv = round(self.v_cruise_cluster * speed_conv)

    cst_low, cst_high = PCM_LONG_REQUIRED_MAX_SET_SPEED[self.is_metric]
    pcm_long_required_max = cst_low if self._has_speed_limit and self.speed_limit_final_last_conv < CONFIRM_SPEED_THRESHOLD[self.is_metric] else \
                            cst_high
    pcm_long_required_max_set_speed_conv = round(pcm_long_required_max * speed_conv)

    self.target_set_speed_conv = pcm_long_required_max_set_speed_conv if self.pcm_op_long else self.speed_limit_final_last_conv

  @property
  def apply_confirm_speed_threshold(self) -> bool:
    # Speed Limit Assist is a full automatic mode once enabled.
    return False

  def get_current_acceleration_as_target(self) -> float:
    return self.a_ego

  def get_adapting_state_target_acceleration(self) -> float:
    if self._distance > 0:
      return (self._speed_limit_final_last ** 2 - self.v_ego ** 2) / (2. * self._distance)

    return self.v_offset / float(ModelConstants.T_IDXS[CONTROL_N])

  def get_active_state_target_acceleration(self) -> float:
    return self.v_offset / float(ModelConstants.T_IDXS[CONTROL_N])

  def _update_confirmed_state(self):
    if self._has_speed_limit:
      if self.pcm_op_long and self.v_offset < LIMIT_SPEED_OFFSET_TH:
        self.state = SpeedLimitAssistState.adapting
      else:
        self.state = SpeedLimitAssistState.active
      self.manual_prompt_limit_conv = None
    else:
      self.state = SpeedLimitAssistState.pending

  def _manual_limit_confirmed(self) -> bool:
    if (not self.pcm_op_long and self.set_speed_changed and self.set_speed_at_target and
        time.monotonic() > self.manual_pre_prompt_button_release_until):
      return True

    if self.pcm_op_long and self._has_speed_limit and self.v_cruise_cluster_changed and self.target_set_speed_confirmed:
      return True

    req_plus, req_minus = compare_cluster_target(self.v_cruise_cluster, self._speed_limit_final_last, self.is_metric)
    if self.target_set_speed_confirmed or self.v_cruise_cluster_conv == self.speed_limit_final_last_conv:
      req_plus = req_minus = True
    return self._get_button_release(req_plus, req_minus)

  @property
  def set_speed_moved_toward_target(self) -> bool:
    previous_error = abs(self.prev_v_cruise_cluster_conv - self.target_set_speed_conv)
    current_error = abs(self.v_cruise_cluster_conv - self.target_set_speed_conv)
    return current_error < previous_error

  def _prompt_for_manual_limit(self) -> bool:
    speed_conv = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    limit_conv = round(self._speed_limit * speed_conv)
    if limit_conv <= 0 or limit_conv == self.manual_prompt_limit_conv:
      return False

    # Holds released before the prompt appeared cannot confirm this limit.
    self._plus_hold = self._minus_hold = 0.
    self.manual_prompt_limit_conv = limit_conv
    self.manual_prompt_started_at = time.monotonic()
    self.manual_prompt_started_frame = self.frame
    self.manual_prompt_expiry = time.monotonic() + MANUAL_CONFIRM_TIMEOUT
    return True

  def update_state_machine_pcm_op_long(self):
    self.long_engaged_timer = max(0, self.long_engaged_timer - 1)
    self.pre_active_timer = max(0, self.pre_active_timer - 1)

    # ACTIVE, ADAPTING, PENDING, PRE_ACTIVE, INACTIVE
    if self.state != SpeedLimitAssistState.disabled:
      if not (self.long_enabled or self.long_override) or not self.enabled:
        self.state = SpeedLimitAssistState.disabled

      else:
        # ACTIVE
        if self.state == SpeedLimitAssistState.active:
          if self.manual_cruise_override and self.manual_override_guard_timer <= 0:
            prompt = not self.auto_accept and self.speed_limit_changed and self._prompt_for_manual_limit()
            self.state = SpeedLimitAssistState.preActive if prompt else SpeedLimitAssistState.inactive
          elif self.speed_limit_changed:
            self._update_confirmed_state()
          elif self._has_speed_limit and self.v_offset < LIMIT_SPEED_OFFSET_TH:
            self.state = SpeedLimitAssistState.adapting

        # ADAPTING
        elif self.state == SpeedLimitAssistState.adapting:
          if self.manual_cruise_override and self.manual_override_guard_timer <= 0:
            prompt = not self.auto_accept and self.speed_limit_changed and self._prompt_for_manual_limit()
            self.state = SpeedLimitAssistState.preActive if prompt else SpeedLimitAssistState.inactive
          elif self.speed_limit_changed:
            self._update_confirmed_state()
          elif self.v_offset >= LIMIT_SPEED_OFFSET_TH:
            self.state = SpeedLimitAssistState.active

        # PENDING
        elif self.state == SpeedLimitAssistState.pending:
          if self.target_set_speed_confirmed or self._has_speed_limit:
            self._update_confirmed_state()

        # PRE_ACTIVE
        elif self.state == SpeedLimitAssistState.preActive:
          if time.monotonic() >= self.manual_prompt_expiry:
            self.state = SpeedLimitAssistState.inactive
          elif self._manual_limit_confirmed():
            self._update_confirmed_state()
          elif self.set_speed_changed and time.monotonic() <= self.manual_pre_prompt_button_release_until:
            self.state = SpeedLimitAssistState.inactive
          elif self.set_speed_changed and not self.set_speed_at_target and not self.set_speed_moved_toward_target:
            self.state = SpeedLimitAssistState.inactive

        # INACTIVE
        elif self.state == SpeedLimitAssistState.inactive:
          if self.auto_accept and self.set_speed_changed and self.target_set_speed_confirmed:
            self._update_confirmed_state()
          elif not self.auto_accept and self.speed_limit_changed and self._prompt_for_manual_limit():
            self.state = SpeedLimitAssistState.preActive

    # DISABLED
    elif self.state == SpeedLimitAssistState.disabled:
      if self.long_enabled and self.enabled:
        # start or reset preActive timer if initially enabled or manual set speed change detected
        if not self.long_engaged_prev or self.v_cruise_cluster_changed:
          self.long_engaged_timer = int(DISABLED_GUARD_PERIOD / DT_MDL)

        elif self.long_engaged_timer <= 0:
          if self._has_speed_limit:
            self._update_confirmed_state()
          else:
            self.state = SpeedLimitAssistState.pending

    enabled = self.state in ENABLED_STATES
    active = self.state in ACTIVE_STATES

    return enabled, active

  def update_state_machine_non_pcm_long(self):
    # Auto: active, or pending until a speed limit is known.
    # Manual: inactive. Only the driver selecting the target set speed returns to auto.
    self.long_engaged_timer = max(0, self.long_engaged_timer - 1)

    # Pressing the gas is not a disengagement, keep the current mode.
    engaged = self.long_enabled or self.long_override

    if not engaged or not self.enabled:
      self.state = SpeedLimitAssistState.disabled

    # DISABLED
    elif self.state == SpeedLimitAssistState.disabled:
      # wait for the initial set speed to settle
      if not self.long_engaged_prev or self.set_speed_changed:
        self.long_engaged_timer = int(DISABLED_GUARD_PERIOD / DT_MDL)
      elif self.long_engaged_timer <= 0:
        self._update_confirmed_state()

    # INACTIVE
    elif self.state == SpeedLimitAssistState.inactive:
      if self.set_speed_changed and self.set_speed_at_target:
        self.state = SpeedLimitAssistState.active
        self.manual_prompt_limit_conv = None
      elif not self.auto_accept and self.speed_limit_changed and self._prompt_for_manual_limit():
        self.state = SpeedLimitAssistState.preActive

    elif self.state == SpeedLimitAssistState.preActive:
      if time.monotonic() >= self.manual_prompt_expiry:
        self.state = SpeedLimitAssistState.inactive
      elif self._manual_limit_confirmed():
        self._update_confirmed_state()
      elif self.set_speed_changed and time.monotonic() <= self.manual_pre_prompt_button_release_until:
        self.state = SpeedLimitAssistState.inactive
      elif self.set_speed_changed and not self.set_speed_at_target and not self.set_speed_moved_toward_target:
        self.state = SpeedLimitAssistState.inactive

    # ACTIVE, PENDING, and any state only used by PCM long
    elif self.set_speed_changed and not self.set_speed_at_target and self.manual_override_guard_timer <= 0:
      prompt = not self.auto_accept and self.speed_limit_changed and self._prompt_for_manual_limit()
      self.state = SpeedLimitAssistState.preActive if prompt else SpeedLimitAssistState.inactive
    else:
      self._update_confirmed_state()

    enabled = self.state in ENABLED_STATES
    active = self.state in ACTIVE_STATES

    return enabled, active

  def update(self, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float, v_cruise_cluster: float, speed_limit: float,
             speed_limit_final_last: float, has_speed_limit: bool, distance: float, events_sp: EventsSP) -> None:
    self.long_enabled = long_enabled
    self.long_override = long_override
    self.v_ego = v_ego
    self.a_ego = a_ego

    self._has_speed_limit = has_speed_limit
    self._speed_limit = speed_limit
    self._speed_limit_final_last = speed_limit_final_last
    self._distance = distance

    self.update_params()
    self.update_calculations(v_cruise_cluster)

    # Switching from Assist while its manual confirmation prompt is visible
    # keeps the driver's override, but removes the prompt in Auto mode.
    if self.auto_accept and self.state == SpeedLimitAssistState.preActive:
      self.state = SpeedLimitAssistState.inactive

    if self.state == SpeedLimitAssistState.preActive and self.speed_limit_changed:
      self._prompt_for_manual_limit()

    self.manual_override_guard_timer = max(0, self.manual_override_guard_timer - 1)

    if self.state == SpeedLimitAssistState.preActive and self.manual_prompt_expiry <= 0.:
      self._prompt_for_manual_limit()
      if self.manual_prompt_expiry <= 0.:
        self.manual_prompt_started_at = time.monotonic()
        self.manual_prompt_expiry = time.monotonic() + MANUAL_CONFIRM_TIMEOUT

    manual_override_engagement = (not self.CP.pcmCruise and
                                  time.monotonic() <= self._engagement_override_button_expiry)
    if self.long_enabled and not self.long_engaged_prev:
      self.manual_prompt_limit_conv = None
      self.manual_prompt_expiry = 0.
      self.manual_override_guard_timer = int(DISABLED_GUARD_PERIOD / DT_MDL)
      self._engagement_override_button_expiry = 0.

    if (manual_override_engagement and not self.long_engaged_prev and
        (self.long_enabled or self.long_override) and self.enabled):
      # SET and RESUME engage at the driver's selected speed. Keep that manual
      # choice instead of immediately replacing it with the known SLC target.
      self.state = SpeedLimitAssistState.inactive
      self.is_enabled = self.is_active = False
      self._engagement_override_button_expiry = 0.
    elif (self.long_enabled and not self.long_engaged_prev and self.enabled and not long_override and
        self.state == SpeedLimitAssistState.disabled and self._speed_limit > 0. and self._distance <= 0.):
      # Accept a valid current zone once per engagement, without a button confirmation.
      # A retained last limit or an upcoming limit must follow the ordinary state machine.
      self._plus_hold = self._minus_hold = 0.
      if self.pcm_op_long:
        self._update_confirmed_state()
      else:
        self.state = SpeedLimitAssistState.active
        self.manual_override_guard_timer = int(DISABLED_GUARD_PERIOD / DT_MDL)
      self.is_enabled, self.is_active = True, True
    elif self.pcm_op_long:
      self.is_enabled, self.is_active = self.update_state_machine_pcm_op_long()
    else:
      self.is_enabled, self.is_active = self.update_state_machine_non_pcm_long()

    if self.state == SpeedLimitAssistState.preActive:
      self._prompt_for_manual_limit()
      events_sp.add(EventNameSP.speedLimitPreActive)

    # Update change tracking variables
    if self._speed_limit > 0.:
      self.speed_limit_prev = self._speed_limit
    self.v_cruise_cluster_prev = self.v_cruise_cluster
    self.long_engaged_prev = self.long_enabled or self.long_override
    self.prev_target_set_speed_conv = self.target_set_speed_conv
    self.prev_v_cruise_cluster_conv = self.v_cruise_cluster_conv
    self.prev_speed_limit_final_last_conv = self.speed_limit_final_last_conv

    self.output_v_target = self.get_v_target_from_control()
    self.output_a_target = self.get_a_target_from_control()

    self.frame += 1

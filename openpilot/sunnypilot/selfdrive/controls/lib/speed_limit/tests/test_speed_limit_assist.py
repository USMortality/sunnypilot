"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import time

from openpilot.common.parameterized import parameterized

from openpilot.cereal import custom
from opendbc.car.car_helpers import interfaces
from opendbc.car.rivian.values import CAR as RIVIAN
from opendbc.car.structs import car
from opendbc.car.tesla.values import CAR as TESLA
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import PCM_LONG_REQUIRED_MAX_SET_SPEED
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist, \
  PRE_ACTIVE_GUARD_PERIOD, ACTIVE_STATES, CRUISE_BUTTON_CONFIRM_HOLD
from openpilot.sunnypilot.selfdrive.selfdrived.button_state_tracker import ButtonStateTracker
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.common.test import OpenpilotTestCase

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type

SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState

ALL_STATES = tuple(SpeedLimitAssistState.schema.enumerants.values())

SPEED_LIMITS = {
  'residential': 25 * CV.MPH_TO_MS,  # 25 mph
  'city': 35 * CV.MPH_TO_MS,         # 35 mph
  'highway': 65 * CV.MPH_TO_MS,      # 65 mph
  'freeway': 80 * CV.MPH_TO_MS,      # 80 mph
}

DEFAULT_CAR = TOYOTA.TOYOTA_RAV4_TSS2


class TestSpeedLimitAssist(OpenpilotTestCase):
  car_name = DEFAULT_CAR

  def setup_method(self):
    self.params = Params()
    self.reset_custom_params()
    self.events_sp = EventsSP()
    CI = self._setup_platform(self.car_name)
    self.sla = SpeedLimitAssist(CI.CP, CI.CP_SP)
    self.sla.pre_active_timer = int(PRE_ACTIVE_GUARD_PERIOD[self.sla.pcm_op_long] / DT_MDL)
    self.pcm_long_max_set_speed = PCM_LONG_REQUIRED_MAX_SET_SPEED[self.sla.is_metric][1]  # use 80 MPH for now
    self.speed_conv = CV.MS_TO_KPH if self.sla.is_metric else CV.MS_TO_MPH

  @parameterized.expand([
    (button_type, gas_override, mode)
    for button_type in (ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise)
    for gas_override in (False, True)
    for mode in (Mode.assist, Mode.auto)
  ])
  def test_set_or_resume_engagement_holds_manual_speed_with_known_limit(self, button_type, gas_override, mode):
    self.sla.CP.pcmCruise = False
    self.sla.pcm_op_long = False
    self.params.put("SpeedLimitMode", int(mode), block=True)
    button_bit = 1 << button_type
    # Model a short press that starts and ends between planner ticks. The release
    # toggle preserves it even though buttons_pressed is clear at the next tick.
    self.sla.update_buttons(button_bit, buttons_pressed=0)
    long_enabled, long_override = (False, True) if gas_override else (True, False)
    self.sla.update(long_enabled, long_override, 63.4 * CV.KPH_TO_MS, 0., 63.4 * CV.KPH_TO_MS,
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0., self.events_sp)

    assert self.sla.state == SpeedLimitAssistState.inactive
    assert not self.sla.is_active

    if gas_override:
      self.sla.update(True, False, 63.4 * CV.KPH_TO_MS, 0., 63.4 * CV.KPH_TO_MS,
                      SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0., self.events_sp)
      assert self.sla.state == SpeedLimitAssistState.inactive
      assert not self.sla.is_active

  def test_resume_on_gas_does_not_disable_already_active_slc(self):
    self.sla.CP.pcmCruise = False
    self.sla.pcm_op_long = False
    self.initialize_active_state(SPEED_LIMITS['highway'])

    resume_bit = 1 << ButtonType.resumeCruise
    # Gas override makes long_enabled false while SLC remains engaged.
    self.sla.update_buttons(resume_bit, buttons_pressed=0)
    self.sla.update(False, True, SPEED_LIMITS['city'], 0., SPEED_LIMITS['highway'],
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0., self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

    # Returning from gas override must leave SLC active as well.
    self.sla.update(True, False, SPEED_LIMITS['city'], 0., SPEED_LIMITS['highway'],
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0., self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

  def teardown_method(self):
    self.reset_state()

  def _setup_platform(self, car_name):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_non_essential_params(car_name)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
    CI = CarInterface(CP, CP_SP)
    CI.CP.openpilotLongitudinalControl = True  # always assume it's openpilot longitudinal
    sunnypilot_interfaces.setup_interfaces(CI, self.params)
    return CI

  def reset_custom_params(self):
    self.params.put("IsReleaseSpBranch", True, block=True)
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put("SpeedLimitOffsetType", 0, block=True)
    self.params.put("SpeedLimitValueOffset", 0, block=True)

  def reset_state(self):
    self.sla.state = SpeedLimitAssistState.disabled
    self.sla.frame = -1
    self.sla._speed_limit = 0.
    self.sla.speed_limit_prev = 0.
    self.sla._distance = 0.
    self.events_sp.clear()

  def initialize_active_state(self, initialize_v_cruise):
    self.sla.state = SpeedLimitAssistState.active
    self.sla.long_engaged_prev = True
    self.sla.v_cruise_cluster = initialize_v_cruise
    self.sla.v_cruise_cluster_prev = initialize_v_cruise
    self.sla.prev_v_cruise_cluster_conv = round(initialize_v_cruise * self.speed_conv)

  def test_initial_state(self):
    assert self.sla.state == SpeedLimitAssistState.disabled
    assert not self.sla.is_enabled
    assert not self.sla.is_active
    assert V_CRUISE_UNSET == self.sla.get_v_target_from_control()

  @parameterized.expand([RIVIAN.RIVIAN_R1, TESLA.TESLA_MODEL_Y], names=["car_name"])
  def test_disallowed_brands(self, car_name):
    """
      Speed Limit Assist is disabled for the following brands and conditions:
      - All Tesla and is a release branch;
      - All Rivian
    """
    self.car_name = car_name
    self.openpilot_setup_method()  # rebuild the platform for this brand

    assert not self.sla.enabled

    # stay disallowed even when the param may have changed from somewhere else
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    for _ in range(int(PARAMS_UPDATE_PERIOD / DT_MDL)):
      self.sla.update(True, False, SPEED_LIMITS['city'], 0, SPEED_LIMITS['highway'], SPEED_LIMITS['city'],
                      SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert not self.sla.enabled

  def test_disabled(self):
    self.params.put("SpeedLimitMode", int(Mode.off), block=True)
    for _ in range(int(10. / DT_MDL)):
      self.sla.update(True, False, SPEED_LIMITS['city'], 0, SPEED_LIMITS['highway'], SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.disabled

  def test_transition_disabled_to_active_without_confirmation(self):
    for _ in range(int(3. / DT_MDL)):
      self.sla.update(True, False, SPEED_LIMITS['city'], 0, SPEED_LIMITS['highway'], SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active
    assert self.sla.is_enabled and self.sla.is_active

  def test_transition_disabled_to_pending_no_speed_limit_not_max_initial_set_speed(self):
    for _ in range(int(3. / DT_MDL)):
      self.sla.update(True, False, SPEED_LIMITS['highway'], 0, SPEED_LIMITS['city'], 0, 0, False, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.pending
    assert self.sla.is_enabled and not self.sla.is_active

  def test_preactive_to_active_with_max_speed_confirmation(self):
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed, SPEED_LIMITS['highway'],
                    SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active
    assert self.sla.is_enabled and self.sla.is_active
    assert self.sla.output_v_target == SPEED_LIMITS['highway']

  def test_preactive_waits_for_manual_confirmation(self):
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, SPEED_LIMITS['highway'], SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.preActive

  def test_preactive_waits_through_limit_dropout(self):
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla.update(True, False, SPEED_LIMITS['highway'], 0, self.pcm_long_max_set_speed, 0, 0, False, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.preActive
    assert self.sla.is_enabled and not self.sla.is_active

  def test_pending_to_active_when_speed_limit_available(self):
    self.sla.state = SpeedLimitAssistState.pending
    self.sla.v_cruise_cluster_prev = self.pcm_long_max_set_speed
    self.sla.prev_v_cruise_cluster_conv = round(self.pcm_long_max_set_speed * self.speed_conv)

    self.sla.update(True, False, SPEED_LIMITS['highway'], 0, self.pcm_long_max_set_speed,
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

  def test_pending_to_adapting_when_below_speed_limit(self):
    self.sla.state = SpeedLimitAssistState.pending
    self.sla.v_cruise_cluster_prev = self.pcm_long_max_set_speed
    self.sla.prev_v_cruise_cluster_conv = round(self.pcm_long_max_set_speed * self.speed_conv)

    self.sla.update(True, False, SPEED_LIMITS['highway'] + 5, 0, self.pcm_long_max_set_speed,
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.adapting
    assert self.sla.is_enabled and self.sla.is_active

  def test_active_to_adapting_transition(self):
    self.initialize_active_state(self.pcm_long_max_set_speed)

    self.sla.update(True, False, SPEED_LIMITS['highway'] + 2, 0, self.pcm_long_max_set_speed, SPEED_LIMITS['highway'],
                    SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.adapting

  def test_adapting_to_active_transition(self):
    self.sla.state = SpeedLimitAssistState.adapting
    self.sla.v_cruise_cluster_prev = self.pcm_long_max_set_speed
    self.sla.prev_v_cruise_cluster_conv = round(self.pcm_long_max_set_speed * self.speed_conv)

    self.sla.update(True, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed, SPEED_LIMITS['highway'],
                    SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

  def test_manual_cruise_change_detection(self):
    expected_cruise = SPEED_LIMITS['highway']
    self.initialize_active_state(expected_cruise)
    self.sla.speed_limit_prev = SPEED_LIMITS['city']

    different_cruise = SPEED_LIMITS['highway'] + 5
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, different_cruise, SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.inactive

    # Keep the driver's set speed until a distinct limit asks for confirmation.
    for _ in range(100):
      self.sla.update(True, False, SPEED_LIMITS['city'], 0, different_cruise, SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.inactive

    self.events_sp.clear()
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, different_cruise, SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.preActive
    assert custom.OnroadEventSP.EventName.speedLimitPreActive in self.events_sp.events

    self.events_sp.clear()
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, different_cruise, SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.preActive
    assert custom.OnroadEventSP.EventName.speedLimitPreActive in self.events_sp.events

  def test_pcm_required_max_set_speed_is_not_a_manual_override(self):
    self.sla.pcm_op_long = True
    self.initialize_active_state(70 * CV.MPH_TO_MS)
    self.sla.speed_limit_prev = 50 * CV.MPH_TO_MS
    self.sla.long_engaged_prev = True

    self.sla.update(True, False, 50 * CV.MPH_TO_MS, 0, 75 * CV.MPH_TO_MS,
                    50 * CV.MPH_TO_MS, 50 * CV.MPH_TO_MS, True, 0, self.events_sp)
    assert self.sla.state in ACTIVE_STATES

    assert self.sla.target_set_speed_conv == 80
    self.sla.update(True, False, 50 * CV.MPH_TO_MS, 0, 80 * CV.MPH_TO_MS,
                    50 * CV.MPH_TO_MS, 50 * CV.MPH_TO_MS, True, 0, self.events_sp)
    assert self.sla.state in ACTIVE_STATES

  def test_button_confirms_when_cluster_speed_already_matches_limit(self):
    self.sla.pcm_op_long = False
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla._has_speed_limit = True
    self.sla._speed_limit_final_last = 90 * CV.KPH_TO_MS
    self.sla.speed_limit_final_last_conv = 90
    self.sla.target_set_speed_conv = 90
    self.sla.v_cruise_cluster = 90 * CV.KPH_TO_MS
    self.sla.v_cruise_cluster_conv = 90
    self.sla.prev_v_cruise_cluster_conv = 90
    self.sla.v_cruise_cluster_prev = self.sla.v_cruise_cluster
    self.sla._plus_hold = time.monotonic() + 0.4

    assert self.sla._manual_limit_confirmed()

  @parameterized.expand([True, False], names=["pcm_op_long"])
  def test_manual_override_survives_temporary_limit_dropout(self, pcm_op_long):
    self.sla.pcm_op_long = pcm_op_long
    self.initialize_active_state(SPEED_LIMITS['highway'])
    self.sla.speed_limit_prev = SPEED_LIMITS['city']
    manual_speed = SPEED_LIMITS['highway'] + 5.

    self.sla.update(True, False, SPEED_LIMITS['city'], 0, manual_speed,
                    SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.inactive

    self.sla.update(True, False, SPEED_LIMITS['city'], 0, manual_speed,
                    0., SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.inactive
    assert self.sla.speed_limit_prev == SPEED_LIMITS['city']
    if not pcm_op_long:
      assert self.sla.output_v_target == V_CRUISE_UNSET

    self.sla.update(True, False, SPEED_LIMITS['city'], 0, manual_speed,
                    SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.inactive

  @parameterized.expand([True, False], names=["pcm_op_long"])
  def test_sla_target_set_speed_change_is_not_manual_override(self, pcm_op_long):
    self.sla.pcm_op_long = pcm_op_long
    self.initialize_active_state(SPEED_LIMITS['city'])
    self.sla.speed_limit_prev = SPEED_LIMITS['city']

    # Apply a new target while the cluster still has its previous set speed.
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, SPEED_LIMITS['city'],
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

    # The controller's next-frame set-speed update must not disable SLC.
    self.sla.update(True, False, SPEED_LIMITS['city'], 0, SPEED_LIMITS['highway'],
                    SPEED_LIMITS['highway'], SPEED_LIMITS['highway'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

  @parameterized.expand([True, False], names=["pcm_op_long"])
  def test_percentage_offset_rounding_does_not_look_like_override(self, pcm_op_long):
    self.sla.pcm_op_long = pcm_op_long
    limit = 25 * CV.MPH_TO_MS
    target = limit * 1.10  # 25 mph + 10% = 27.5 mph; the cluster rounds to 28.
    self.initialize_active_state(limit)
    self.sla.speed_limit_prev = limit

    # Non-PCM cruise writes the target rounded to 0.1 km/h (44.3 km/h).
    self.sla.update(True, False, target, 0, 44.3 * CV.KPH_TO_MS,
                    limit, target, True, 0, self.events_sp)

    assert self.sla.state == SpeedLimitAssistState.active

  @parameterized.expand([True, False], names=["pcm_op_long"])
  def test_one_unit_button_change_after_limit_change_is_override(self, pcm_op_long):
    self.sla.pcm_op_long = pcm_op_long
    old_limit = 40 * CV.MPH_TO_MS
    new_limit = 50 * CV.MPH_TO_MS
    self.initialize_active_state(old_limit)
    self.sla.speed_limit_prev = old_limit

    # Apply the changed limit and its corresponding set speed.
    self.sla.update(True, False, new_limit, 0, new_limit,
                    new_limit, new_limit, True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

    # A one mph button press after that must still be treated as manual.
    self.sla.update(True, False, new_limit, 0, 51 * CV.MPH_TO_MS,
                    new_limit, new_limit, True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.inactive

  def _non_pcm_update(self, set_speed_kph, limit_kph, long_enabled=True, long_override=False):
    limit = limit_kph * CV.KPH_TO_MS
    self.sla.update(long_enabled, long_override, 50 * CV.KPH_TO_MS, 0, set_speed_kph * CV.KPH_TO_MS,
                    limit, limit, limit > 0, 0, self.events_sp)
    return self.sla.state

  def _non_pcm_engage(self, set_speed_kph, limit_kph):
    self.sla.pcm_op_long = False
    self.params.put_bool("IsMetric", True, block=True)
    self.sla.is_metric = True
    self.sla.v_cruise_cluster_prev = set_speed_kph * CV.KPH_TO_MS
    for _ in range(int(1. / DT_MDL)):
      self._non_pcm_update(set_speed_kph, limit_kph)

  def test_non_pcm_manual_prompts_once_per_distinct_limit(self):
    self._non_pcm_engage(100, 100)
    assert self.sla.state == SpeedLimitAssistState.active

    assert self._non_pcm_update(101, 100) == SpeedLimitAssistState.inactive
    self.events_sp.clear()

    assert self._non_pcm_update(101, 90) == SpeedLimitAssistState.preActive
    assert self.sla.output_v_target == V_CRUISE_UNSET
    assert custom.OnroadEventSP.EventName.speedLimitPreActive in self.events_sp.events
    self.events_sp.clear()

    assert self._non_pcm_update(101, 90) == SpeedLimitAssistState.preActive
    assert custom.OnroadEventSP.EventName.speedLimitPreActive in self.events_sp.events
    assert self.sla.manual_prompt_expiry > time.monotonic()

    # A previous button hold cannot confirm a prompt that appears afterward.
    self.sla._minus_hold = time.monotonic() + 0.4
    assert self._non_pcm_update(101, 80) == SpeedLimitAssistState.preActive
    assert self.sla._minus_hold == 0.

    # Moving away from the requested value cancels the prompt and keeps the manual speed.
    assert self._non_pcm_update(110, 80) == SpeedLimitAssistState.inactive
    assert self.sla.output_v_target == V_CRUISE_UNSET

    # A later distinct limit prompts again; selecting its exact target returns to auto.
    assert self._non_pcm_update(110, 70) == SpeedLimitAssistState.preActive
    assert self._non_pcm_update(70, 70) == SpeedLimitAssistState.active

  def test_non_pcm_manual_prompt_expires(self):
    self._non_pcm_engage(100, 100)
    self._non_pcm_update(101, 100)
    assert self._non_pcm_update(101, 90) == SpeedLimitAssistState.preActive
    self.sla.manual_prompt_expiry = time.monotonic() - 0.1

    assert self._non_pcm_update(101, 90) == SpeedLimitAssistState.inactive
    # A late directional press after expiry does not re-enable auto.
    self.sla._minus_hold = time.monotonic() + 0.4
    assert self._non_pcm_update(101, 90) == SpeedLimitAssistState.inactive

  @parameterized.expand([True, False], names=["long_override"])
  def test_pcm_gas_override_preserves_slc_state(self, was_active):
    self.initialize_active_state(SPEED_LIMITS['city'])
    self.sla.speed_limit_prev = SPEED_LIMITS['city']
    self.sla.state = SpeedLimitAssistState.active if was_active else SpeedLimitAssistState.inactive

    self.sla.update(False, True, SPEED_LIMITS['city'], 0, SPEED_LIMITS['city'],
                    SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)
    expected = SpeedLimitAssistState.active if was_active else SpeedLimitAssistState.inactive
    assert self.sla.state == expected

  def test_non_pcm_gas_override_keeps_lower_limit_target(self):
    self._non_pcm_engage(100, 100)
    assert self._non_pcm_update(100, 90, long_enabled=False, long_override=True) == SpeedLimitAssistState.active
    assert self.sla.output_v_target == 90 * CV.KPH_TO_MS
    assert self._non_pcm_update(90, 90, long_enabled=True, long_override=False) == SpeedLimitAssistState.active
    assert self.sla.output_v_target == 90 * CV.KPH_TO_MS

  def test_late_set_speed_report_does_not_leave_auto(self):
    self._non_pcm_engage(100, 100)
    assert self.sla.state == SpeedLimitAssistState.active
    self.sla.manual_override_guard_timer = 5
    assert self._non_pcm_update(101, 100) == SpeedLimitAssistState.active

  def test_non_pcm_gas_press_keeps_mode(self):
    self._non_pcm_engage(100, 100)
    self._non_pcm_update(90, 100)
    for long_enabled in (False, False, True, True):
      assert self._non_pcm_update(90, 100, long_enabled, not long_enabled) == SpeedLimitAssistState.inactive

    # a real disengagement starts over in auto
    assert self._non_pcm_update(90, 100, False) == SpeedLimitAssistState.disabled
    assert self._non_pcm_update(90, 100) == SpeedLimitAssistState.active

  def test_non_pcm_waits_for_first_limit(self):
    self._non_pcm_engage(60, 0)
    assert self.sla.state == SpeedLimitAssistState.pending
    assert self._non_pcm_update(60, 50) == SpeedLimitAssistState.active
    assert self._non_pcm_update(50, 50) == SpeedLimitAssistState.active

  def test_non_pcm_clipped_target_is_not_manual(self):
    self._non_pcm_engage(130, 130)
    assert self._non_pcm_update(130, 160) == SpeedLimitAssistState.active
    assert self._non_pcm_update(145, 160) == SpeedLimitAssistState.active

  def test_non_pcm_adapting_state_recovers_to_active(self):
    self.sla.pcm_op_long = False
    self.sla.state = SpeedLimitAssistState.adapting
    self.sla.v_cruise_cluster_prev = self.pcm_long_max_set_speed
    self.sla.prev_v_cruise_cluster_conv = round(self.pcm_long_max_set_speed * self.speed_conv)
    self.sla.speed_limit_prev = SPEED_LIMITS['city']

    self.sla.update(True, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed,
                    SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 100, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

  def test_non_pcm_lower_limit_stays_active(self):
    self.sla.pcm_op_long = False
    self.initialize_active_state(self.pcm_long_max_set_speed)
    self.sla.speed_limit_prev = SPEED_LIMITS['highway']

    self.sla.update(True, False, SPEED_LIMITS['freeway'], 0, self.pcm_long_max_set_speed,
                    SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 100, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.active

  # TODO-SP: test lower CST cases
  def test_rapid_speed_limit_changes(self):
    self.initialize_active_state(self.pcm_long_max_set_speed)
    speed_limits = [SPEED_LIMITS['highway'], SPEED_LIMITS['freeway']]

    for _, speed_limit in enumerate(speed_limits):
      self.sla.update(True, False, speed_limit, 0, self.pcm_long_max_set_speed, speed_limit, speed_limit, True, 0, self.events_sp)
    assert self.sla.state in ACTIVE_STATES

  def test_same_displayed_speed_limit_does_not_trigger_change_event(self):
    current_limit = 80 * CV.MPH_TO_MS
    self.initialize_active_state(self.pcm_long_max_set_speed)
    self.sla.speed_limit_prev = current_limit
    self.sla._state_prev = SpeedLimitAssistState.active
    self.sla.is_active = True

    self.sla.update(True, False, current_limit, 0, self.pcm_long_max_set_speed,
                    current_limit + 0.1 * CV.MPH_TO_MS, current_limit + 0.1 * CV.MPH_TO_MS,
                    True, 0, self.events_sp)

    assert self.sla.state == SpeedLimitAssistState.active
    assert custom.OnroadEventSP.EventName.speedLimitActive not in self.events_sp.events

  def test_sub_unit_limit_fluctuation_across_rounding_boundary_is_ignored(self):
    self.sla.is_metric = True
    self.speed_conv = CV.MS_TO_KPH
    self.initialize_active_state(self.pcm_long_max_set_speed)
    current_limit = 80.47 * CV.KPH_TO_MS
    next_limit = 80.53 * CV.KPH_TO_MS
    self.sla.speed_limit_prev = current_limit
    self.sla._state_prev = SpeedLimitAssistState.active
    self.sla.is_active = True

    self.sla.update(True, False, current_limit, 0, self.pcm_long_max_set_speed,
                    next_limit, next_limit, True, 0, self.events_sp)

    assert self.sla.state == SpeedLimitAssistState.active
    assert custom.OnroadEventSP.EventName.speedLimitActive not in self.events_sp.events

  def test_invalid_speed_limits_handling(self):
    self.initialize_active_state(self.pcm_long_max_set_speed)

    invalid_limits = [-10, 0, 200 * CV.MPH_TO_MS]

    for invalid_limit in invalid_limits:
      self.sla.update(True, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed, invalid_limit, SPEED_LIMITS['city'], True, 0, self.events_sp)
      assert isinstance(self.sla.output_v_target, (int, float))
      assert self.sla.output_v_target == V_CRUISE_UNSET or self.sla.output_v_target > 0

  def test_stale_data_handling(self):
    self.initialize_active_state(self.pcm_long_max_set_speed)
    old_speed_limit = SPEED_LIMITS['city']

    self.sla.update(True, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed, 0, old_speed_limit, True, 0, self.events_sp)
    assert self.sla.state in ACTIVE_STATES
    assert self.sla.output_v_target == old_speed_limit

  def test_distance_based_adapting(self):
    self.sla.state = SpeedLimitAssistState.adapting
    self.sla.v_cruise_cluster_prev = self.pcm_long_max_set_speed
    self.sla.prev_v_cruise_cluster_conv = round(self.pcm_long_max_set_speed * self.speed_conv)

    distance = 100.0
    current_speed = SPEED_LIMITS['freeway']
    target_speed = SPEED_LIMITS['highway']

    self.sla.update(True, False, current_speed, 0, self.pcm_long_max_set_speed, target_speed, target_speed, True, distance, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.adapting
    assert self.sla.output_v_target == target_speed  # TODO-SP: assert expected accel, need to enable self.acceleration_solutions

  def test_long_disengaged_to_disabled(self):
    self.initialize_active_state(self.pcm_long_max_set_speed)

    self.sla.update(False, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed, SPEED_LIMITS['city'],
                    SPEED_LIMITS['city'], True, 0, self.events_sp)
    assert self.sla.state == SpeedLimitAssistState.disabled
    assert self.sla.output_v_target == V_CRUISE_UNSET

  def test_maintain_states_with_no_changes(self):
    """Test that states are maintained when no significant changes occur"""
    test_states = [
      SpeedLimitAssistState.preActive,
      SpeedLimitAssistState.pending,
      SpeedLimitAssistState.active,
      SpeedLimitAssistState.adapting
    ]

    for state in test_states:
      self.sla.state = state

      initial_state = state

      self.sla.update(True, False, SPEED_LIMITS['city'], 0, self.pcm_long_max_set_speed, SPEED_LIMITS['city'], SPEED_LIMITS['city'], True, 0, self.events_sp)

      assert self.sla.state in ALL_STATES  # Sanity check

      if initial_state == SpeedLimitAssistState.preActive:
        assert self.sla.state in [SpeedLimitAssistState.preActive, SpeedLimitAssistState.active]
      elif initial_state in ACTIVE_STATES:
        assert self.sla.state in ACTIVE_STATES


class TestButtonStateTrackerSLAIntegration(OpenpilotTestCase):

  def setup_method(self):

    self.tracker = ButtonStateTracker()
    self.params = Params()
    self.params.put("IsReleaseSpBranch", True, block=True)
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put("SpeedLimitOffsetType", 0, block=True)
    self.params.put("SpeedLimitValueOffset", 0, block=True)

    CarInterface = interfaces[DEFAULT_CAR]
    CP = CarInterface.get_non_essential_params(DEFAULT_CAR)
    CP.openpilotLongitudinalControl = True
    CP_SP = CarInterface.get_non_essential_params_sp(CP, DEFAULT_CAR)
    self.sla = SpeedLimitAssist(CP, CP_SP)

  def _make_cs(self, events=None) -> car.CarState:
    CS = car.CarState()
    CS.buttonEvents = events or []
    return CS

  def _run_ctrl_frames(self, frames: list[car.CarState]) -> None:
    for cs in frames:
      self.tracker.update(cs)
      self.sla.update_buttons(self.tracker.release_toggle, self.tracker.pressed)

  def test_button_confirm_via_tracker(self) -> None:
    self._run_ctrl_frames([
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=True)]),
      self._make_cs(),
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=False)]),
      self._make_cs(),
      self._make_cs(),
    ])
    self.sla.update_buttons(self.tracker.release_toggle)
    assert self.sla._get_button_release(req_plus=True, req_minus=False)

  def test_press_started_before_prompt_cannot_confirm(self) -> None:
    self.sla.pcm_op_long = False
    self.sla.state = SpeedLimitAssistState.inactive
    self.sla._has_speed_limit = True
    self.sla._speed_limit = 80 * CV.MPH_TO_MS
    button_bit = 1 << ButtonType.accelCruise
    self.sla.update_buttons(0, button_bit)
    assert self.sla._prompt_for_manual_limit()
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla._speed_limit_final_last = 80 * CV.MPH_TO_MS
    self.sla.v_cruise_cluster_prev = 79 * CV.MPH_TO_MS
    self.sla.v_cruise_cluster = 80 * CV.MPH_TO_MS
    self.sla.v_cruise_cluster_conv = 80
    self.sla.speed_limit_final_last_conv = 80
    self.sla.target_set_speed_conv = 80
    self.sla.update_buttons(button_bit, 0)
    assert not self.sla._get_button_release(req_plus=True, req_minus=False)
    assert not self.sla._manual_limit_confirmed()

  def test_press_after_prompt_can_confirm(self) -> None:
    self.sla.manual_prompt_started_at = time.monotonic()
    self._run_ctrl_frames([
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=True)]),
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=False)]),
    ])
    assert self.sla._get_button_release(req_plus=True, req_minus=False)

  def test_short_tap_between_planner_polls_can_confirm(self) -> None:
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla.manual_prompt_started_at = time.monotonic()
    self.sla.manual_prompt_started_frame = -2
    for cs in [
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=True)]),
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=False)]),
    ]:
      self.tracker.update(cs)
    # Simulate plannerd missing both sampled pressed states but observing the release toggle.
    self.sla.update_buttons(self.tracker.release_toggle, self.tracker.pressed)
    assert self.sla._get_button_release(req_plus=True, req_minus=False)

  def test_rapid_press_release_between_polls(self) -> None:
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla.manual_prompt_started_at = time.monotonic()
    self.sla.update_buttons(self.tracker.release_toggle)

    self._run_ctrl_frames([
      self._make_cs([ButtonEvent(type=ButtonType.decelCruise, pressed=True)]),
      self._make_cs([ButtonEvent(type=ButtonType.decelCruise, pressed=False)]),
      self._make_cs(),
      self._make_cs(),
      self._make_cs(),
    ])
    self.sla.update_buttons(self.tracker.release_toggle)
    assert self.sla._get_button_release(req_plus=False, req_minus=True)

  def test_multiple_releases_between_polls(self) -> None:
    self.sla.state = SpeedLimitAssistState.preActive
    self.sla.manual_prompt_started_at = time.monotonic()
    self.sla.update_buttons(self.tracker.release_toggle)

    self._run_ctrl_frames([
      self._make_cs([
        ButtonEvent(type=ButtonType.accelCruise, pressed=True),
        ButtonEvent(type=ButtonType.decelCruise, pressed=True),
      ]),
      self._make_cs([
        ButtonEvent(type=ButtonType.accelCruise, pressed=False),
        ButtonEvent(type=ButtonType.decelCruise, pressed=False),
      ]),
    ])
    self.sla.update_buttons(self.tracker.release_toggle)
    assert self.sla._get_button_release(req_plus=True, req_minus=False)
    assert self.sla._get_button_release(req_plus=False, req_minus=True)

  def test_no_false_positive_same_toggle(self) -> None:
    self.sla.update_buttons(self.tracker.release_toggle)
    self.sla.update_buttons(self.tracker.release_toggle)
    assert not self.sla._get_button_release(req_plus=True, req_minus=False)
    assert not self.sla._get_button_release(req_plus=False, req_minus=True)

  def test_button_confirm_expires(self) -> None:
    self._run_ctrl_frames([
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=True)]),
      self._make_cs([ButtonEvent(type=ButtonType.accelCruise, pressed=False)]),
    ])
    self.sla.update_buttons(self.tracker.release_toggle)
    time.sleep(CRUISE_BUTTON_CONFIRM_HOLD + 0.1)
    assert not self.sla._get_button_release(req_plus=True, req_minus=False)

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.navigation.route_turn_intent import (
  NAV_INSTRUCTION_STALE_S, ROUTE_TURN_HINTS_PARAM, TURN_ACTIVATION_DISTANCE_M, TURN_PASSED_MARGIN_M, RouteTurn,
  RouteTurnHint, RouteTurnHintsToggle, RouteTurnIntent, build_desire_input, direction_for_maneuver,
)


class FakeParams:
  def __init__(self, values=None):
    self.values = dict(values or {})

  def get(self, key, return_default=False):
    if key in self.values:
      return self.values[key]
    return "1" if return_default else None


def update(intent, distance, maneuver_type="turn", modifier="left", route="route-a",
           now=100.0, age=0.0, valid=True, base_desire=log.Desire.none):
  return intent.update(
    now=now,
    received_at=now - age,
    route_id_value=route,
    instruction_valid=valid,
    maneuver_type=maneuver_type,
    maneuver_modifier=modifier,
    maneuver_distance=distance,
    base_desire=base_desire,
  )


def test_left_turn_pulses_once_in_activation_window():
  intent = RouteTurnIntent()
  hints = [update(intent, d) for d in (100.0, 80.0, TURN_ACTIVATION_DISTANCE_M, 30.0, 1.0, -TURN_PASSED_MARGIN_M)]
  assert hints[0].pulse == RouteTurn.none
  assert hints[2].pulse == RouteTurn.left
  assert hints[2].direction == RouteTurn.left
  assert all(hint.pulse == RouteTurn.none for i, hint in enumerate(hints) if i != 2)
  assert hints[3].direction == RouteTurn.left
  assert hints[-1].direction == RouteTurn.left


def test_right_turn_pulses_once_and_clears_after_passing():
  intent = RouteTurnIntent()
  hints = [update(intent, d, modifier="right") for d in (80.0, 45.0, 10.0, -1.0, -10.0)]
  assert [hint.pulse for hint in hints] == [RouteTurn.none, RouteTurn.right, RouteTurn.none, RouteTurn.none, RouteTurn.none]
  assert hints[2].direction == RouteTurn.right
  assert hints[-1].direction == RouteTurn.none


def test_straight_and_curves_do_not_emit_turn_intent():
  assert direction_for_maneuver("turn", "straight") == RouteTurn.none
  assert direction_for_maneuver("continue", "straight") == RouteTurn.none
  assert direction_for_maneuver("continue", "slight left") == RouteTurn.none
  assert direction_for_maneuver("continue", "slight right") == RouteTurn.none

  intent = RouteTurnIntent()
  hints = [update(intent, d, "continue", "slight left") for d in (80.0, 40.0, 5.0)]
  assert all(hint == RouteTurnHint() for hint in hints)


def test_lane_change_instructions_do_not_emit_turn_intent():
  for maneuver_type, modifier in (("fork", "slight left"), ("new name", "left"), ("merge", "right")):
    assert direction_for_maneuver(maneuver_type, modifier) == RouteTurn.none

  intent = RouteTurnIntent()
  assert update(intent, 30.0, "fork", "slight left").pulse == RouteTurn.none


def test_roundabout_uses_supported_maneuver_modifier():
  assert direction_for_maneuver("roundabout", "left") == RouteTurn.left
  assert direction_for_maneuver("roundabout", "right") == RouteTurn.right
  assert direction_for_maneuver("rotary", "slight right") == RouteTurn.right
  intent = RouteTurnIntent()
  assert update(intent, 30.0, "roundabout", "right").pulse == RouteTurn.right


def test_roundabout_without_direction_has_no_hint():
  assert direction_for_maneuver("roundabout", "") == RouteTurn.none
  assert direction_for_maneuver("roundabout", "straight") == RouteTurn.none
  intent = RouteTurnIntent()
  hints = [update(intent, d, "roundabout", "") for d in (70.0, 40.0, 5.0)]
  assert all(hint == RouteTurnHint() for hint in hints)


def test_invalid_instruction_clears_without_repulsing_the_same_maneuver():
  intent = RouteTurnIntent()
  assert update(intent, 30.0).pulse == RouteTurn.left
  assert update(intent, 20.0, valid=False).direction == RouteTurn.none
  assert update(intent, 20.0).pulse == RouteTurn.none


def test_invalid_before_pulse_allows_pulse_after_recovery():
  intent = RouteTurnIntent()
  assert update(intent, 80.0).pulse == RouteTurn.none
  assert update(intent, 30.0, valid=False).direction == RouteTurn.none
  assert update(intent, 30.0).pulse == RouteTurn.left


def test_route_loss_clears_without_repulsing_when_the_same_route_returns():
  intent = RouteTurnIntent()
  assert update(intent, 30.0).pulse == RouteTurn.left
  assert update(intent, 20.0, route=None).direction == RouteTurn.none
  assert update(intent, 20.0).direction == RouteTurn.none
  assert update(intent, 20.0).pulse == RouteTurn.none


def test_stale_instruction_clears_before_the_freshness_bound():
  intent = RouteTurnIntent()
  assert update(intent, 30.0, now=100.0).pulse == RouteTurn.left
  assert update(intent, 20.0, now=100.0 + NAV_INSTRUCTION_STALE_S, age=NAV_INSTRUCTION_STALE_S).direction == RouteTurn.left
  assert update(intent, 20.0, now=100.0 + NAV_INSTRUCTION_STALE_S + 0.1,
                age=NAV_INSTRUCTION_STALE_S + 0.1).direction == RouteTurn.none
  assert update(intent, 20.0, now=100.0 + NAV_INSTRUCTION_STALE_S + 0.2).pulse == RouteTurn.none


def test_route_change_mid_maneuver_clears_before_repulsing():
  intent = RouteTurnIntent()
  assert update(intent, 30.0, route="route-a").pulse == RouteTurn.left
  assert update(intent, 30.0, route="route-b").direction == RouteTurn.none
  hint = update(intent, 30.0, route="route-b")
  assert hint.pulse == RouteTurn.left


def test_maneuver_passed_rearms_for_the_next_maneuver():
  intent = RouteTurnIntent()
  assert update(intent, 30.0).pulse == RouteTurn.left
  assert update(intent, -TURN_PASSED_MARGIN_M - 0.1).direction == RouteTurn.none
  hint = update(intent, 30.0, modifier="right")
  assert hint.pulse == RouteTurn.right


def test_same_maneuver_does_not_repulse_every_frame():
  intent = RouteTurnIntent()
  pulses = []
  for distance in np.arange(80.0, 0.5, -0.5):
    hint = update(intent, float(distance))
    if hint.pulse != RouteTurn.none:
      pulses.append((float(distance), hint.pulse))
  assert len(pulses) == 1
  distance, direction = pulses[0]
  assert direction == RouteTurn.left
  assert TURN_ACTIVATION_DISTANCE_M - 0.5 <= distance <= TURN_ACTIVATION_DISTANCE_M


def test_pulse_waits_until_driver_or_lane_change_desire_is_idle():
  intent = RouteTurnIntent()
  held = update(intent, 30.0, base_desire=log.Desire.laneChangeLeft)
  assert held.direction == RouteTurn.left
  assert held.pulse == RouteTurn.none
  assert update(intent, 29.0, base_desire=log.Desire.none).pulse == RouteTurn.left
  assert update(intent, 28.0, base_desire=log.Desire.none).pulse == RouteTurn.none


def test_driver_and_lane_change_desires_take_precedence_over_route_hint():
  hint = RouteTurnHint(direction=RouteTurn.right, pulse=RouteTurn.right)
  assert np.argmax(build_desire_input(log.Desire.laneChangeLeft, hint, 8)) == log.Desire.laneChangeLeft
  assert np.argmax(build_desire_input(log.Desire.turnLeft, hint, 8)) == log.Desire.turnLeft
  assert np.argmax(build_desire_input(log.Desire.none, hint, 8)) == RouteTurn.right
  # Keep the original Desire.none encoding when there is no route pulse.
  assert np.argmax(build_desire_input(log.Desire.none, RouteTurnHint(), 8)) == log.Desire.none


def test_route_turn_hints_toggle_defaults_enabled_when_key_is_absent():
  gate = RouteTurnHintsToggle(FakeParams())
  assert gate.enabled(now=10.0) is True


def test_route_turn_hints_toggle_reads_stored_disabled_value_and_caches():
  params = FakeParams({ROUTE_TURN_HINTS_PARAM: "0"})
  gate = RouteTurnHintsToggle(params)

  assert gate.enabled(now=10.0) is False
  params.values[ROUTE_TURN_HINTS_PARAM] = "1"
  assert gate.enabled(now=10.5) is False  # cached until the refresh interval elapses
  assert gate.enabled(now=11.0) is True


def test_route_turn_hints_toggle_treats_unreadable_params_as_enabled():
  class UnreadableParams:
    def get(self, *args, **kwargs):
      raise RuntimeError("params unavailable")

  assert RouteTurnHintsToggle(UnreadableParams()).enabled(now=10.0) is True

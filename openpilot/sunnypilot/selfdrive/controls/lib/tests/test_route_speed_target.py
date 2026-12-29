from types import SimpleNamespace
from unittest.mock import MagicMock

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.route_speed import RouteSpeedTarget

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


def _planner(route_target: RouteSpeedTarget) -> LongitudinalPlannerSP:
  planner = object.__new__(LongitudinalPlannerSP)
  planner.openpilot_longitudinal = True
  planner.source = LongitudinalPlanSource.cruise
  planner.events_sp = MagicMock()
  planner.scc = SimpleNamespace(
    update=MagicMock(),
    vision=SimpleNamespace(output_v_target=30.0, output_a_target=0.0),
    map=SimpleNamespace(output_v_target=28.0, output_a_target=0.0),
  )
  planner.resolver = MagicMock()
  planner.resolver.speed_limit = 50 / 3.6
  planner.resolver.speed_limit_final_last = 50 / 3.6
  planner.resolver.speed_limit_valid = True
  planner.resolver.speed_limit_last_valid = True
  planner.resolver.distance = 0.0
  planner.sla_assist = SimpleNamespace(enabled=True, update=MagicMock(), output_v_target=22.0, output_a_target=0.0)
  planner.sla_auto = SimpleNamespace(enabled=False, update=MagicMock(), output_v_target=0.0, output_a_target=0.0,
                                     long_engaged_prev=False, is_active=False, _speed_limit_final_last=0.0)
  planner._update_route_speed_target = MagicMock(return_value=route_target)
  return planner


def _sm():
  car_state = SimpleNamespace(vCruiseCluster=90.0, cruiseState=SimpleNamespace(enabled=True), vEgo=15.0)
  car_control = SimpleNamespace(longActive=True, enabled=True, cruiseControl=SimpleNamespace(override=False))
  return {"carState": car_state, "carControl": car_control}


def test_route_target_joins_min_selection_as_its_own_source():
  planner = _planner(RouteSpeedTarget(True, 8.0, -1.0, 100.0, 12.0, "mapbox", True, "active"))
  v_target, _ = planner.update_targets(_sm(), v_ego=15.0, a_ego=0.0, v_cruise=25.0)
  assert planner.source == LongitudinalPlanSource.routeSpeed
  assert v_target == 8.0


def test_route_target_is_capped_by_manual_cruise():
  planner = _planner(RouteSpeedTarget(True, 30.0, 0.0, 100.0, None, None, False, "active"))
  v_target, _ = planner.update_targets(_sm(), v_ego=15.0, a_ego=0.0, v_cruise=20.0)
  assert v_target <= 20.0


def test_inactive_route_target_does_not_replace_existing_resolver_behavior():
  planner = _planner(RouteSpeedTarget(False, status="cleared"))
  v_target, _ = planner.update_targets(_sm(), v_ego=15.0, a_ego=0.0, v_cruise=25.0)
  assert planner.source == LongitudinalPlanSource.speedLimitAssist
  assert v_target == 22.0
  planner.resolver.update.assert_called_once()
  planner.sla_assist.update.assert_called_once()


def test_route_source_is_a_distinct_enum_value():
  assert LongitudinalPlanSource.routeSpeed != LongitudinalPlanSource.speedLimitAssist
  assert LongitudinalPlanSource.schema.enumerants["routeSpeed"] == LongitudinalPlanSource.routeSpeed

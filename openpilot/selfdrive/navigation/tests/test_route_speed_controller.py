import time
from unittest.mock import patch

from openpilot.selfdrive.navigation.route_profile import build_route_speed_profile as build_profile
from openpilot.sunnypilot.selfdrive.controls.lib.route_speed import RouteSpeedController


class NoParams:
  def get(self, _key):
    return None


def test_route_profile_build_does_not_block_planner_update():
  route = [(0.0, 0.0), (0.0, 0.02)]

  def slow_build(*args, **kwargs):
    time.sleep(0.15)
    return build_profile(*args, **kwargs)

  controller = RouteSpeedController(NoParams())
  with patch("openpilot.sunnypilot.selfdrive.controls.lib.route_speed.build_route_speed_profile", slow_build):
    start = time.perf_counter()
    pending = controller.update(route, True, (0.0, 0.0), 10.0, 20.0)
    update_elapsed = time.perf_counter() - start
    assert update_elapsed < 0.1
    assert not pending.active
    assert pending.status == "unavailable"

    deadline = time.monotonic() + 2.0
    ready = pending
    while time.monotonic() < deadline and not ready.active:
      time.sleep(0.01)
      ready = controller.update(route, False, (0.0, 0.0), 10.0, 20.0)

  assert ready.active
  assert ready.v_target <= 20.0


def test_cruise_rebuild_keeps_current_route_cap_until_replacement_is_ready():
  route = [(0.0, 0.0), (0.0, 0.02)]
  controller = RouteSpeedController(NoParams())
  first = controller.update(route, True, (0.0, 0.0), 10.0, 20.0)
  deadline = time.monotonic() + 2.0
  while time.monotonic() < deadline and not first.active:
    time.sleep(0.01)
    first = controller.update(route, False, (0.0, 0.0), 10.0, 20.0)
  assert first.active
  old_profile = controller.profile

  def slow_build(*args, **kwargs):
    time.sleep(0.15)
    return build_profile(*args, **kwargs)

  with patch("openpilot.sunnypilot.selfdrive.controls.lib.route_speed.build_route_speed_profile", slow_build):
    updated = controller.update(route, True, (0.0, 0.0), 10.0, 10.0)
    assert updated.active
    assert updated.v_target <= 10.0
    assert controller.profile is old_profile
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and controller.profile is old_profile:
      time.sleep(0.01)
      controller.update(route, False, (0.0, 0.0), 10.0, 10.0)
    assert controller.profile is not old_profile

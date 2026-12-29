"""Planner-side route speed state.

The navigation stack publishes geometry, the route profile is computed here from that geometry, and the longitudinal
planner consumes the resulting cap as a separate target.  Nothing here changes the speed-limit resolver.
"""
from __future__ import annotations

import time
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from openpilot.selfdrive.navigation.route import RouteTracker, local_meters, nearest_segment
from openpilot.selfdrive.navigation.route_profile import (
  MAPBOX_SOURCE, ROUTE_MAX_DECEL_MS2, ROUTE_MATCH_MAX_LATERAL_M, MapboxMaxSpeed, OsmLiveLimit,
  RouteSpeedProfile, build_route_speed_profile, route_id,
)

if TYPE_CHECKING:
  from openpilot.common.params import Params

ROUTE_REBUILD_CRUISE_DELTA_MS = 0.25
ROUTE_STALE_S = 30.0  # navd resends every 10 s; a much older route must not keep capping speed
_PROFILE_EXECUTOR = ThreadPoolExecutor(max_workers=1, thread_name_prefix="route-speed-profile")


@dataclass(frozen=True)
class RouteSpeedTarget:
  active: bool
  v_target: float = 0.0
  a_target: float = 0.0
  progress_m: float = 0.0
  posted_limit_ms: float | None = None
  posted_source: str | None = None
  posted_available: bool = False
  status: str = "cleared"
  osm: OsmLiveLimit | None = None
  profile: RouteSpeedProfile | None = None


class RouteSpeedController:
  def __init__(self, params: Params | None = None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.route: np.ndarray | None = None
    self.route_id: str | None = None
    self.tracker: RouteTracker | None = None
    self.profile: RouteSpeedProfile | None = None
    self.v_cruise: float | None = None
    self.status = "cleared"
    self._last_target = RouteSpeedTarget(False)
    self._annotations: MapboxMaxSpeed | None = None
    self._last_route_update = 0.0
    self._profile_future: Future | None = None
    self._profile_request_route_id: str | None = None
    self._profile_request_cruise: float | None = None

  def reset(self, status: str = "cleared") -> None:
    if self._profile_future is not None:
      self._profile_future.cancel()
    self.route = None
    self.route_id = None
    self.tracker = None
    self.profile = None
    self.v_cruise = None
    self._profile_future = None
    self._profile_request_route_id = None
    self._profile_request_cruise = None
    self._annotations = None
    self._last_route_update = 0.0
    self.status = status
    self._last_target = RouteSpeedTarget(False, status=status)

  @property
  def active(self) -> bool:
    return self._last_target.active

  @property
  def target(self) -> RouteSpeedTarget:
    return self._last_target

  def _read_annotations(self, route_id_value: str) -> MapboxMaxSpeed | None:
    try:
      raw = self.params.get("NavRouteSpeedLimits")
    except Exception:  # key may be absent in an older params library during a rolling upgrade
      return None
    if not isinstance(raw, dict) or raw.get("source") != MAPBOX_SOURCE:
      return None
    if raw.get("route_id") != route_id_value:
      return None
    distances = raw.get("distances_m")
    speeds = raw.get("maxspeed_ms")
    if not isinstance(distances, (list, tuple)) or not isinstance(speeds, (list, tuple)) or not len(speeds):
      return None
    if len(distances) != len(speeds):
      return None
    try:
      distance_values = np.asarray(distances, dtype=np.float64)
      speed_values = np.asarray([np.nan if v is None else float(v) for v in speeds], dtype=np.float64)
    except (TypeError, ValueError):
      return None
    annotation = MapboxMaxSpeed(distance_values, speed_values, scaled=bool(raw.get("scaled", False)))
    return annotation if annotation.available else None

  def _build(self, v_cruise: float, osm: OsmLiveLimit | None, keep_current: bool = False) -> None:
    assert self.route is not None
    # Route geometry may span tens of thousands of 2 m samples. Build away from
    # the planner's 20 Hz loop. A new route invalidates the old profile, while a
    # same-route cruise update can keep using the old profile under the current
    # manual ceiling until its replacement is ready.
    if not keep_current:
      self.profile = None
    if self._profile_future is not None:
      self._profile_future.cancel()
    self._profile_request_route_id = self.route_id
    self._profile_request_cruise = v_cruise
    self._profile_future = _PROFILE_EXECUTOR.submit(
      build_route_speed_profile, self.route.copy(), v_cruise, self._annotations, osm,
    )

  def _collect_profile(self) -> None:
    future = self._profile_future
    if future is None or not future.done():
      return
    self._profile_future = None
    if self._profile_request_route_id != self.route_id or self.route is None:
      return
    try:
      self.profile = future.result()
      self.v_cruise = self._profile_request_cruise
    except Exception as exc:
      self.v_cruise = None
      try:
        from openpilot.system.loggerd import cloudlog
        cloudlog.error(f"route speed profile build failed: {exc!r}")
      except Exception:
        import logging
        logging.getLogger(__name__).exception("route speed profile build failed", exc_info=(type(exc), exc, exc.__traceback__))
    self._profile_request_cruise = None

  def update(self, nav_route, route_updated: bool, gps: tuple[float, float] | None, v_ego: float,
             v_cruise: float, osm: OsmLiveLimit | None = None) -> RouteSpeedTarget:
    """Update from the current navRoute and GPS fix.

    nav_route is (longitude, latitude) pairs.  route_updated says the planner received a fresh navRoute message.
    """
    now = time.monotonic()
    if route_updated:
      self._last_route_update = now
      if nav_route is None or len(nav_route) < 2:
        self.reset("unavailable")
        return self._last_target
      new_route = np.asarray(nav_route, dtype=np.float64).reshape((-1, 2))
      new_id = route_id(new_route)
      if new_id != self.route_id:
        self.route = new_route
        self.route_id = new_id
        self.tracker = RouteTracker(new_route)
        self._annotations = self._read_annotations(new_id)
        self._build(v_cruise, osm)
      elif self._profile_future is None and (self.profile is None or self.v_cruise is None or
                                             abs(self.v_cruise - v_cruise) > ROUTE_REBUILD_CRUISE_DELTA_MS):
        self._build(v_cruise, osm, keep_current=self.profile is not None)
      elif self._profile_future is not None and self._profile_request_cruise is not None and \
          abs(self._profile_request_cruise - v_cruise) > ROUTE_REBUILD_CRUISE_DELTA_MS:
        self._build(v_cruise, osm, keep_current=self.profile is not None)

    self._collect_profile()

    if self.profile is not None and now - self._last_route_update > ROUTE_STALE_S:
      self.reset("stale route")
      self._last_target = RouteSpeedTarget(False, status="stale route", osm=osm)
      return self._last_target

    if self.route is None or self.tracker is None or self.profile is None or not self.profile.valid:
      self.status = "unavailable" if self.route is not None or route_updated else "cleared"
      self._last_target = RouteSpeedTarget(False, status=self.status, osm=osm, profile=self.profile)
      return self._last_target

    if gps is None:
      # Without a position there is no verified route match, so no cap may remain active. Keep the geometry so the cap
      # can resume when a fresh fix arrives, but do not report the previous target as current.
      self.status = "no GPS fix"
      self._last_target = RouteSpeedTarget(False, status=self.status, osm=osm, profile=self.profile)
      return self._last_target

    progress = self.tracker.project(float(gps[0]), float(gps[1]))
    path = self.tracker.path
    point = local_meters([gps[0], gps[1]], self.route[0])
    _, _, lateral = nearest_segment(path[:-1], path[1:], point)
    if lateral > ROUTE_MATCH_MAX_LATERAL_M or progress > self.profile.length_m + 5.0:
      self.reset("off route")
      self._last_target = RouteSpeedTarget(False, status="off route", osm=osm)
      return self._last_target

    profile_speed = self.profile.speed_at(progress)
    if profile_speed is None:
      self.reset("invalid route")
      self._last_target = RouteSpeedTarget(False, status="invalid route", osm=osm)
      return self._last_target
    target_speed = min(profile_speed, float(v_cruise))

    a_target = float(np.clip((target_speed - max(v_ego, 0.0)) / 2.0, -ROUTE_MAX_DECEL_MS2, 0.0))
    self.status = "active"
    self._last_target = RouteSpeedTarget(
      True, float(target_speed), a_target, float(progress), self.profile.posted_at(progress),
      self.profile.posted.source, self.profile.posted.available, self.status, osm, self.profile,
    )
    return self._last_target

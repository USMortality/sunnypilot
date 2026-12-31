"""Destination dialog for the mici on-road view.

Place search runs only on submit, off the render thread.  Queries and a coarse location bias are sent to the selected
provider; only an in-memory recent-query cache is kept.  Raw latitude/longitude entry remains as a fallback.  The only
stored destination is the existing NavDestination parameter, written through the shared navigation destination helper.
"""
from __future__ import annotations

import time

import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.navigation.destination import (
  InvalidDestination, clear_destination, destination_from_text, get_destination, set_destination,
)
from openpilot.selfdrive.navigation.geocode import current_position
from openpilot.selfdrive.navigation.route_status import RouteState, RouteStatusTracker
from openpilot.selfdrive.navigation.destination_search import (
  DESTINATION_SET, MAX_RESULTS, DestinationSearch, result_value,
)
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigInputDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller

SEARCH_PRIVACY_NOTE = "online · not stored"


def _valid_latitude(text: str) -> bool:
  try:
    return -90.0 <= float(text) <= 90.0
  except ValueError:
    return False


def _valid_longitude(text: str) -> bool:
  try:
    return -180.0 <= float(text) <= 180.0
  except ValueError:
    return False


def _format_speed(speed_ms: float) -> str:
  if speed_ms <= 0.0:
    return "--"
  return f"{round(speed_ms * (CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH))} {'km/h' if ui_state.is_metric else 'mph'}"


class NavDestinationDialog(NavScroller):
  def __init__(self):
    super().__init__()
    self._status_tracker = RouteStatusTracker()
    self._search = DestinationSearch()
    self._last_query = ""
    self._search_used = False
    self._shown_results = ()
    self._destination_set_seen = False
    self._error = ""
    destination = get_destination(ui_state.params)
    self._latitude = "" if destination is None else f"{destination['latitude']:.6f}"
    self._longitude = "" if destination is None else f"{destination['longitude']:.6f}"

    self._search_button = BigButton("search", SEARCH_PRIVACY_NOTE)
    self._latitude_button = BigButton("latitude", self._latitude or "tap to enter")
    self._longitude_button = BigButton("longitude", self._longitude or "tap to enter")
    self._set_button = BigButton("set destination", "use these coordinates")
    self._clear_button = BigButton("clear destination", "")
    self._status = GreyBigButton("route status", "")
    self._posted = GreyBigButton("posted limit (legal)", "")
    self._resolver = GreyBigButton("speed-limit resolver", "")

    self._result_buttons = []
    for index in range(MAX_RESULTS):
      button = BigButton("result", "")
      button.set_click_callback(lambda index=index: self._select_result(index))
      button.set_visible(False)
      self._result_buttons.append(button)

    self._search_button.set_click_callback(self._edit_search)
    self._latitude_button.set_click_callback(self._edit_latitude)
    self._longitude_button.set_click_callback(self._edit_longitude)
    self._set_button.set_click_callback(self._set_destination)
    self._clear_button.set_click_callback(self._clear)

    self._scroller.add_widgets([
      self._search_button, *self._result_buttons, self._latitude_button, self._longitude_button,
      self._set_button, self._clear_button, self._status, self._posted, self._resolver,
    ])

  def _edit_search(self):
    gui_app.push_widget(BigInputDialog("search place or address", default_text=self._last_query, minimum_length=3,
                                      confirm_callback=self._on_search))

  def _on_search(self, text: str):
    query = text.strip()
    if len(query) < 3:
      return
    self._last_query = query
    self._search_used = True
    near = None
    try:
      near = current_position(ui_state.sm)
    except (AttributeError, KeyError, TypeError):
      near = None
    if self._search.start(query, near):
      self._destination_set_seen = False
      self._search_button.set_value(f'"{query}"')
      self._sync_search()

  def _sync_search(self):
    self._search.update()
    results = self._search.results
    if results is not self._shown_results:
      self._shown_results = results
      self._show_results(results)

  def _show_results(self, results):
    for index, button in enumerate(self._result_buttons):
      if index < len(results):
        place = results[index]
        button.set_text(place.name or place.address or "place")
        button.set_value(result_value(place, self._search.near, ui_state.is_metric))
        button.set_visible(True)
      else:
        button.set_visible(False)

  def _select_result(self, index: int):
    results = self._search.results
    if not 0 <= index < len(results):
      return
    place = results[index]
    try:
      destination = self._search.select(index, lambda latitude, longitude: set_destination(
        latitude, longitude, ui_state.params))
    except (InvalidDestination, ValueError) as exc:
      self._error = str(exc)
      self._status.set_value(f"invalid coordinates — {self._error}")
      return
    if destination is None:
      return
    self._error = ""
    self._destination_set_seen = False
    self._latitude = f"{place.latitude:.6f}"
    self._longitude = f"{place.longitude:.6f}"
    self._latitude_button.set_value(self._latitude)
    self._longitude_button.set_value(self._longitude)
    self._status.set_value(DESTINATION_SET)

  def _edit_latitude(self):
    gui_app.push_widget(BigInputDialog("latitude", default_text=self._latitude, minimum_length=1,
                                      confirm_callback=self._on_latitude, text_validator=_valid_latitude))

  def _edit_longitude(self):
    gui_app.push_widget(BigInputDialog("longitude", default_text=self._longitude, minimum_length=1,
                                      confirm_callback=self._on_longitude, text_validator=_valid_longitude))

  def _on_latitude(self, text: str):
    self._latitude = text.strip()
    self._latitude_button.set_value(self._latitude)
    # A coordinate needs both values; continue straight into longitude.
    self._edit_longitude()

  def _on_longitude(self, text: str):
    self._longitude = text.strip()
    self._longitude_button.set_value(self._longitude)

  def _set_destination(self):
    try:
      destination = destination_from_text(self._latitude, self._longitude)
      set_destination(destination["latitude"], destination["longitude"], ui_state.params)
    except (InvalidDestination, ValueError) as exc:
      self._error = str(exc)
      self._status.set_value(f"invalid coordinates — {self._error}")
      return
    self._error = ""
    self._search.clear()
    self._shown_results = ()
    self._show_results(())
    self._status.set_value("destination set — requesting route")

  def _clear(self):
    clear_destination(ui_state.params)
    self._search.clear()
    self._shown_results = ()
    self._show_results(())
    self._search_button.set_value(SEARCH_PRIVACY_NOTE if not self._search_used else "tap to search for a place")
    self._latitude = self._longitude = ""
    self._latitude_button.set_value("tap to enter")
    self._longitude_button.set_value("tap to enter")
    self._error = ""
    self._destination_set_seen = False
    self._status_tracker = RouteStatusTracker()
    self._status.set_value("destination cleared — no active route")

  @staticmethod
  def _route_coordinates() -> tuple | None:
    try:
      if not ui_state.sm.valid.get("navRoute", False) or not ui_state.sm.alive.get("navRoute", False):
        return None
      message = ui_state.sm["navRoute"]
      if len(message.coordinates) < 2:
        return None
      return tuple((c.longitude, c.latitude) for c in message.coordinates)
    except (AttributeError, KeyError, TypeError):
      return None

  @staticmethod
  def _instruction_valid() -> bool:
    try:
      return bool(ui_state.sm.valid.get("navInstruction", False) and ui_state.sm.alive.get("navInstruction", False))
    except (AttributeError, KeyError, TypeError):
      return False

  def _posted_text(self) -> str:
    try:
      if not ui_state.sm.valid.get("longitudinalPlanSP", False) or not ui_state.sm.alive.get("longitudinalPlanSP", False):
        return "unavailable — waiting for planner"
      route_speed = ui_state.sm["longitudinalPlanSP"].routeSpeed
      if route_speed.postedLimitAvailable:
        return f"{_format_speed(route_speed.postedLimit)} · Mapbox"
    except (AttributeError, KeyError, TypeError):
      pass
    try:
      map_data = ui_state.sm["liveMapDataSP"]
      if (ui_state.sm.valid.get("liveMapDataSP", False) and ui_state.sm.alive.get("liveMapDataSP", False)
          and map_data.speedLimitValid):
        return f"Mapbox unavailable · OSM now {_format_speed(map_data.speedLimit)} (current only)"
    except (AttributeError, KeyError, TypeError):
      pass
    return "Mapbox unavailable · OSM has no route-wide query"

  def _resolver_text(self) -> str:
    try:
      if not ui_state.sm.valid.get("longitudinalPlanSP", False) or not ui_state.sm.alive.get("longitudinalPlanSP", False):
        return "unavailable — waiting for planner"
      resolver = ui_state.sm["longitudinalPlanSP"].speedLimit.resolver
      if resolver.speedLimitValid:
        source = "car" if resolver.source == 1 else "map" if resolver.source == 2 else "none"
        return f"{_format_speed(resolver.speedLimitFinal)} · {source}"
    except (AttributeError, KeyError, TypeError):
      pass
    return "no limit"

  def _update_state(self):
    super()._update_state()
    self._sync_search()
    destination = get_destination(ui_state.params)
    status = self._status_tracker.update(destination, self._route_coordinates(), self._instruction_valid(), time.monotonic())
    if self._search.message == DESTINATION_SET and status.state == RouteState.SET:
      self._destination_set_seen = True
    elif self._search.message == DESTINATION_SET and (self._destination_set_seen or
                                                      status.state in (RouteState.ACTIVE, RouteState.RECOMPUTED)):
      self._search.dismiss_message()
    if self._search.message is not None:
      self._status.set_value(self._search.message)
    elif self._error and status.state != RouteState.CLEARED:
      self._status.set_value(f"{status.message} — {self._error}")
    else:
      detail = f"{status.message} · {status.detail}" if status.detail else status.message
      self._status.set_value(detail)
    self._posted.set_value(self._posted_text())
    self._resolver.set_value(self._resolver_text())
    self._clear_button.set_text("clear destination" if destination is not None else "no destination set")

  def _render(self, rect: rl.Rectangle):
    super()._render(rect)

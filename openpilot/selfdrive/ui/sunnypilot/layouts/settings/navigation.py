"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import math
import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.selfdrive.navigation import geocode
from openpilot.selfdrive.navigation.destination import (
  InvalidDestination, clear_destination, get_destination, set_destination,
)
from openpilot.selfdrive.navigation.destination_search import (
  DESTINATION_SET, MAX_RESULTS, DestinationSearch, result_value,
)
from openpilot.selfdrive.navigation.route_status import RouteState, RouteStatusTracker
from openpilot.selfdrive.navigation.route_turn_intent import (
  RouteTurnHintsToggle, write_route_turn_hints_enabled,
)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, TextAlignmentVertical, gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.sunnypilot.lib.styles import style
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.keyboard import Keyboard
from openpilot.system.ui.widgets.label import Label, gui_label
from openpilot.system.ui.widgets.list_view import (
  BUTTON_HEIGHT, BUTTON_WIDTH, ITEM_TEXT_VALUE_COLOR, TEXT_PADDING, ButtonAction, ListItem, button_item, text_item, toggle_item,
)
from openpilot.system.ui.widgets.scroller_tici import Scroller

SEARCH_PRIVACY_NOTE = tr_noop("Search queries go to the online provider and are not stored.")
RESULT_VALUE_FONT_SIZE = 36


class _OneLineNote(Label):
  def __init__(self, text: str):
    super().__init__(text, 36, FontWeight.NORMAL, TextAlignment.LEFT, text_padding=20,
                     text_color=style.ITEM_TEXT_VALUE_COLOR, elide_right=True)
    self.set_rect(rl.Rectangle(0, 0, 600, 70))

  def set_parent_rect(self, parent_rect: rl.Rectangle) -> None:
    super().set_parent_rect(parent_rect)
    self._rect.width = parent_rect.width


class _ResultAction(ButtonAction):
  """Result value is drawn smaller so short address and distance both fit on one line."""

  def get_width_hint(self) -> float:
    value_text = self.value
    if value_text:
      text_width = measure_text_cached(self._font, value_text, RESULT_VALUE_FONT_SIZE).x
      return math.ceil(text_width) + BUTTON_WIDTH + TEXT_PADDING
    return BUTTON_WIDTH

  def _render(self, rect: rl.Rectangle) -> bool:
    self._button.set_text(self.text)
    self._button.set_enabled(self.enabled)
    button_rect = rl.Rectangle(rect.x + rect.width - BUTTON_WIDTH, rect.y + (rect.height - BUTTON_HEIGHT) / 2, BUTTON_WIDTH, BUTTON_HEIGHT)
    self._button.render(button_rect)

    value_text = self.value
    if value_text:
      value_rect = rl.Rectangle(rect.x, rect.y, rect.width - BUTTON_WIDTH - TEXT_PADDING, rect.height)
      gui_label(value_rect, value_text, font_size=RESULT_VALUE_FONT_SIZE, color=ITEM_TEXT_VALUE_COLOR,
                font_weight=FontWeight.NORMAL, alignment=TextAlignment.LEFT, alignment_vertical=TextAlignmentVertical.MIDDLE)

    pressed = self._pressed
    self._pressed = False
    return pressed


class _ResultRow(ListItem):
  """A result row that can be tapped anywhere, not only on its action button."""

  def __init__(self, callback: Callable[[], None]):
    super().__init__(title="", action_item=_ResultAction(tr("SELECT")), callback=callback)
    self._row_clicked = callback

  def set_result(self, title: str, value: str) -> None:
    self._title = title
    self.action_item.set_value(value)

  def clear_result(self) -> None:
    self._title = ""
    self.action_item.set_value("")

  def _handle_mouse_release(self, mouse_pos) -> None:
    if not self.is_visible or not self.enabled:
      return
    if self.action_item is not None:
      action_rect = self.get_right_item_rect(self._rect)
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), action_rect):
        return
    self._row_clicked()


def _stored_route_turn_hints_enabled() -> bool:
  return RouteTurnHintsToggle(ui_state.params).enabled()


def _stored_route_speed_enabled() -> bool:
  return ui_state.params.get_bool("SmartCruiseControlRoute")


def _stored_navigation_enabled() -> bool:
  return ui_state.params.get_bool("NavigationEnabled")


class NavigationLayout(Widget):
  def __init__(self, search_fn: Callable[..., object] | None = None):
    super().__init__()
    self._search = DestinationSearch(geocode.search if search_fn is None else search_fn)
    self._last_query = ""
    self._shown_results = ()
    self._error = ""
    self._status_notice = ""
    self._keyboard: Keyboard | None = None
    self._route_status = RouteStatusTracker()
    self._destination_set_seen = False

    self._search_item = button_item(
      tr("Place Search"), tr("SEARCH"), callback=self._open_search_keyboard,
    )
    self._search_item.action_item.set_value(lambda: self._last_query or tr("place or address"))
    self._privacy_note = _OneLineNote(tr(SEARCH_PRIVACY_NOTE))
    self._navigation_toggle = toggle_item(
      tr("On-road navigation panel"),
      tr("Show route guidance in a right-side panel beside the driving camera when a destination is active."),
      initial_state=_stored_navigation_enabled(),
      callback=self._on_navigation_toggled,
    )
    self._route_turn_hints_toggle = toggle_item(
      tr("Route turn hints to model"),
      tr("Use upcoming left and right route maneuvers as a one-frame desire hint to the driving model."),
      initial_state=_stored_route_turn_hints_enabled(),
      callback=self._on_route_turn_hints_toggled,
    )
    self._route_speed_toggle = toggle_item(
      tr("Smart Cruise Control - Route"),
      tr("Use route geometry to slow for curves, and combine with available route speed limits when Speed Limit Assist or Auto is active."),
      initial_state=_stored_route_speed_enabled(),
      callback=self._on_route_speed_toggled,
    )
    self._status_item = text_item(tr("Status"), lambda: self._status_text)

    self._result_rows = []
    for index in range(MAX_RESULTS):
      row = _ResultRow(lambda index=index: self._select_result(index))
      row.set_visible(False)
      self._result_rows.append(row)

    self._clear_item = button_item(tr("Clear Destination"), tr("CLEAR"), callback=self._clear_destination)

    items = [
      self._search_item,
      self._privacy_note,
      self._navigation_toggle,
      self._route_turn_hints_toggle,
      self._route_speed_toggle,
      self._status_item,
      *self._result_rows,
      self._clear_item,
    ]
    self._scroller = Scroller(items, line_separator=True, spacing=0)

  @property
  def _status_text(self) -> str:
    if self._error:
      return f"invalid coordinates — {self._error}"
    destination = get_destination(ui_state.params)
    route = self._route_coordinates()
    instruction_valid = self._instruction_valid()
    status = self._route_status.update(destination, route, instruction_valid, time.monotonic())
    if self._search.message == DESTINATION_SET and status.state == RouteState.SET:
      self._destination_set_seen = True
    elif self._search.message == DESTINATION_SET and (self._destination_set_seen or
                                                       status.state in (RouteState.ACTIVE, RouteState.RECOMPUTED)):
      self._search.dismiss_message()
    if self._search.message is not None:
      return self._search.message
    if self._status_notice and status.state == RouteState.CLEARED:
      return self._status_notice
    return f"{status.message} · {status.detail}" if status.detail else status.message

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

  def _open_text_keyboard(self, title: str, current_text: str, on_confirm: Callable[[str], None],
                          min_text_size: int = 1) -> Keyboard:
    keyboard = Keyboard(max_text_size=255, min_text_size=min_text_size)
    keyboard.set_title(title)
    keyboard.set_text(current_text)

    def callback(result: DialogResult):
      if result == DialogResult.CONFIRM:
        on_confirm(keyboard.text.strip())

    keyboard.set_callback(callback)
    self._keyboard = keyboard
    gui_app.push_widget(keyboard)
    return keyboard

  def _open_search_keyboard(self) -> None:
    self._open_text_keyboard(tr("Search place or address"), self._last_query, self._submit_search, min_text_size=3)

  def _submit_search(self, text: str) -> bool:
    query = text.strip()
    if len(query) < 3:
      return False
    self._last_query = query
    self._error = ""
    self._status_notice = ""
    near = None
    try:
      near = geocode.current_position(ui_state.sm)
    except (AttributeError, KeyError, TypeError):
      near = None
    if not self._search.start(query, near):
      return False
    self._sync_search()
    return True

  def _sync_search(self) -> None:
    self._search.update()
    results = self._search.results
    if results is not self._shown_results:
      self._shown_results = results
      self._show_results(results)

  def _show_results(self, results) -> None:
    for index, row in enumerate(self._result_rows):
      if index < len(results):
        place = results[index]
        row.set_result(place.name or place.address or tr("place"), result_value(place, self._search.near, ui_state.is_metric))
        row.set_visible(True)
      else:
        row.clear_result()
        row.set_visible(False)

  def _select_result(self, index: int) -> None:
    results = self._search.results
    if not 0 <= index < len(results):
      return
    place = results[index]
    try:
      destination = self._search.select(index, lambda latitude, longitude: set_destination(
        latitude, longitude, ui_state.params))
    except (InvalidDestination, ValueError) as exc:
      self._error = str(exc)
      return
    if destination is None:
      return
    self._error = ""
    self._status_notice = ""
    self._destination_set_seen = False

  def _clear_destination(self) -> None:
    clear_destination(ui_state.params)
    self._search.clear()
    self._shown_results = ()
    self._show_results(())
    self._error = ""
    self._destination_set_seen = False
    self._route_status = RouteStatusTracker()
    self._status_notice = tr("destination cleared — no active route")

  def _on_route_turn_hints_toggled(self, enabled: bool) -> None:
    write_route_turn_hints_enabled(ui_state.params, enabled)

  def _on_navigation_toggled(self, enabled: bool) -> None:
    ui_state.params.put("NavigationEnabled", enabled)

  def _on_route_speed_toggled(self, enabled: bool) -> None:
    ui_state.params.put("SmartCruiseControlRoute", enabled)

  def _update_state(self):
    self._sync_search()

  def _render(self, rect):
    self._scroller.render(rect)

  def show_event(self):
    self._scroller.show_event()
    self._sync_search()
    self._route_turn_hints_toggle.action_item.set_state(_stored_route_turn_hints_enabled())
    self._route_speed_toggle.action_item.set_state(_stored_route_speed_enabled())
    self._navigation_toggle.action_item.set_state(_stored_navigation_enabled())

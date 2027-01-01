import os
import sys
import threading
import time
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

os.environ["RAYLIB_BACKEND"] = "headless"
os.environ["SCALE"] = "1.0"
os.environ["BIG"] = "1"
REPO_ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO_ROOT / "opendbc_repo"))


class FakeParams:
  def __init__(self):
    self.values = {}

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class FakeSM:
  def __init__(self):
    self.valid = {"gpsLocation": True, "gpsLocationExternal": False}
    self.alive = {}
    self.logMonoTime = {"gpsLocation": 1, "gpsLocationExternal": 0}
    self._gps = SimpleNamespace(hasFix=True, latitude=49.0, longitude=8.4)

  @property
  def recv_time(self):
    return {"gpsLocation": time.monotonic() - 1.0, "gpsLocationExternal": 0.0}

  def __getitem__(self, key):
    return self._gps


fake_params = FakeParams()
fake_sm = FakeSM()
fake_ui_state = types.ModuleType("openpilot.selfdrive.ui.ui_state")
fake_ui_state.ui_state = SimpleNamespace(params=fake_params, sm=fake_sm, is_metric=True)
sys.modules["openpilot.selfdrive.ui.ui_state"] = fake_ui_state

from openpilot.selfdrive.navigation.destination import get_destination, set_destination
from openpilot.selfdrive.navigation.destination_search import (
  DESTINATION_SET, MAX_RESULTS, NO_RESULTS, SEARCH_UNAVAILABLE, SEARCHING,
)
from openpilot.selfdrive.navigation.geocode import Place, SearchError
from openpilot.selfdrive.navigation.route_turn_intent import ROUTE_TURN_HINTS_PARAM
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import navigation
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.navigation import NavigationLayout
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import DialogResult


@pytest.fixture(scope="module")
def gui():
  gui_app.init_window("navigation layout test")
  yield gui_app
  gui_app.close()


@pytest.fixture(autouse=True)
def reset_destination(gui):
  fake_params.values.clear()
  fake_ui_state.ui_state.params = fake_params


def place(index: int) -> Place:
  return Place(f"Place {index}", f"Street {index}, Karlsruhe", 49.0 + index / 1000, 8.4, "nominatim")


def finish_search(layout: NavigationLayout) -> None:
  thread = layout._search._thread
  if thread is not None:
    thread.join(timeout=2.0)
  layout._update_state()


def test_search_is_non_blocking_and_result_tap_sets_destination(gui, monkeypatch):
  release = threading.Event()
  started = threading.Event()

  def slow_search(query, near=None):
    started.set()
    release.wait(2.0)
    return [place(index) for index in range(MAX_RESULTS + 2)]

  layout = NavigationLayout(search_fn=slow_search)

  start = time.monotonic()
  assert layout._submit_search("Karlsruhe Hbf") is True
  elapsed = time.monotonic() - start

  assert elapsed < 0.5
  assert started.wait(1.0)
  assert layout._search.busy is True
  layout._update_state()
  assert layout._status_item.action_item.text == SEARCHING

  release.set()
  layout._search._thread.join(timeout=2.0)
  layout._update_state()
  assert not layout._search.busy

  visible = [row for row in layout._result_rows if row.is_visible]
  assert len(visible) == MAX_RESULTS
  assert visible[0].title == "Place 0"
  assert visible[0].action_item.value.startswith("Street 0, Karlsruhe")
  assert visible[0].action_item.value.endswith("· 0 m")

  calls = []

  def spy_set_destination(latitude, longitude, params):
    calls.append((latitude, longitude))
    return set_destination(latitude, longitude, params)

  monkeypatch.setattr(navigation, "set_destination", spy_set_destination)
  visible[0].callback()

  assert calls == [(place(0).latitude, place(0).longitude)]
  assert get_destination(fake_params) == {"latitude": place(0).latitude, "longitude": place(0).longitude}
  assert layout._latitude == f"{place(0).latitude:.6f}"
  assert layout._longitude == f"{place(0).longitude:.6f}"
  assert layout._latitude_item.action_item.value == f"{place(0).latitude:.6f}"
  assert layout._longitude_item.action_item.value == f"{place(0).longitude:.6f}"
  assert layout._status_item.action_item.text == DESTINATION_SET


def test_empty_and_error_paths_leave_destination_unchanged(gui):
  set_destination(1.0, 2.0, fake_params)

  empty = NavigationLayout(search_fn=lambda query, near=None: [])
  assert empty._submit_search("nothing here") is True
  finish_search(empty)
  assert empty._status_item.action_item.text == NO_RESULTS
  assert not any(row.is_visible for row in empty._result_rows)
  assert get_destination(fake_params) == {"latitude": 1.0, "longitude": 2.0}

  failed = NavigationLayout(search_fn=lambda query, near=None: SearchError("network"))
  assert failed._submit_search("offline place") is True
  finish_search(failed)
  assert failed._status_item.action_item.text == SEARCH_UNAVAILABLE
  assert not any(row.is_visible for row in failed._result_rows)
  assert get_destination(fake_params) == {"latitude": 1.0, "longitude": 2.0}


def test_short_queries_do_not_start_a_search(gui):
  layout = NavigationLayout(search_fn=lambda query, near=None: [place(0)])
  assert layout._submit_search("ab") is False
  assert layout._search.busy is False


def test_search_keyboard_is_prefilled_and_requires_three_characters(gui, monkeypatch):
  created = {}

  class FakeKeyboard:
    def __init__(self, **kwargs):
      created["kwargs"] = kwargs
      self.text = ""

    def set_title(self, title, sub_title=""):
      created["title"] = title

    def set_text(self, text):
      self.text = text

    def set_callback(self, callback):
      created["callback"] = callback

  monkeypatch.setattr(navigation, "Keyboard", FakeKeyboard)
  monkeypatch.setattr(navigation.gui_app, "push_widget", lambda widget: created.setdefault("widget", widget))

  layout = NavigationLayout(search_fn=lambda query, near=None: [place(0)])
  layout._last_query = "Karlsruhe Hbf"
  layout._open_search_keyboard()

  assert created["kwargs"]["min_text_size"] == 3
  assert created["widget"].text == "Karlsruhe Hbf"

  created["widget"].text = "Karlsruhe Hbf"
  created["callback"](DialogResult.CONFIRM)
  finish_search(layout)
  assert layout._last_query == "Karlsruhe Hbf"


def test_clear_removes_destination_results_and_rows(gui):
  layout = NavigationLayout(search_fn=lambda query, near=None: [place(0), place(1)])
  layout._submit_search("Karlsruhe")
  finish_search(layout)
  layout._select_result(0)
  layout._set_destination()
  assert get_destination(fake_params) is not None

  layout._clear_destination()

  assert get_destination(fake_params) is None
  assert layout._search.results == ()
  assert layout._shown_results == ()
  assert not any(row.is_visible for row in layout._result_rows)
  assert all(row.title == "" for row in layout._result_rows)
  assert layout._latitude == ""
  assert layout._longitude == ""
  assert layout._latitude_item.action_item.value == navigation.tr("not set")
  assert layout._longitude_item.action_item.value == navigation.tr("not set")


def test_latitude_longitude_fallback_writes_through_set_destination(gui):
  layout = NavigationLayout(search_fn=lambda query, near=None: [])
  layout._on_latitude("49.002")
  layout._on_longitude("8.4037")
  layout._set_destination()

  assert get_destination(fake_params) == {"latitude": 49.002, "longitude": 8.4037}
  assert layout._status_item.action_item.text == DESTINATION_SET
  assert not any(row.is_visible for row in layout._result_rows)


def test_route_turn_hints_toggle_defaults_on_and_persists(gui):
  layout = NavigationLayout(search_fn=lambda query, near=None: [])
  toggle = layout._route_turn_hints_toggle.action_item
  assert toggle.get_state() is True

  layout._on_route_turn_hints_toggled(False)
  assert fake_params.values[ROUTE_TURN_HINTS_PARAM] is False

  reopened = NavigationLayout(search_fn=lambda query, near=None: [])
  assert reopened._route_turn_hints_toggle.action_item.get_state() is False

  fake_params.values[ROUTE_TURN_HINTS_PARAM] = "1"
  reopened.show_event()
  assert reopened._route_turn_hints_toggle.action_item.get_state() is True

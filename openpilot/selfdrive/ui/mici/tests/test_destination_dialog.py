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
    self.valid = {}
    self.alive = {}
    self.recv_time = {}
    self.logMonoTime = {}

  def __getitem__(self, key):
    raise KeyError(key)


fake_params = FakeParams()
fake_sm = FakeSM()
fake_ui_state = types.ModuleType("openpilot.selfdrive.ui.ui_state")
fake_ui_state.ui_state = SimpleNamespace(params=fake_params, sm=fake_sm, is_metric=True,
                                         navigation_enabled=True, nav_destination_set=False)
sys.modules["openpilot.selfdrive.ui.ui_state"] = fake_ui_state

from openpilot.selfdrive.navigation.destination import get_destination, set_destination
from openpilot.selfdrive.navigation.destination_search import (
  DESTINATION_SET, MAX_RESULTS, SEARCH_UNAVAILABLE, SEARCHING,
)
from openpilot.selfdrive.navigation.geocode import Place, SearchError
from openpilot.selfdrive.ui.mici.onroad import destination_dialog
from openpilot.selfdrive.ui.mici.onroad.destination_dialog import NavDestinationDialog
from openpilot.system.ui.lib.application import gui_app


@pytest.fixture(scope="module")
def gui():
  gui_app.init_window("destination dialog test")
  yield gui_app
  gui_app.close()


@pytest.fixture(autouse=True)
def reset_destination(gui):
  fake_params.values.clear()
  fake_ui_state.ui_state.params = fake_params


def place(index: int) -> Place:
  return Place(f"Place {index}", f"Street {index}, Karlsruhe", 49.0 + index / 1000, 8.4, "nominatim")


def test_search_confirm_is_non_blocking_and_result_tap_sets_destination(gui, monkeypatch):
  release = threading.Event()
  started = threading.Event()

  def slow_search(query, near=None):
    started.set()
    release.wait(2.0)
    return [place(index) for index in range(MAX_RESULTS + 2)]

  dialog = NavDestinationDialog()
  dialog._search._search_fn = slow_search

  created = {}

  def fake_input(*args, **kwargs):
    created["kwargs"] = kwargs
    return SimpleNamespace(**kwargs)

  monkeypatch.setattr(destination_dialog, "BigInputDialog", fake_input)
  monkeypatch.setattr(destination_dialog.gui_app, "push_widget", lambda widget: None)
  dialog._edit_search()

  assert created["kwargs"]["minimum_length"] == 3
  confirm = created["kwargs"]["confirm_callback"]

  start = time.monotonic()
  confirm("Karlsruhe Hbf")
  elapsed = time.monotonic() - start

  assert elapsed < 0.5
  assert started.wait(1.0)
  assert dialog._search.busy is True
  dialog._update_state()
  assert dialog._status.value == SEARCHING

  release.set()
  dialog._search._thread.join(timeout=2.0)
  dialog._update_state()

  visible = [button for button in dialog._result_buttons if button.is_visible]
  assert len(visible) == MAX_RESULTS
  assert visible[0].text == "Place 0"
  assert visible[0].value.startswith("Street 0, Karlsruhe")

  calls = []

  def spy_set_destination(latitude, longitude, params):
    calls.append((latitude, longitude))
    return {"latitude": latitude, "longitude": longitude}

  monkeypatch.setattr(destination_dialog, "set_destination", spy_set_destination)
  dialog._select_result(0)

  assert calls == [(place(0).latitude, place(0).longitude)]
  assert not hasattr(dialog, "_latitude_button")
  assert not hasattr(dialog, "_longitude_button")
  assert not hasattr(dialog, "_set_button")
  assert dialog._status.value == DESTINATION_SET


def test_search_error_leaves_nav_destination_unchanged(gui):
  set_destination(1.0, 2.0, fake_params)
  dialog = NavDestinationDialog()
  dialog._search._search_fn = lambda query, near=None: SearchError("network")

  dialog._on_search("offline place")
  if dialog._search._thread is not None:
    dialog._search._thread.join(timeout=2.0)
  dialog._update_state()

  assert dialog._status.value == SEARCH_UNAVAILABLE
  assert not any(button.is_visible for button in dialog._result_buttons)
  assert get_destination(fake_params) == {"latitude": 1.0, "longitude": 2.0}

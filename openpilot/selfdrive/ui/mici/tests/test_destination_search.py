import threading

from openpilot.selfdrive.navigation.destination import clear_destination, get_destination, set_destination
from openpilot.selfdrive.navigation.geocode import Place, SearchError
from openpilot.selfdrive.navigation.destination_search import (
  DESTINATION_SET, MAX_RESULTS, NO_RESULTS, SEARCH_UNAVAILABLE, SEARCHING, DestinationSearch, result_value,
)


class FakeParams:
  def __init__(self):
    self.values = {}

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


def place(index: int) -> Place:
  return Place(f"Place {index}", f"Street {index}, Karlsruhe", 49.0 + index / 1000, 8.4, "nominatim")


def test_search_runs_off_the_calling_thread_and_keeps_five_results():
  release = threading.Event()
  started = threading.Event()

  def slow_search(query, near=None):
    started.set()
    release.wait(1.0)
    return [place(index) for index in range(7)]

  controller = DestinationSearch(slow_search)
  assert controller.start("Karlsruhe", near=(49.0, 8.4)) is True
  assert started.wait(1.0)
  assert controller.busy is True
  assert controller.message == SEARCHING
  assert controller.results == ()

  release.set()
  controller._thread.join(timeout=1.0)
  controller.update()

  assert controller.busy is False
  assert len(controller.results) == MAX_RESULTS
  assert controller.message is None


def test_selecting_a_result_calls_set_destination_with_that_result():
  controller = DestinationSearch(lambda query, near=None: [place(1), place(2)])
  controller.start("Karlsruhe")
  controller._thread.join(timeout=1.0)
  controller.update()

  params = FakeParams()
  calls = []

  def setter(latitude, longitude):
    calls.append((latitude, longitude))
    return set_destination(latitude, longitude, params)

  destination = controller.select(1, setter)

  assert calls == [(49.002, 8.4)]
  assert destination == {"latitude": 49.002, "longitude": 8.4}
  assert get_destination(params) == destination
  assert controller.message == DESTINATION_SET
  assert len(controller.results) == 2  # results stay until the destination is cleared


def test_empty_and_failed_searches_leave_the_destination_unchanged():
  params = FakeParams()
  set_destination(1.0, 2.0, params)

  empty = DestinationSearch(lambda query, near=None: [])
  empty.start("nothing here")
  empty._thread.join(timeout=1.0)
  empty.update()
  assert empty.message == NO_RESULTS
  assert empty.results == ()
  assert get_destination(params) == {"latitude": 1.0, "longitude": 2.0}

  failed = DestinationSearch(lambda query, near=None: SearchError("network"))
  failed.start("offline place")
  failed._thread.join(timeout=1.0)
  failed.update()
  assert failed.message == SEARCH_UNAVAILABLE
  assert failed.results == ()
  assert get_destination(params) == {"latitude": 1.0, "longitude": 2.0}


def test_error_returned_by_a_raising_search_fn_is_contained():
  def broken(query, near=None):
    raise RuntimeError("https://example.test/?access_token=secret")

  controller = DestinationSearch(broken)
  controller.start("somewhere")
  controller._thread.join(timeout=1.0)
  controller.update()

  assert controller.message == SEARCH_UNAVAILABLE
  assert controller.results == ()


def test_short_queries_do_not_start_a_search():
  controller = DestinationSearch(lambda query, near=None: [place(0)])
  assert controller.start("ab") is False
  assert controller.busy is False


def test_a_search_submitted_while_busy_runs_after_the_current_one():
  first_started = threading.Event()
  second_started = threading.Event()
  release_first = threading.Event()
  release_second = threading.Event()

  def search_fn(query, near=None):
    if query == "first":
      first_started.set()
      release_first.wait(1.0)
      return [Place("First result", "First, Karlsruhe", 49.0, 8.4, "nominatim")]
    second_started.set()
    release_second.wait(1.0)
    return [Place("Second result", "Second, Karlsruhe", 49.0, 8.4, "nominatim")]

  controller = DestinationSearch(search_fn)
  assert controller.start("first") is True
  assert first_started.wait(1.0)

  assert controller.start("second") is True
  assert controller.message == SEARCHING
  release_first.set()
  controller._thread.join(timeout=1.0)
  controller.update()

  assert second_started.wait(1.0)
  assert controller.results == ()
  release_second.set()
  controller._thread.join(timeout=1.0)
  controller.update()
  assert [result.name for result in controller.results] == ["Second result"]


def test_clear_removes_results_and_ignores_an_in_flight_search():
  release = threading.Event()

  def slow_search(query, near=None):
    release.wait(1.0)
    return [place(0)]

  controller = DestinationSearch(slow_search)
  controller.start("Karlsruhe")
  thread = controller._thread
  controller.clear()
  release.set()
  thread.join(timeout=1.0)
  controller.update()

  assert controller.results == ()
  assert controller.message is None


def test_result_value_has_a_short_address_and_distance():
  value = result_value(place(0), near=(49.0, 8.4))
  assert value == "Street 0, Karlsruhe · 0 m"


def test_clearing_the_destination_clears_results():
  params = FakeParams()
  set_destination(49.0, 8.4, params)
  controller = DestinationSearch(lambda query, near=None: [place(0)])
  controller.start("Karlsruhe")
  controller._thread.join(timeout=1.0)
  controller.update()
  assert len(controller.results) == 1

  clear_destination(params)
  controller.clear()

  assert get_destination(params) is None
  assert controller.results == ()

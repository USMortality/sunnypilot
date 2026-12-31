"""Non-blocking place search state for the destination dialog.

The dialog owns the widgets; this controller owns the background search, the last five results and the transient
status text.  It deliberately has no raylib imports so the search/selection behaviour can be tested without a display.
"""
from __future__ import annotations

import threading
from collections.abc import Callable

from openpilot.selfdrive.navigation.geocode import Place, SearchError, distance_meters, search

MAX_RESULTS = 5
SEARCHING = "searching..."
NO_RESULTS = "no results"
SEARCH_UNAVAILABLE = "search unavailable (offline / service error)"
DESTINATION_SET = "destination set — requesting route"
ADDRESS_LIMIT = 48


def format_distance(meters: float, metric: bool = True) -> str:
  if metric:
    return f"{meters / 1000:.1f} km" if meters >= 1000 else f"{round(meters / 10) * 10} m"
  if meters >= 1609.344:
    return f"{meters / 1609.344:.1f} mi"
  return f"{round(meters / 1.609344 / 50) * 50} ft"


def _shorten(address: str) -> str:
  address = " ".join(address.split())
  return address if len(address) <= ADDRESS_LIMIT else address[:ADDRESS_LIMIT - 1].rstrip() + "…"


def result_value(place: Place, near: tuple[float, float] | None, metric: bool = True) -> str:
  """Short address plus distance from the car, e.g. ``Bahnhofplatz, Karlsruhe · 3.2 km``."""
  address = _shorten(place.address)
  if near is None:
    return address or place.source
  distance = format_distance(distance_meters(place.latitude, place.longitude, near[0], near[1]), metric)
  return f"{address} · {distance}" if address else distance


class DestinationSearch:
  """Run one search off the render thread and keep only the last five places."""

  def __init__(self, search_fn: Callable[..., list[Place] | SearchError] = search):
    self._search_fn = search_fn
    self._lock = threading.Lock()
    self._thread: threading.Thread | None = None
    self._pending: list[Place] | SearchError | None = None
    self._queued: tuple[str, tuple[float, float] | None] | None = None
    self._generation = 0
    self._results: tuple[Place, ...] = ()
    self._message: str | None = None
    self._query = ""
    self._near: tuple[float, float] | None = None

  @property
  def results(self) -> tuple[Place, ...]:
    return self._results

  @property
  def message(self) -> str | None:
    return self._message

  @property
  def query(self) -> str:
    return self._query

  @property
  def near(self) -> tuple[float, float] | None:
    return self._near

  @property
  def busy(self) -> bool:
    return self._thread is not None and self._thread.is_alive()

  def start(self, query: str, near: tuple[float, float] | None = None) -> bool:
    query = query.strip()
    if len(query) < 3:
      return False
    if self.busy:
      # Keep the latest submitted query; the running search's result is discarded when it finishes.
      self._queued = (query, near)
      self._query = query
      self._near = near
      self._message = SEARCHING
      self._generation += 1
      return True
    self._begin(query, near)
    return True

  def _begin(self, query: str, near: tuple[float, float] | None) -> None:
    self._generation += 1
    self._query = query
    self._near = near
    self._results = ()
    self._message = SEARCHING
    self._pending = None
    self._thread = threading.Thread(target=self._run, args=(query, near, self._generation), daemon=True)
    self._thread.start()

  def _run(self, query: str, near: tuple[float, float] | None, generation: int) -> None:
    try:
      result = self._search_fn(query, near=near)
    except Exception:  # the controller is another UI safety boundary
      result = SearchError("network", SEARCH_UNAVAILABLE)
    with self._lock:
      if generation == self._generation:
        self._pending = result

  def update(self) -> None:
    thread = self._thread
    if thread is None or thread.is_alive():
      return
    self._thread = None
    if self._queued is not None:
      query, near = self._queued
      self._queued = None
      self._begin(query, near)
      return
    with self._lock:
      result, self._pending = self._pending, None
    if isinstance(result, SearchError):
      self._results = ()
      self._message = SEARCH_UNAVAILABLE
    elif not result:
      self._results = ()
      self._message = NO_RESULTS
    else:
      self._results = tuple(result[:MAX_RESULTS])
      self._message = None

  def select(self, index: int, set_destination: Callable[[float, float], dict | None]) -> dict | None:
    if not 0 <= index < len(self._results):
      return None
    place = self._results[index]
    destination = set_destination(place.latitude, place.longitude)
    self._message = DESTINATION_SET
    return destination

  def dismiss_message(self) -> None:
    if self._message == DESTINATION_SET:
      self._message = None

  def clear(self) -> None:
    self._generation += 1
    self._thread = None
    self._pending = None
    self._queued = None
    self._results = ()
    self._message = None

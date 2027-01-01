"""On-device place search for the destination dialog.

Searches run only when the driver submits a query. Mapbox is used when ``MAPBOX_GEOCODING_TOKEN`` is set; otherwise
Nominatim (OpenStreetMap) is used with its usage policy: one request per second, a generic User-Agent and an in-memory
query cache. The comma ``/v1/nav`` proxy is intentionally not used here: it is only known to handle directions and
cannot be verified without a device token.
"""
from __future__ import annotations

import math
import os
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass

import requests

from openpilot.selfdrive.navigation.destination import InvalidDestination, validate_coordinates
from openpilot.selfdrive.navigation.helpers import latest_gps_source

NOMINATIM_URL = "https://nominatim.openstreetmap.org/search"
MAPBOX_URL = "https://api.mapbox.com/search/geocode/v6/forward"
USER_AGENT = "sunnypilot-nav/1.0"
SEARCH_UNAVAILABLE = "search unavailable (offline / service error)"

NOMINATIM_MIN_INTERVAL = 1.0  # seconds
CACHE_MAX_QUERIES = 16
NEAR_LIMIT_M = 50_000
EARTH_RADIUS_M = 6_371_000.0
VIEWBOX_DEGREES = 0.5  # roughly 55 km around the car; a bias, never a restriction


@dataclass(frozen=True)
class Place:
  name: str
  address: str
  latitude: float
  longitude: float
  source: str


class SearchError(Exception):
  """A typed, user-safe search failure.  It is returned, never raised to the UI."""

  def __init__(self, kind: str, message: str = SEARCH_UNAVAILABLE):
    super().__init__(message)
    self.kind = kind
    self.message = message


class _FetchFailure(Exception):
  def __init__(self, kind: str):
    super().__init__(kind)
    self.kind = kind


_cache: OrderedDict[tuple, tuple[Place, ...]] = OrderedDict()
_cache_lock = threading.Lock()

_nominatim_lock = threading.Lock()
_last_nominatim_call = 0.0

# Patched by tests to avoid real network I/O, sleeping and clock access.
_http_get = None
_monotonic = time.monotonic
_sleep = time.sleep


def _default_http_get(url: str, params: dict, headers: dict, timeout: float):
  # Never include the request URL or params in an exception we keep: Mapbox's token travels in the query string.
  try:
    response = requests.get(url, params=params, headers=headers, timeout=timeout)
    response.raise_for_status()
    return response.json()
  except requests.exceptions.Timeout:
    raise _FetchFailure("timeout") from None
  except requests.exceptions.HTTPError:
    raise _FetchFailure("http") from None
  except requests.exceptions.RequestException:
    raise _FetchFailure("network") from None
  except (TypeError, ValueError):
    raise _FetchFailure("parse") from None


def _fetch(url: str, params: dict, headers: dict, timeout: float):
  return (_http_get or _default_http_get)(url, params=params, headers=headers, timeout=timeout)


def _classify(exc: Exception) -> str:
  if isinstance(exc, _FetchFailure):
    return exc.kind
  if isinstance(exc, requests.exceptions.Timeout | TimeoutError):
    return "timeout"
  if isinstance(exc, requests.exceptions.HTTPError):
    return "http"
  if isinstance(exc, requests.exceptions.RequestException):
    return "network"
  if isinstance(exc, KeyError | TypeError | ValueError | IndexError):
    return "parse"
  return "network"


def _valid_near(near: tuple[float, float] | None) -> tuple[float, float] | None:
  if near is None:
    return None
  try:
    return validate_coordinates(near[0], near[1])
  except (InvalidDestination, IndexError, TypeError):
    return None


def _cache_key(query: str, near: tuple[float, float] | None, limit: int) -> tuple:
  rounded = None if near is None else (round(near[0], 3), round(near[1], 3))
  return query.casefold(), rounded, limit


def _cache_get(key: tuple) -> tuple[Place, ...] | None:
  with _cache_lock:
    value = _cache.get(key)
    if value is not None:
      _cache.move_to_end(key)
    return value


def _cache_put(key: tuple, places: tuple[Place, ...]) -> None:
  with _cache_lock:
    _cache[key] = places
    _cache.move_to_end(key)
    while len(_cache) > CACHE_MAX_QUERIES:
      _cache.popitem(last=False)


def _coordinate_query(query: str) -> tuple[float, float] | None:
  parts = query.split(",")
  if len(parts) != 2:
    return None
  try:
    latitude, longitude = float(parts[0]), float(parts[1])
  except ValueError:
    return None
  try:
    return validate_coordinates(latitude, longitude)
  except InvalidDestination:
    return None


def _wait_for_nominatim() -> None:
  global _last_nominatim_call
  with _nominatim_lock:
    wait = NOMINATIM_MIN_INTERVAL - (_monotonic() - _last_nominatim_call)
    if wait > 0:
      _sleep(wait)
    _last_nominatim_call = _monotonic()


def _nominatim_get(params: dict, timeout: float):
  _wait_for_nominatim()
  return _fetch(NOMINATIM_URL, params=params, headers={"User-Agent": USER_AGENT, "Accept": "application/json"},
                timeout=timeout)


def _short_address(address: str) -> str:
  parts = [part.strip() for part in address.split(",") if part.strip()]
  return ", ".join(parts[:2])


def _place_from_nominatim(item: dict) -> Place | None:
  display = str(item.get("display_name") or "")
  name = str(item.get("name") or display.split(",")[0].strip())
  address = display
  if name and address.casefold().startswith(name.casefold()):
    address = address[len(name):].lstrip(", ").strip()
  if not name:
    name = _short_address(address)
  return Place(
    name=name,
    address=_short_address(address),
    latitude=float(item["lat"]),
    longitude=float(item["lon"]),
    source="nominatim",
  )


def _place_from_mapbox(feature: dict) -> Place | None:
  properties = feature.get("properties") or {}
  coordinates = (feature.get("geometry") or {}).get("coordinates") or []
  longitude, latitude = coordinates[0], coordinates[1]
  name = str(properties.get("name") or properties.get("feature_name") or "")
  address = str(properties.get("full_address") or properties.get("place_formatted") or properties.get("address") or "")
  if not name:
    name = _short_address(address)
  elif address.casefold().startswith(name.casefold()):
    address = address[len(name):].lstrip(", ").strip()
  return Place(
    name=name,
    address=_short_address(address),
    latitude=float(latitude),
    longitude=float(longitude),
    source="mapbox",
  )


def _search_nominatim(query: str, near: tuple[float, float] | None, limit: int, timeout: float) -> list[Place]:
  params = {"format": "jsonv2", "q": query, "limit": limit}
  if near is not None:
    latitude, longitude = near
    params["viewbox"] = f"{longitude - VIEWBOX_DEGREES},{latitude + VIEWBOX_DEGREES},{longitude + VIEWBOX_DEGREES},{latitude - VIEWBOX_DEGREES}"
    # No bounded=1: the viewbox only biases results toward the car.
  payload = _nominatim_get(params, timeout)
  if not isinstance(payload, list):
    raise ValueError("unexpected Nominatim response")
  places = []
  for item in payload:
    if not isinstance(item, dict):
      continue
    try:
      place = _place_from_nominatim(item)
    except (KeyError, TypeError, ValueError, IndexError):
      continue
    if place is not None:
      places.append(place)
  return places


def _search_mapbox(query: str, near: tuple[float, float] | None, limit: int, timeout: float) -> list[Place]:
  params = {"q": query, "access_token": os.environ["MAPBOX_GEOCODING_TOKEN"], "limit": limit}
  if near is not None:
    params["proximity"] = f"{near[1]},{near[0]}"
  payload = _fetch(MAPBOX_URL, params=params, headers={"Accept": "application/json"}, timeout=timeout)
  if not isinstance(payload, dict) or not isinstance(payload.get("features"), list):
    raise ValueError("unexpected Mapbox response")
  places = []
  for feature in payload["features"]:
    if not isinstance(feature, dict):
      continue
    try:
      place = _place_from_mapbox(feature)
    except (KeyError, TypeError, ValueError, IndexError):
      continue
    if place is not None:
      places.append(place)
  return places


def distance_meters(latitude_a: float, longitude_a: float, latitude_b: float, longitude_b: float) -> float:
  """Great-circle distance in metres."""
  lat_a, lon_a, lat_b, lon_b = map(math.radians, (latitude_a, longitude_a, latitude_b, longitude_b))
  dlat, dlon = lat_b - lat_a, lon_b - lon_a
  h = math.sin(dlat / 2) ** 2 + math.cos(lat_a) * math.cos(lat_b) * math.sin(dlon / 2) ** 2
  return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(h)))


def _validated(places: list[Place]) -> list[Place]:
  valid = []
  for place in places:
    try:
      latitude, longitude = validate_coordinates(place.latitude, place.longitude)
    except InvalidDestination:
      continue
    valid.append(Place(place.name, place.address, latitude, longitude, place.source))
  return valid


def _near_first(places: list[Place], near: tuple[float, float]) -> list[Place]:
  # sorted() is stable, so the provider's ranking survives inside each group.
  return sorted(places, key=lambda place: distance_meters(place.latitude, place.longitude, near[0], near[1]) > NEAR_LIMIT_M)


def search(query: str, near: tuple[float, float] | None = None, limit: int = 5,
           timeout: float = 8.0) -> list[Place] | SearchError:
  """Search for a place, returning a list of places or a typed :class:`SearchError`.

  The error is returned rather than raised so no background worker can take the UI down.  The query is only used
  locally and sent to the selected provider; nothing is persisted outside the in-memory cache.
  """
  query = query.strip()
  if not query or limit <= 0:
    return []

  coordinates = _coordinate_query(query)
  if coordinates is not None:
    latitude, longitude = coordinates
    return [Place(f"{latitude:.6f}, {longitude:.6f}", "coordinates", latitude, longitude, "coordinates")]

  near = _valid_near(near)
  key = _cache_key(query, near, limit)
  cached = _cache_get(key)
  if cached is not None:
    return list(cached)

  try:
    if os.environ.get("MAPBOX_GEOCODING_TOKEN"):
      places = _search_mapbox(query, near, limit, timeout)
    else:
      places = _search_nominatim(query, near, limit, timeout)
  except Exception as exc:  # this is the UI safety boundary
    return SearchError(_classify(exc))

  places = _validated(places)
  if near is not None:
    places = _near_first(places, near)
  places = places[:limit]
  _cache_put(key, tuple(places))
  return places


def current_position(sm) -> tuple[float, float] | None:
  """A fresh (< 2 s) cached GPS position from the same sources the planner uses, or None."""
  try:
    source = latest_gps_source(sm)
    if source is None:
      return None
    gps = sm[source]
    return validate_coordinates(gps.latitude, gps.longitude)
  except (AttributeError, KeyError, TypeError, InvalidDestination):
    return None

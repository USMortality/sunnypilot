import time
from types import SimpleNamespace

import pytest
import requests

from openpilot.selfdrive.navigation import geocode


NOMINATIM_PAYLOAD = [{
  "display_name": "Karlsruhe Hbf, Bahnhofplatz, 76137, Karlsruhe, Germany",
  "name": "Karlsruhe Hbf",
  "lat": "49.0020",
  "lon": "8.4037",
}]


MAPBOX_PAYLOAD = {"features": [{
  "geometry": {"coordinates": [8.4037, 49.0020]},
  "properties": {
    "name": "Karlsruhe Hbf",
    "full_address": "Karlsruhe Hbf, Bahnhofplatz, 76137 Karlsruhe, Germany",
  },
}]}


@pytest.fixture(autouse=True)
def reset_search_state(monkeypatch):
  monkeypatch.delenv("MAPBOX_GEOCODING_TOKEN", raising=False)
  monkeypatch.setattr(geocode, "_http_get", None)
  geocode._cache.clear()
  geocode._last_nominatim_call = 0.0
  yield


def nomatim_calls(monkeypatch, payload=NOMINATIM_PAYLOAD):
  calls = []

  def fake(url, params=None, headers=None, timeout=None):
    calls.append({"url": url, "params": params, "headers": headers, "timeout": timeout})
    return payload

  monkeypatch.setattr(geocode, "_http_get", fake)
  return calls


def test_nominatim_parsing_and_usage_policy(monkeypatch):
  calls = nomatim_calls(monkeypatch)
  places = geocode.search("Karlsruhe Hbf", near=(49.0, 8.4))

  assert len(places) == 1
  place = places[0]
  assert place.name == "Karlsruhe Hbf"
  assert place.address.startswith("Bahnhofplatz")
  assert (place.latitude, place.longitude) == (49.002, 8.4037)
  assert place.source == "nominatim"

  call = calls[0]
  assert call["url"] == geocode.NOMINATIM_URL
  assert call["params"]["format"] == "jsonv2"
  assert call["params"]["limit"] == 5
  assert call["headers"]["User-Agent"] == "sunnypilot-nav/1.0"
  assert call["params"]["viewbox"] == "7.9,49.5,8.9,48.5"
  assert "bounded" not in call["params"]


def test_nominatim_without_a_fix_has_no_viewbox(monkeypatch):
  calls = nomatim_calls(monkeypatch)
  geocode.search("Karlsruhe Hbf")
  assert "viewbox" not in calls[0]["params"]


def test_route_token_does_not_change_place_search_provider(monkeypatch):
  monkeypatch.setenv("MAPBOX_TOKEN", "route-token")
  calls = nomatim_calls(monkeypatch)

  places = geocode.search("Kora Lluna")

  assert places[0].source == "nominatim"
  assert calls[0]["url"] == geocode.NOMINATIM_URL


def test_mapbox_provider_uses_v6_forward_with_proximity(monkeypatch):
  monkeypatch.setenv("MAPBOX_GEOCODING_TOKEN", "secret-token")
  calls = []

  def fake(url, params=None, headers=None, timeout=None):
    calls.append({"url": url, "params": params, "headers": headers, "timeout": timeout})
    return MAPBOX_PAYLOAD

  monkeypatch.setattr(geocode, "_http_get", fake)
  places = geocode.search("Karlsruhe Hbf", near=(49.0, 8.4), limit=3, timeout=2.5)

  assert len(places) == 1
  assert places[0].source == "mapbox"
  assert places[0].name == "Karlsruhe Hbf"
  call = calls[0]
  assert call["url"] == "https://api.mapbox.com/search/geocode/v6/forward"
  assert call["params"]["access_token"] == "secret-token"
  assert call["params"]["proximity"] == "8.4,49.0"
  assert call["params"]["limit"] == 3
  assert call["timeout"] == 2.5


def test_invalid_coordinates_are_dropped(monkeypatch):
  payload = [
    {"display_name": "bad latitude", "lat": "91", "lon": "8.4"},
    {"display_name": "bad longitude", "lat": "49", "lon": "181"},
    {"display_name": "not a number", "lat": "north", "lon": "8.4"},
    {"display_name": "Good Place, Karlsruhe", "lat": "49.0", "lon": "8.4"},
  ]
  nomatim_calls(monkeypatch, payload)
  places = geocode.search("good place")
  assert [place.name for place in places] == ["Good Place"]


def test_results_within_50_km_come_first_without_reordering_each_group(monkeypatch):
  payload = [
    {"display_name": "Far Away, Berlin", "lat": "52.52", "lon": "13.405"},
    {"display_name": "Near A, Karlsruhe", "lat": "49.01", "lon": "8.41"},
    {"display_name": "Near B, Karlsruhe", "lat": "49.02", "lon": "8.42"},
  ]
  nomatim_calls(monkeypatch, payload)
  places = geocode.search("places", near=(49.0, 8.4))
  assert [place.name for place in places] == ["Near A", "Near B", "Far Away"]


@pytest.mark.parametrize(("exc", "kind"), [
  (requests.exceptions.Timeout("https://example.test/?access_token=secret-token"), "timeout"),
  (requests.exceptions.ConnectionError("https://example.test/?access_token=secret-token"), "network"),
  (requests.exceptions.HTTPError("https://example.test/?access_token=secret-token"), "http"),
  (ValueError("not json for https://example.test/?access_token=secret-token"), "parse"),
])
def test_failures_return_a_typed_error_without_urls_or_tokens(monkeypatch, exc, kind):
  def fake(*args, **kwargs):
    raise exc

  monkeypatch.setattr(geocode, "_http_get", fake)
  result = geocode.search("somewhere")

  assert isinstance(result, geocode.SearchError)
  assert result.kind == kind
  text = str(result)
  assert text == geocode.SEARCH_UNAVAILABLE
  assert "secret-token" not in text
  assert "https://" not in text


def test_malformed_payload_is_a_parse_error(monkeypatch):
  nomatim_calls(monkeypatch, payload={"error": "not a list"})
  result = geocode.search("somewhere")
  assert isinstance(result, geocode.SearchError)
  assert result.kind == "parse"


def test_mapbox_token_never_leaks_into_error_text(monkeypatch):
  monkeypatch.setenv("MAPBOX_GEOCODING_TOKEN", "mapbox-secret-token")

  def fake(*args, **kwargs):
    raise requests.exceptions.HTTPError(
      "https://api.mapbox.com/search/geocode/v6/forward?access_token=mapbox-secret-token")

  monkeypatch.setattr(geocode, "_http_get", fake)
  result = geocode.search("somewhere")
  assert isinstance(result, geocode.SearchError)
  assert result.kind == "http"
  assert "mapbox-secret-token" not in str(result)
  assert "https://" not in str(result)


def test_nominatim_rate_limit_and_recent_query_cache(monkeypatch):
  clock = [100.0]
  sleeps = []
  calls = nomatim_calls(monkeypatch)
  monkeypatch.setattr(geocode, "_monotonic", lambda: clock[0])
  monkeypatch.setattr(geocode, "_sleep", lambda seconds: (clock.__setitem__(0, clock[0] + seconds), sleeps.append(seconds)))

  geocode.search("first query")
  geocode.search("second query")
  geocode.search("second query")

  assert len(calls) == 2
  assert sleeps == [1.0]


def test_coordinate_query_skips_the_network(monkeypatch):
  def fail(*args, **kwargs):
    raise AssertionError("coordinate queries must not fetch")

  monkeypatch.setattr(geocode, "_http_get", fail)
  places = geocode.search("37.775, -122.420")

  assert len(places) == 1
  assert (places[0].latitude, places[0].longitude) == (37.775, -122.42)
  assert places[0].source == "coordinates"


class FakeSubMaster:
  def __init__(self, recv_time, latitude=49.0, longitude=8.4):
    self.valid = {"gpsLocation": True, "gpsLocationExternal": False}
    self.recv_time = {"gpsLocation": recv_time, "gpsLocationExternal": 0.0}
    self.logMonoTime = {"gpsLocation": 1, "gpsLocationExternal": 0}
    self._gps = SimpleNamespace(hasFix=True, latitude=latitude, longitude=longitude)

  def __getitem__(self, key):
    assert key == "gpsLocation"
    return self._gps


def test_location_bias_requires_a_fresh_fix():
  fresh = FakeSubMaster(time.monotonic() - 1.0)
  stale = FakeSubMaster(time.monotonic() - 3.0)
  invalid = FakeSubMaster(time.monotonic() - 1.0, latitude=91.0)

  assert geocode.current_position(fresh) == (49.0, 8.4)
  assert geocode.current_position(stale) is None
  assert geocode.current_position(invalid) is None

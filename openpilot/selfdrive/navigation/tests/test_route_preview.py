import json

import numpy as np

from openpilot.selfdrive.navigation.route_preview import (
  HTML_PAGE, V21_FIXTURE_PATH, build_preview_payload, load_fixture, route_for_request,
)
from openpilot.selfdrive.navigation.route_profile import OsmLiveLimit


def test_payload_serializes_all_three_layers():
  fixture = load_fixture()
  route = np.asarray(fixture["coordinates"])
  payload = build_preview_payload(route, fixture["mapbox_annotation"], 80, 45, "map_data_only", 0.0, 0.0,
                                  OsmLiveLimit(current_ms=11.0, current_valid=True), fixture["start"], fixture["end"])
  assert payload["ok"]
  values = payload["layers"]["A_posted"]["values_ms"]
  assert len(values) == len(payload["distances_m"])
  assert payload["layers"]["A_posted"]["source"] == "mapbox"
  assert payload["layers"]["B_resolver"]["available"]
  assert len(payload["layers"]["B_resolver"]["values_ms"]) == len(payload["distances_m"])
  assert len(payload["layers"]["C_desired"]["values_ms"]) == len(payload["distances_m"])
  assert len(payload["layers"]["D_effective"]["values_ms"]) == len(payload["distances_m"])
  resolver = payload["layers"]["B_resolver"]["values_ms"]
  curve = payload["layers"]["C_desired"]["values_ms"]
  effective = payload["layers"]["D_effective"]["values_ms"]
  for b, c, d in zip(resolver, curve, effective, strict=True):
    assert d <= c + 1e-9
    if b is None:
      assert np.isclose(d, c)
    else:
      assert d <= b + 1e-9
  assert payload["osm"]["source"] == "osm"
  assert len(payload["osm"]["points"]) == 1
  assert any("Layer B is approximate" in assumption for assumption in payload["assumptions"])
  json.dumps(payload, allow_nan=False)  # no NaN/infinity may reach the page


def test_mapbox_attribution_and_gaps():
  fixture = load_fixture()
  route = np.asarray(fixture["coordinates"])
  payload = build_preview_payload(route, fixture["mapbox_annotation"], 80, 45, "map_data_only", 0.0, 0.0)
  posted = payload["layers"]["A_posted"]
  assert posted["source"] == "mapbox"
  assert posted["available"]
  assert posted["complete"] is False
  assert posted["gaps"]
  assert payload["layers"]["A_posted"]["values_ms"][-1] is None


def test_preview_offset_assumption_uses_kmh():
  fixture = load_fixture()
  payload = build_preview_payload(np.asarray(fixture["coordinates"]), fixture["mapbox_annotation"], 80, 45,
                                  "map_data_only", 0.0, 5.0)
  assert any("fixed offset=18 km/h" in assumption for assumption in payload["assumptions"])


def test_missing_annotation_marks_a_and_b_unavailable():
  fixture = load_fixture()
  route = np.asarray(fixture["coordinates"])
  payload = build_preview_payload(route, None, 80, 45, "map_data_only", 0.0, 0.0)
  assert payload["ok"]
  assert payload["layers"]["A_posted"]["available"] is False
  assert payload["layers"]["B_resolver"]["available"] is False
  assert "No Mapbox maxspeed annotation" in payload["layers"]["B_resolver"]["reason"]
  assert payload["layers"]["C_desired"]["available"] is True


def test_car_state_only_policy_marks_b_unavailable():
  fixture = load_fixture()
  route = np.asarray(fixture["coordinates"])
  payload = build_preview_payload(route, fixture["mapbox_annotation"], 80, 45, "car_state_only", 0.0, 0.0)
  assert payload["layers"]["B_resolver"]["available"] is False
  assert "policy" in payload["layers"]["B_resolver"]["reason"]


def test_fixture_request_does_not_read_credentials(monkeypatch):
  fixture = load_fixture()
  monkeypatch.setenv("MAPBOX_TOKEN", "super-secret-mapbox-token")
  payload = route_for_request(fixture["start"], fixture["end"], 80, 45, "map_data_only", 0.0, 0.0)
  serialized = json.dumps(payload, allow_nan=False)
  assert payload["ok"]
  assert "super-secret-mapbox-token" not in serialized
  assert "Stored fixture" in payload["status"]
  assert "backend only" in payload["credentials"]


def test_v21_fixture_uses_filtered_osm_limit_without_fabricating_route_wide_mapbox():
  fixture = load_fixture(V21_FIXTURE_PATH)
  payload = route_for_request(fixture["start"], fixture["end"], 100, 45, "map_data_only", 0.0, 0.0)
  assert payload["ok"]
  assert "V-21 filtered short-limit with exit curve" in payload["status"]
  assert np.isclose(payload["route"]["length_m"], 2400.0, atol=1.0)
  assert payload["layers"]["A_posted"]["available"] is False
  assert payload["layers"]["B_resolver"]["available"] is False
  assert payload["osm"]["points"] == [{"distance_m": 0.0, "speed_ms": 27.778, "label": "OSM current"}]
  desired = np.asarray(payload["layers"]["C_desired"]["values_ms"])
  effective = np.asarray(payload["layers"]["D_effective"]["values_ms"])
  min_speed_index = int(np.argmin(desired))
  assert np.min(desired) * 3.6 < 50.0  # curved motorway-link ramp produces an early curve speed
  assert payload["distances_m"][min_speed_index] > 900.0  # the deepest curve follows the filtered short-limit way
  assert np.allclose(effective, desired)  # B is unavailable, so D follows C


def test_custom_coordinates_without_credentials_report_status(monkeypatch):
  monkeypatch.setattr("openpilot.selfdrive.navigation.route_preview._route_credentials", lambda: (None, None, "none"))
  payload = route_for_request({"latitude": 1.0, "longitude": 2.0}, {"latitude": 3.0, "longitude": 4.0},
                              80, 45, "map_data_only", 0.0, 0.0)
  assert payload["ok"] is False
  assert "No route service credentials" in payload["status"]
  assert "token" not in json.dumps(payload).lower()


def test_html_exposes_layers_and_no_credentials():
  assert "A posted limits" in HTML_PAGE
  assert "B resolver projection" in HTML_PAGE
  assert "C curve target + manual cap" in HTML_PAGE
  assert "D combined target" in HTML_PAGE
  assert 'id="offset_kph"' in HTML_PAGE
  assert "tile.openstreetmap.org" in HTML_PAGE
  assert "maxValueKph" in HTML_PAGE
  assert "Number.isFinite(values[i])" in HTML_PAGE
  assert "km/h" in HTML_PAGE
  assert 'id="chart_from"' in HTML_PAGE
  assert 'id="chart_to"' in HTML_PAGE
  assert 'id="chart_reset"' in HTML_PAGE
  assert 'id="chart_hover"' in HTML_PAGE
  assert "canvas.addEventListener('mousemove'" in HTML_PAGE
  assert 'value="39.4918244"' in HTML_PAGE
  assert 'value="-0.347615"' in HTML_PAGE
  assert "No credentials are sent to this page" in HTML_PAGE
  assert "access_token" not in HTML_PAGE
  assert "MAPBOX_TOKEN" not in HTML_PAGE

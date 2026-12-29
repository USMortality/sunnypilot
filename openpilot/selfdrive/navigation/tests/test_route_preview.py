import json

import numpy as np

from openpilot.selfdrive.navigation.route_preview import (
  HTML_PAGE, build_preview_payload, load_fixture, route_for_request,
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
  assert "C desired speed" in HTML_PAGE
  assert "No credentials are sent to this page" in HTML_PAGE
  assert "access_token" not in HTML_PAGE
  assert "MAPBOX_TOKEN" not in HTML_PAGE

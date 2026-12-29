#!/usr/bin/env python3
"""Local pre-drive route/speed preview.

The backend owns all credentials.  The browser receives only route geometry, the profile arrays and a status string;
tokens and JWTs never cross the HTTP boundary.  Without credentials the stored fixture route is used, so tests and the
page work on a PC with no vehicle connectivity.
"""
from __future__ import annotations

import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np
import requests

from openpilot.common.constants import CV
from openpilot.selfdrive.navigation.route import cumulative_distance
from openpilot.selfdrive.navigation.route_profile import (
  OSM_SOURCE, OsmLiveLimit, build_route_speed_profile, parse_maxspeed_annotation,
)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_ADAPT_ACC

FIXTURE_PATH = Path(__file__).resolve().parent / "tests" / "fixtures" / "route_fixture.json"
V21_FIXTURE_PATH = Path(__file__).resolve().parent / "tests" / "fixtures" / "route_fixture_v21.json"
DEFAULT_POLICY = "map_data_only"
POLICIES = ("car_state_only", "map_data_only", "car_state_priority", "map_data_priority", "combined")


class PreviewError(RuntimeError):
  pass


def load_fixture(path: str | Path | None = None) -> dict:
  fixture_path = Path(path) if path is not None else FIXTURE_PATH
  with open(fixture_path, encoding="utf-8") as fixture_file:
    return json.load(fixture_file)


def _close(a: float, b: float, tolerance: float = 1e-5) -> bool:
  return abs(float(a) - float(b)) <= tolerance


def fixture_matches(fixture: dict, start: dict, end: dict) -> bool:
  return (_close(fixture["start"]["latitude"], start["latitude"]) and
          _close(fixture["start"]["longitude"], start["longitude"]) and
          _close(fixture["end"]["latitude"], end["latitude"]) and
          _close(fixture["end"]["longitude"], end["longitude"]))


def route_from_fixture(fixture: dict) -> tuple[np.ndarray, dict | None]:
  coordinates = np.asarray(fixture["coordinates"], dtype=np.float64)
  return coordinates, fixture.get("mapbox_annotation")


def _route_credentials() -> tuple[str | None, str | None, str]:
  """Return (host, token, source) without exposing either value to callers that serialize responses."""
  if os.environ.get("MAPBOX_TOKEN"):
    return "https://api.mapbox.com", os.environ["MAPBOX_TOKEN"], "mapbox"
  try:
    # Imported lazily: the fixture path must work on a PC that has no built cereal/msgq modules.
    from openpilot.common.api import API_HOST, Api
    from openpilot.common.params import Params
    dongle_id = Params().get("DongleId")
    if dongle_id:
      return API_HOST.rstrip("/") + "/v1/nav", Api(dongle_id).get_token(), "comma"
  except Exception:  # a missing device token is an expected preview state
    pass
  return None, None, "none"


def fetch_route(start: dict, end: dict, timeout: float = 10.0) -> tuple[np.ndarray, dict | None, str]:
  """Fetch a route in the backend only.  The token is never included in the returned status."""
  host, token, source = _route_credentials()
  if host is None or token is None:
    raise PreviewError("No route service credentials are available. Use the stored fixture start and end coordinates.")
  coordinates = f"{start['longitude']},{start['latitude']};{end['longitude']},{end['latitude']}"
  params = {
    "access_token": token,
    "geometries": "geojson",
    "overview": "full",
    "steps": "true",
    "alternatives": "false",
    "annotations": "maxspeed,distance",
  }
  try:
    response = requests.get(f"{host}/directions/v5/mapbox/driving-traffic/{coordinates}", params=params, timeout=timeout)
    response.raise_for_status()
    payload = response.json()
  except (requests.RequestException, ValueError) as exc:
    # Never include the request URL: it carries the token.
    raise PreviewError(f"Route service unavailable ({type(exc).__name__}).") from exc
  routes = payload.get("routes") or []
  if not routes:
    raise PreviewError("Route service returned no route.")
  leg = routes[0]["legs"][0]
  points = [point for step in leg.get("steps", []) for point in step["geometry"]["coordinates"]]
  return np.asarray(points, dtype=np.float64).reshape((-1, 2)), leg.get("annotation"), f"live {source} route"


def _finite_or_none(values) -> list[float | None]:
  return [round(float(v), 3) if np.isfinite(v) else None for v in values]


def project_resolver_layer(profile, policy: str, assumed_v_ego_ms: float, lookahead_factor: float,
                           offset_ms: float) -> dict:
  """Approximate the existing resolver's effective target along the route.

  This is a projection, not the live resolver: it uses the Mapbox posted limits as map data, a fixed offset and the
  resolver's own adaptation/lookahead formula.  Gaps hold the previous value, as the resolver holds its last limit.
  """
  if policy not in POLICIES or policy == "car_state_only":
    return {"available": False, "values_ms": [], "reason": "The selected resolver policy does not use map data."}
  if not profile.posted.available:
    return {"available": False, "values_ms": [], "reason": "No Mapbox maxspeed annotation was returned for this route."}

  raw = profile.posted.values_ms.astype(np.float64)
  # Hold the previous valid limit through annotation gaps, matching the resolver's last-valid behavior.
  held = np.full_like(raw, np.nan)
  last = np.nan
  for i, value in enumerate(raw):
    if np.isfinite(value):
      last = value
    held[i] = last
  if not np.any(np.isfinite(held)):
    return {"available": False, "values_ms": [], "reason": "Mapbox returned only gaps for this route."}

  out = held + offset_ms
  distances = profile.distances
  # Start lowering before a lower boundary using the resolver's own lookahead/adaptation distance.
  for i in range(1, len(out)):
    if not (np.isfinite(held[i]) and np.isfinite(held[i - 1])):
      continue
    if held[i] + offset_ms >= held[i - 1] + offset_ms:
      continue
    adapt_distance = 0.0
    if held[i] < assumed_v_ego_ms:
      adapt_time = (held[i] - assumed_v_ego_ms) / LIMIT_ADAPT_ACC
      adapt_distance = assumed_v_ego_ms * adapt_time + 0.5 * LIMIT_ADAPT_ACC * adapt_time ** 2
    lookahead = max(held[i - 1] + offset_ms, assumed_v_ego_ms) * CV.MS_TO_KPH * lookahead_factor
    horizon = max(adapt_distance, lookahead)
    if horizon <= 0.0:
      continue
    start_index = int(np.searchsorted(distances, distances[i] - horizon, side="left"))
    out[start_index:i] = np.minimum(out[start_index:i], held[i] + offset_ms)

  return {
    "available": True,
    "values_ms": _finite_or_none(out),
    "approx": True,
    "policy": policy,
    "offset_ms": round(offset_ms, 3),
    "lookahead_factor": round(lookahead_factor, 4),
  }


def build_preview_payload(route, annotation: dict | None, v_cruise_kph: float, assumed_v_ego_kph: float,
                          policy: str = DEFAULT_POLICY, lookahead_factor: float = 0.0,
                          offset_ms: float = 0.0, osm: OsmLiveLimit | None = None,
                          start: dict | None = None, end: dict | None = None,
                          status: str = "", credentials: str = "backend only") -> dict:
  points = np.asarray(route, dtype=np.float64).reshape((-1, 2))
  v_cruise_ms = max(0.0, float(v_cruise_kph)) * CV.KPH_TO_MS
  assumed_v_ego_ms = max(0.0, float(assumed_v_ego_kph)) * CV.KPH_TO_MS
  route_length = float(cumulative_distance(points)[-1]) if len(points) > 1 else 0.0
  maxspeed = parse_maxspeed_annotation(annotation, route_length=route_length)
  profile = build_route_speed_profile(points, v_cruise_ms, maxspeed, osm)
  if profile is None:
    return {"ok": False, "status": status or "Route geometry was empty or invalid.", "credentials": credentials}

  posted = {
    "available": profile.posted.available,
    "complete": profile.posted.complete,
    "source": profile.posted.source,
    "detail": profile.posted.detail,
    "values_ms": profile.posted.to_list(),
    "gaps": profile.posted.gaps,
  }
  resolver_layer = project_resolver_layer(profile, policy, assumed_v_ego_ms, lookahead_factor, offset_ms)
  curve_values = profile.desired_speeds
  if resolver_layer.get("available"):
    resolver_values = np.asarray(resolver_layer["values_ms"], dtype=np.float64)
    effective_values = np.where(np.isfinite(resolver_values), np.minimum(curve_values, resolver_values), curve_values)
  else:
    effective_values = curve_values.copy()
  osm_points = []
  if osm is not None and osm.fresh:
    if osm.current_valid:
      osm_points.append({"distance_m": 0.0, "speed_ms": round(float(osm.current_ms), 3), "label": "OSM current"})
    if osm.ahead_valid:
      osm_points.append({"distance_m": round(float(osm.ahead_distance_m), 2), "speed_ms": round(float(osm.ahead_ms), 3),
                         "label": "OSM upcoming"})

  assumptions = list(profile.assumptions) + [
    (f"Layer B is approximate: policy={policy}, assumed ego speed={assumed_v_ego_kph:g} km/h, " +
     f"lookahead factor={lookahead_factor:g}, fixed offset={offset_ms * CV.MS_TO_KPH:g} km/h."),
    "Layer B holds the last valid limit across Mapbox gaps, matching the resolver's last-valid behavior.",
    "OSM is shown only as live current/upcoming points; there is no route-wide OSM query.",
    "The manual cruise ceiling caps layer C; posted limits and resolver output are displayed separately.",
    "Credentials are read only by the backend and are never sent to this page.",
  ]
  return {
    "ok": True,
    "status": status,
    "credentials": credentials,
    "route": {
      "length_m": round(profile.length_m, 2),
      "coordinates": [[round(float(lon), 8), round(float(lat), 8)] for lon, lat in points.tolist()],
      "start": start,
      "end": end,
    },
    "distances_m": [round(float(v), 2) for v in profile.distances],
    "layers": {
      "A_posted": posted,
      "B_resolver": resolver_layer,
      "C_desired": {
        "available": True,
        "source": "curve target + manual ceiling",
        "values_ms": _finite_or_none(profile.desired_speeds),
        "v_cruise_ms": round(v_cruise_ms, 3),
      },
      "D_effective": {
        "available": True,
        "source": "min of available resolver projection and curve target",
        "values_ms": _finite_or_none(effective_values),
      },
    },
    "osm": {
      "source": OSM_SOURCE,
      "points": osm_points,
      "detail": profile.osm_route_gaps(),
    },
    "assumptions": assumptions,
  }


def route_for_request(start: dict, end: dict, v_cruise_kph: float, assumed_v_ego_kph: float,
                      policy: str, lookahead_factor: float, offset_ms: float) -> dict:
  credentials = "backend only (not sent to the page)"
  for fixture_path in (FIXTURE_PATH, V21_FIXTURE_PATH):
    fixture = load_fixture(fixture_path)
    if not fixture_matches(fixture, start, end):
      continue
    route, annotation = route_from_fixture(fixture)
    osm_data = fixture.get("osm_live") or {}
    osm = OsmLiveLimit(
      current_ms=float(osm_data.get("current_ms", 0.0)), current_valid=bool(osm_data.get("current_valid", False)),
      ahead_ms=float(osm_data.get("ahead_ms", 0.0)), ahead_distance_m=float(osm_data.get("ahead_distance_m", 0.0)),
      ahead_valid=bool(osm_data.get("ahead_valid", False)), ages_s=0.0,
    )
    return build_preview_payload(route, annotation, v_cruise_kph, assumed_v_ego_kph, policy, lookahead_factor,
                                 offset_ms, osm, start, end,
                                 status=f"Stored {fixture['name']} route (no live route request).", credentials=credentials)
  try:
    route, annotation, live_status = fetch_route(start, end)
  except PreviewError as exc:
    return {"ok": False, "status": str(exc), "credentials": credentials}
  return build_preview_payload(route, annotation, v_cruise_kph, assumed_v_ego_kph, policy, lookahead_factor,
                               offset_ms, None, start, end, status=live_status, credentials=credentials)


def _parse_start_end(query: dict) -> tuple[dict, dict]:
  try:
    start = {"latitude": float(query["start_lat"][0]), "longitude": float(query["start_lon"][0])}
    end = {"latitude": float(query["end_lat"][0]), "longitude": float(query["end_lon"][0])}
  except (KeyError, TypeError, ValueError) as exc:
    raise PreviewError("Start and end latitude/longitude are required.") from exc
  for point in (start, end):
    if not (-90.0 <= point["latitude"] <= 90.0 and -180.0 <= point["longitude"] <= 180.0):
      raise PreviewError("Coordinates are outside the valid latitude/longitude range.")
  return start, end


class PreviewHandler(BaseHTTPRequestHandler):
  def do_GET(self):
    parsed = urlparse(self.path)
    if parsed.path == "/":
      self._send(200, HTML_PAGE.encode(), "text/html; charset=utf-8")
      return
    if parsed.path != "/api/route":
      self._send(404, b"not found", "text/plain")
      return
    try:
      query = parse_qs(parsed.query)
      start, end = _parse_start_end(query)
      payload = route_for_request(
        start, end,
        float(query.get("cruise_kph", ["80"])[0]),
        float(query.get("assumed_kph", ["45"])[0]),
        query.get("policy", [DEFAULT_POLICY])[0],
        float(query.get("lookahead", ["0"])[0]),
        float(query.get("offset_kph", ["0"])[0]) * CV.KPH_TO_MS,
      )
    except (PreviewError, ValueError) as exc:
      payload = {"ok": False, "status": str(exc)}
    self._send(200, json.dumps(payload, allow_nan=False).encode(), "application/json")

  def _send(self, code: int, body: bytes, content_type: str):
    self.send_response(code)
    self.send_header("Content-Type", content_type)
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    try:
      self.wfile.write(body)
    except BrokenPipeError:
      pass

  def log_message(self, format: str, *args) -> None:  # noqa: A002 - stdlib signature
    # Request logs can include query strings; keep them out of the console and any captured logs.
    pass


HTML_PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Route speed preview</title>
<style>
:root { color-scheme: dark; --bg:#11161c; --panel:#1a222b; --text:#e8eef5; --muted:#9aa8b6; --a:#c8d1da; --b:#f2a43a; --c:#42d392; --d:#5bc0eb; }
* { box-sizing: border-box; }
body { margin:0; background:var(--bg); color:var(--text); font:15px/1.4 system-ui, sans-serif; }
header { padding:18px 24px; border-bottom:1px solid #2b3743; }
h1 { margin:0 0 4px; font-size:22px; }
.sub { color:var(--muted); font-size:13px; }
main { display:grid; grid-template-columns:minmax(320px,1fr) minmax(420px,1.5fr); gap:18px; padding:18px 24px; }
.panel { background:var(--panel); border:1px solid #2b3743; border-radius:10px; padding:14px; }
form { display:grid; grid-template-columns:1fr 1fr; gap:10px; }
label { color:var(--muted); font-size:12px; display:block; }
input, select { width:100%; padding:7px 8px; margin-top:3px; background:#0d1319; color:var(--text); border:1px solid #344250; border-radius:6px; }
button { grid-column:1/-1; padding:10px; background:#2f6fed; color:#fff; border:0; border-radius:7px; font-weight:600; cursor:pointer; }
button:disabled { opacity:.55; cursor:wait; }
.status { margin-top:12px; padding:10px; border-radius:7px; background:#0d1319; color:var(--muted); font-size:13px; white-space:pre-wrap; }
.status.ok { border-left:3px solid var(--c); }
.status.error { border-left:3px solid #ef5350; color:#ffb4b0; }
.legend { display:flex; flex-wrap:wrap; gap:12px; font-size:12px; color:var(--muted); margin:6px 0 4px; }
.swatch { display:inline-block; width:22px; height:3px; vertical-align:middle; margin-right:5px; }
#map { width:100%; height:260px; background:#0d1319; border-radius:8px; }
#chart { width:100%; height:300px; background:#0d1319; border-radius:8px; }
.chart-controls { display:flex; align-items:end; gap:8px; margin:10px 0 6px; }
.chart-controls label { flex:1; }
.chart-controls button { flex:0 0 auto; padding:7px 10px; background:#344250; }
.chart-hover { min-height:34px; margin-top:6px; padding:8px 10px; border-radius:6px; background:#0d1319;
  color:var(--text); font-size:12px; font-variant-numeric:tabular-nums; }
.assumptions { margin:12px 0 0; padding-left:18px; color:var(--muted); font-size:12px; }
.assumptions li { margin:4px 0; }
@media (max-width: 900px) { main { grid-template-columns:1fr; } }
</style>
</head>
<body>
<header>
  <h1>Route-aware speed preview</h1>
  <div class="sub">Pre-drive visualizer. Uses the same route/profile code as the on-device planner. No credentials are sent to this page.</div>
</header>
<main>
  <section class="panel">
    <form id="form">
      <label>Start latitude<input id="start_lat" value="39.4918244" step="any"></label>
      <label>Start longitude<input id="start_lon" value="-0.3353381" step="any"></label>
      <label>End latitude<input id="end_lat" value="39.4837771" step="any"></label>
      <label>End longitude<input id="end_lon" value="-0.347615" step="any"></label>
      <label>Manual cruise (km/h)<input id="cruise_kph" value="100" step="any"></label>
      <label>Assumed ego speed (km/h)<input id="assumed_kph" value="45" step="any"></label>
      <label>Resolver policy<select id="policy">
        <option value="map_data_only">map data only</option>
        <option value="combined">combined (min)</option>
        <option value="map_data_priority">map data priority</option>
        <option value="car_state_priority">car state priority</option>
        <option value="car_state_only">car state only (B unavailable)</option>
      </select></label>
      <label>Lookahead factor<input id="lookahead" value="0" step="any"></label>
      <label>Offset (km/h)<input id="offset_kph" value="0" step="any"></label>
      <button id="go" type="submit">Load route and profile</button>
    </form>
    <div id="status" class="status">Loading stored fixture route…</div>
    <div class="legend">
      <span><span class="swatch" style="background:var(--a)"></span>A posted limits</span>
      <span><span class="swatch" style="background:var(--b)"></span>B resolver projection</span>
      <span><span class="swatch" style="background:var(--c)"></span>C curve target + manual cap</span>
      <span><span class="swatch" style="background:var(--d)"></span>D combined target</span>
    </div>
  </section>
  <section class="panel">
    <div id="map"></div>
    <div class="chart-controls">
      <label>From (m)<input id="chart_from" type="number" min="0" step="10"></label>
      <label>To (m)<input id="chart_to" type="number" min="1" step="10"></label>
      <button id="chart_reset" type="button">Full route</button>
    </div>
    <div id="chart"></div>
    <div id="chart_hover" class="chart-hover" aria-live="polite">Hover over the chart to read speed targets.</div>
    <ul id="assumptions" class="assumptions"></ul>
  </section>
</main>
<script>
const $ = id => document.getElementById(id);
const SVG_NS = 'http://www.w3.org/2000/svg';
let current = null;

function fmt(v, digits=0) { return v === null || v === undefined ? '--' : Number(v).toFixed(digits); }

function renderMap(route) {
  const box = $('map');
  box.innerHTML = '';
  if (!route || route.coordinates.length < 2) { box.textContent = 'Route map unavailable.'; return; }
  const pts = route.coordinates;
  const lons = pts.map(p => p[0]), lats = pts.map(p => p[1]);
  const minLon = Math.min(...lons), maxLon = Math.max(...lons), minLat = Math.min(...lats), maxLat = Math.max(...lats);
  const w = 640, h = 260, pad = 24, tileSize = 256;
  const mercX = lon => (lon + 180) / 360;
  const mercY = lat => (1 - Math.asinh(Math.tan(Math.max(-85, Math.min(85, lat)) * Math.PI / 180)) / Math.PI) / 2;
  const midLat = (minLat + maxLat) / 2;
  const spanMetersX = Math.max((maxLon - minLon) * 111320 * Math.cos(midLat * Math.PI / 180), 10);
  const spanMetersY = Math.max((maxLat - minLat) * 111320, 10);
  const metersPerPixel = Math.max(spanMetersX / (w - 2 * pad), spanMetersY / (h - 2 * pad));
  const zoom = Math.max(2, Math.min(19, Math.floor(Math.log2(156543.03392 * Math.max(0.05, Math.cos(midLat * Math.PI / 180)) / metersPerPixel))));
  const world = tileSize * 2 ** zoom;
  const projected = pts.map(p => [mercX(p[0]) * world, mercY(p[1]) * world]);
  const minX = Math.min(...projected.map(p => p[0])), maxX = Math.max(...projected.map(p => p[0]));
  const minY = Math.min(...projected.map(p => p[1])), maxY = Math.max(...projected.map(p => p[1]));
  const scale = Math.min((w - 2*pad) / Math.max(maxX-minX, 1), (h - 2*pad) / Math.max(maxY-minY, 1));
  const viewMinX = (minX + maxX) / 2 - w / (2 * scale);
  const viewMinY = (minY + maxY) / 2 - h / (2 * scale);
  const x = lon => (mercX(lon) * world - viewMinX) * scale;
  const y = lat => (mercY(lat) * world - viewMinY) * scale;
  const svg = document.createElementNS(SVG_NS, 'svg');
  svg.setAttribute('viewBox', `0 0 ${w} ${h}`); svg.setAttribute('width', '100%'); svg.setAttribute('height', '100%');
  const maxTile = 2 ** zoom - 1;
  const tileMinX = Math.max(0, Math.floor(viewMinX / tileSize));
  const tileMaxX = Math.min(maxTile, Math.floor((viewMinX + w / scale) / tileSize));
  const tileMinY = Math.max(0, Math.floor(viewMinY / tileSize));
  const tileMaxY = Math.min(maxTile, Math.floor((viewMinY + h / scale) / tileSize));
  for (let tx = tileMinX; tx <= tileMaxX; tx++) for (let ty = tileMinY; ty <= tileMaxY; ty++) {
    const tile = document.createElementNS(SVG_NS, 'image');
    tile.setAttribute('x', (tx * tileSize - viewMinX) * scale); tile.setAttribute('y', (ty * tileSize - viewMinY) * scale);
    tile.setAttribute('width', tileSize * scale); tile.setAttribute('height', tileSize * scale);
    tile.setAttribute('href', `https://tile.openstreetmap.org/${zoom}/${tx}/${ty}.png`);
    tile.setAttribute('preserveAspectRatio', 'none'); svg.appendChild(tile);
  }
  const path = document.createElementNS(SVG_NS, 'polyline');
  path.setAttribute('points', pts.map(p => `${x(p[0]).toFixed(1)},${y(p[1]).toFixed(1)}`).join(' '));
  path.setAttribute('fill', 'none'); path.setAttribute('stroke', '#8ea6bb'); path.setAttribute('stroke-width', '5');
  path.setAttribute('stroke-linecap', 'round'); path.setAttribute('stroke-linejoin', 'round');
  svg.appendChild(path);
  const marker = (p, color, label) => {
    const c = document.createElementNS(SVG_NS, 'circle');
    c.setAttribute('cx', x(p[0])); c.setAttribute('cy', y(p[1])); c.setAttribute('r', '6'); c.setAttribute('fill', color);
    svg.appendChild(c);
    const t = document.createElementNS(SVG_NS, 'text');
    t.setAttribute('x', x(p[0]) + 9); t.setAttribute('y', y(p[1]) - 8); t.setAttribute('fill', '#e8eef5'); t.setAttribute('font-size', '13');
    t.textContent = label; svg.appendChild(t);
  };
  marker(pts[0], '#42d392', 'start'); marker(pts[pts.length - 1], '#ef5350', 'end');
  const title = document.createElementNS(SVG_NS, 'text');
  title.setAttribute('x', '14'); title.setAttribute('y', '20'); title.setAttribute('fill', '#9aa8b6'); title.setAttribute('font-size', '12');
  title.textContent = '© OpenStreetMap contributors'; svg.appendChild(title);
  title.setAttribute('style', 'paint-order:stroke;stroke:#11161c;stroke-width:3px');
  box.appendChild(svg);
}

function drawSeries(ctx, values, distances, color, width, dash=[], chartW=900, chartH=300,
                    distanceMin=0, distanceMax=1, minKph=0, maxKph=160) {
  if (!values || values.length !== distances.length) return;
  ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.beginPath();
  let started = false;
  for (let i = 0; i < values.length; i++) {
    if (values[i] === null || distances[i] < distanceMin || distances[i] > distanceMax) { started = false; continue; }
    const px = 52 + ((distances[i] - distanceMin) / (distanceMax - distanceMin)) * (chartW - 72);
    const kph = values[i] * 3.6;
    const py = chartH - 34 - ((kph - minKph) / (maxKph - minKph)) * (chartH - 58);
    if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
  }
  ctx.stroke(); ctx.restore();
}

function renderChart(data) {
  const box = $('chart');
  const cssW = Math.max(300, box.clientWidth || 900), cssH = 300, dpr = window.devicePixelRatio || 1;
  const distances = data.distances_m;
  const routeEnd = distances.length ? distances[distances.length - 1] : 0;
  $('chart_from').max = routeEnd; $('chart_to').max = routeEnd;
  let distanceMin = Number($('chart_from').value);
  let distanceMax = Number($('chart_to').value);
  if (!Number.isFinite(distanceMin)) distanceMin = 0;
  if (!Number.isFinite(distanceMax) || distanceMax <= 0) distanceMax = routeEnd;
  distanceMin = Math.max(0, Math.min(distanceMin, Math.max(0, routeEnd - 1)));
  distanceMax = Math.max(distanceMin + 1, Math.min(distanceMax, routeEnd));
  $('chart_from').value = Math.round(distanceMin);
  $('chart_to').value = Math.round(distanceMax);
  const canvas = document.createElement('canvas');
  canvas.width = Math.round(cssW * dpr); canvas.height = Math.round(cssH * dpr);
  canvas.style.width = '100%'; canvas.style.height = '300px';
  box.innerHTML = ''; box.appendChild(canvas);
  const ctx = canvas.getContext('2d');
  ctx.scale(dpr, dpr);
  ctx.fillStyle = '#0d1319'; ctx.fillRect(0, 0, cssW, cssH);
  ctx.strokeStyle = '#2b3743'; ctx.fillStyle = '#9aa8b6'; ctx.font = '12px system-ui'; ctx.lineWidth = 1;
  const A = data.layers.A_posted.values_ms, B = data.layers.B_resolver.values_ms;
  const C = data.layers.C_desired.values_ms, D = data.layers.D_effective.values_ms;
  const series = [A, B, C, D];
  const firstIndex = Math.max(0, distances.findIndex(d => d >= distanceMin));
  let lastIndex = distances.findIndex(d => d > distanceMax);
  if (lastIndex < 0) lastIndex = distances.length;
  const visibleRanges = series.map(values => {
    let min = Infinity, max = 0;
    for (let i = firstIndex; i < Math.min(lastIndex, values.length); i++) {
      if (Number.isFinite(values[i])) { min = Math.min(min, values[i] * 3.6); max = Math.max(max, values[i] * 3.6); }
    }
    return {min, max};
  });
  const minValueKph = Math.min(...visibleRanges.map(r => r.min));
  const maxValueKph = Math.max(...visibleRanges.map(r => r.max));
  const speedRangeKph = Number.isFinite(minValueKph) ? maxValueKph - minValueKph : 160;
  const tickKph = [2, 5, 10, 20, 50].find(step => speedRangeKph / step <= 6) || 50;
  const minKph = Number.isFinite(minValueKph) ? Math.max(0, Math.floor(minValueKph / tickKph) * tickKph) : 0;
  const maxKph = Math.max(minKph + tickKph, Math.ceil(maxValueKph / tickKph) * tickKph);
  for (let s = minKph; s <= maxKph; s += tickKph) {
    const py = cssH - 34 - ((s - minKph) / (maxKph - minKph)) * (cssH - 58);
    ctx.beginPath(); ctx.moveTo(52, py); ctx.lineTo(cssW - 20, py); ctx.stroke();
    ctx.fillText(`${s} km/h`, 7, py + 4);
  }
  ctx.fillText(`${Math.round(distanceMin)} m`, 35, cssH - 12);
  ctx.fillText(`${Math.round(distanceMax)} m`, cssW - 80, cssH - 12);
  drawSeries(ctx, A, distances, '#c8d1da', 2.5, [5, 4], cssW, cssH, distanceMin, distanceMax, minKph, maxKph);
  drawSeries(ctx, B, distances, '#f2a43a', 2.5, [2, 3], cssW, cssH, distanceMin, distanceMax, minKph, maxKph);
  drawSeries(ctx, C, distances, '#42d392', 2.5, [], cssW, cssH, distanceMin, distanceMax, minKph, maxKph);
  drawSeries(ctx, D, distances, '#5bc0eb', 3.5, [], cssW, cssH, distanceMin, distanceMax, minKph, maxKph);

  const readAt = (values, distance) => {
    if (!values || values.length !== distances.length) return null;
    const hi = distances.findIndex(d => d >= distance);
    if (hi < 0) return null;
    if (hi === 0 || distances[hi] === distance) return Number.isFinite(values[hi]) ? values[hi] : null;
    const lo = hi - 1;
    if (!Number.isFinite(values[lo]) || !Number.isFinite(values[hi])) return null;
    const t = (distance - distances[lo]) / (distances[hi] - distances[lo]);
    return values[lo] + t * (values[hi] - values[lo]);
  };
  canvas.addEventListener('mousemove', event => {
    const rect = canvas.getBoundingClientRect();
    const px = (event.clientX - rect.left) * cssW / rect.width;
    const fraction = Math.max(0, Math.min(1, (px - 52) / (cssW - 72)));
    const distance = distanceMin + fraction * (distanceMax - distanceMin);
    const speed = values => {
      const value = readAt(values, distance);
      return value === null ? '—' : `${(value * 3.6).toFixed(1)} km/h`;
    };
    const osm = data.osm.points.find(point => Math.abs(point.distance_m - distance) <= 10);
    const osmText = osm ? ` · ${osm.label} ${(osm.speed_ms * 3.6).toFixed(1)} km/h` : '';
    $('chart_hover').textContent = `Distance ${Math.round(distance)} m · A posted ${speed(A)} · B resolver ${speed(B)} · ` +
      `C curve ${speed(C)} · D combined ${speed(D)}${osmText}`;
  });
  canvas.addEventListener('mouseleave', () => { $('chart_hover').textContent = 'Hover over the chart to read speed targets.'; });
}

async function load(event) {
  if (event) event.preventDefault();
  $('go').disabled = true;
  $('status').textContent = 'Loading…'; $('status').className = 'status';
  const q = new URLSearchParams({
    start_lat: $('start_lat').value, start_lon: $('start_lon').value,
    end_lat: $('end_lat').value, end_lon: $('end_lon').value,
    cruise_kph: $('cruise_kph').value, assumed_kph: $('assumed_kph').value,
    policy: $('policy').value, lookahead: $('lookahead').value, offset_kph: $('offset_kph').value,
  });
  try {
    const res = await fetch('/api/route?' + q.toString());
    const data = await res.json();
    if (!data.ok) {
      $('status').textContent = data.status + '\\nCredentials: ' + (data.credentials || 'backend only');
      $('status').className = 'status error';
      $('map').innerHTML = '<div style="color:#9aa8b6;padding:18px">No route to draw.</div>';
      $('chart').innerHTML = '';
      $('assumptions').innerHTML = '';
      return;
    }
    current = data;
    $('chart_from').value = 0;
    $('chart_to').value = Math.round(data.route.length_m);
    const A = data.layers.A_posted, B = data.layers.B_resolver, C = data.layers.C_desired;
    const lines = [
      data.status,
      `Credentials: ${data.credentials}`,
      `A posted: ${A.available ? (A.source === 'mapbox' ? 'Mapbox maxspeed annotation' : A.source) : 'unavailable'} — gaps: ${A.gaps.length}`,
      `B resolver: ${B.available ? 'approximate projection' : 'unavailable — ' + B.reason}`,
      `C curve target: manual ceiling ${fmt(C.v_cruise_ms * 3.6, 0)} km/h`,
      `D combined target: min(B, C) when B is available; otherwise C`,
      `OSM: ${data.osm.detail}`,
    ];
    $('status').textContent = lines.join('\\n');
    $('status').className = 'status ok';
    renderMap(data.route);
    renderChart(data);
    $('assumptions').innerHTML = data.assumptions.map(a => `<li>${a.replaceAll('&','&amp;').replaceAll('<','&lt;')}</li>`).join('');
  } catch (err) {
    $('status').textContent = 'Preview request failed: ' + err;
    $('status').className = 'status error';
  } finally { $('go').disabled = false; }
}

$('form').addEventListener('submit', load);
$('chart_from').addEventListener('change', () => { if (current) renderChart(current); });
$('chart_to').addEventListener('change', () => { if (current) renderChart(current); });
$('chart_reset').addEventListener('click', () => {
  if (!current) return;
  $('chart_from').value = 0;
  $('chart_to').value = Math.round(current.route.length_m);
  renderChart(current);
});
load();
</script>
</body>
</html>
"""


def main(port: int = 8765):
  server = ThreadingHTTPServer(("127.0.0.1", port), PreviewHandler)
  print(f"Route preview: http://127.0.0.1:{port}/ (fixture: {FIXTURE_PATH})")
  server.serve_forever()


if __name__ == "__main__":
  main()

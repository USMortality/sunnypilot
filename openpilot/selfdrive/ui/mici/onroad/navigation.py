import itertools
import numpy as np
import raylib_nb as rl

from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.constants import CV
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.renderer import EGO, ROUTE_INTENSITY, SIZE
from openpilot.selfdrive.ui.onroad.cameraview import CONNECTION_RETRY_INTERVAL
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignmentVertical
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

PANEL_WIDTH = 261
STALE_SECONDS = 3
MARKER_MARGIN = 18  # pixels kept below the ego so its marker stays visible

# Recolor the model's grayscale frame for people: dim the white roads and make the grey route pop. Only the route's
# exact level (and its neighbors) is recolored, so antialiased road edges passing through that grey stay grey.
MAP_COLORS = np.repeat(np.round(np.arange(256) * 0.45).astype(np.uint8)[:, None], 3, axis=1)
MAP_COLORS[ROUTE_INTENSITY - 1:ROUTE_INTENSITY + 2] = (72, 235, 132)


def format_distance(meters: float) -> str:
  """m / ft under 1000 m / 300 m, km / mi beyond."""
  if ui_state.is_metric:
    return f'{round(meters / 10) * 10} m' if meters < 1000 else f'{meters / 1000:.1f} km'
  return f'{round(meters * CV.METER_TO_FOOT / 50) * 50} ft' if meters < 300 else f'{meters * CV.METER_TO_MILE:.1f} mi'


class NavigationPanel(Widget):
  """Turn instructions around the map frames mapsd publishes for the model."""

  def __init__(self):
    super().__init__()
    self._client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    self._last_connect = 0.0
    self._frame_time = 0.0
    self._texture = None
    self._eta_label = UnifiedLabel('', 34, FontWeight.BOLD, rl.WHITE, scroll=True)
    self._limit_label = UnifiedLabel('', 17, FontWeight.MEDIUM, rl.Color(220, 225, 230, 255), scroll=True)
    self._accent = rl.Color(155, 230, 185, 255)
    self._muted = rl.Color(162, 175, 185, 255)

  def _update_state(self):
    if not self._client.is_connected():
      if rl.get_time() - self._last_connect < CONNECTION_RETRY_INTERVAL:
        return
      self._last_connect = rl.get_time()
      if not self._client.connect(False) or not self._client.num_buffers:
        return
      self._unload_texture()
      self._texture = rl.load_texture_from_image(rl.Image(None, SIZE, SIZE, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8))
    frame = self._client.recv(timeout_ms=0)
    if frame is not None and self._texture is not None:
      gray = np.frombuffer(frame.data, dtype=np.uint8, count=SIZE * SIZE)
      rl.update_texture(self._texture, MAP_COLORS[gray])
      # Without a usable map, mapsd publishes black frames with a zero timestamp.
      self._frame_time = rl.get_time() if self._client.timestamp_sof else 0.0

  @property
  def routing(self):
    return ui_state.sm.valid['navInstruction'] and ui_state.sm.alive['navInstruction']

  @property
  def map_ready(self):
    return self._texture is not None and 0 <= rl.get_time() - self._frame_time < STALE_SECONDS

  def _draw_status(self, rect, scale: float):
    """What the map is waiting on, in place of the map."""
    statuses = (
      ('GPS fix', latest_gps_source(ui_state.sm) is not None),
      ('Route', self.routing),
      ('Map frames', self.map_ready),
    )
    for i, (name, ok) in enumerate(statuses):
      gui_label(rl.Rectangle(rect.x + 10 * scale, rect.y + 12 * scale + i * 28 * scale,
                             rect.width - 20 * scale, 26 * scale), f'{name}: {"yes" if ok else "no"}', round(22 * scale),
                self._accent if ok else self._muted, FontWeight.MEDIUM, alignment_vertical=TextAlignmentVertical.TOP)

  def _render(self, rect):
    x, y = rect.x, rect.y
    scale = max(1.0, min(2.0, rect.width / PANEL_WIDTH))
    rl.draw_rectangle_rec(rect, rl.Color(7, 13, 18, 255))
    instruction = ui_state.sm['navInstruction']
    if self.routing:
      direction = instruction.maneuverModifier
      flip = -1 if 'left' in direction else 1
      # The maneuver arrow on a 1.4x grid, centered in the header's icon box, with round joins for the thick stroke.
      if direction in ('straight', ''):
        shape = [(0, 14), (0, -12), (-6, -5), (0, -12), (6, -5)]
      else:
        shape = [(-flip*9, 14), (-flip*9, -4), (-flip*2, -9), (flip*9, -9), (flip*3, -15), (flip*9, -9), (flip*3, -3)]
      points = [rl.Vector2(x + (31 + 1.4 * px) * scale, y + (30 + 1.4 * py) * scale) for px, py in shape]
      for a, b in itertools.pairwise(points):
        rl.draw_line_ex(a, b, 7 * scale, self._accent)
      for point in points:
        rl.draw_circle_v(point, 3.5 * scale, self._accent)
      gui_label(rl.Rectangle(x + 64 * scale, y + 11 * scale, rect.width - 72 * scale, 40 * scale),
                format_distance(max(0, instruction.maneuverDistance)), round(34 * scale), rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)
    else:
      gui_label(rl.Rectangle(x + 12 * scale, y + 18 * scale, rect.width - 24 * scale, 30 * scale),
                'Route unavailable', round(26 * scale), rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)
    map_rect = rl.Rectangle(x + 8 * scale, y + 61 * scale, rect.width - 16 * scale, rect.height - 111 * scale)
    rl.draw_rectangle_rec(map_rect, rl.BLACK)
    if self._texture is not None and self.map_ready:
      width, height = min(map_rect.width, SIZE), min(map_rect.height, SIZE)
      display_scale = (min(scale, map_rect.width / SIZE, map_rect.height / SIZE)
                       if width == SIZE and height == SIZE else 1.0)
      target_width, target_height = width * display_scale, height * display_scale
      source = rl.Rectangle((SIZE - width) // 2,
                            min(SIZE - height, max(0, EGO[1] + MARKER_MARGIN - height)), width, height)
      target = rl.Rectangle(map_rect.x + (map_rect.width - target_width) / 2,
                            map_rect.y + (map_rect.height - target_height) / 2, target_width, target_height)
      rl.draw_texture_pro(self._texture, source, target, rl.Vector2(0, 0), 0, rl.WHITE)
    else:
      self._draw_status(map_rect, scale)
    if self.routing:
      seconds = max(0, instruction.timeRemaining)
      remaining = max(0, instruction.distanceRemaining)
      self._eta_label.set_text(f'{max(1, round(seconds / 60))} min / {format_distance(remaining)}')
      self._limit_label.set_text(self._limit_text())
      self._limit_label.set_font_size(round(17 * scale))
      self._eta_label.set_font_size(round(34 * scale))
      self._limit_label.render(rl.Rectangle(x + 9 * scale, y + rect.height - 75 * scale,
                                            rect.width - 18 * scale, 24 * scale))
      self._eta_label.render(rl.Rectangle(x + 9 * scale, y + rect.height - 45 * scale,
                                          rect.width - 18 * scale, 40 * scale))

  def _limit_text(self) -> str:
    """Legal posted limits, kept explicitly separate from the resolver's effective target."""
    conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    unit = 'km/h' if ui_state.is_metric else 'mph'

    def speed(value: float) -> str:
      return f'{round(value * conversion)}'

    mapbox = 'Mapbox --'
    osm = 'OSM --'
    resolver = 'resolver --'
    try:
      if not ui_state.sm.valid['longitudinalPlanSP'] or not ui_state.sm.alive['longitudinalPlanSP']:
        return f'{mapbox} · {osm} · {resolver} {unit}'
      plan = ui_state.sm['longitudinalPlanSP']
      route = plan.routeSpeed
      if route.postedLimitAvailable and route.postedLimitSource == 'mapbox':
        mapbox = f'Mapbox {speed(route.postedLimit)}'
      if route.osmLimitValid:
        osm = f'OSM {speed(route.osmLimit)}'
      limit = plan.speedLimit.resolver
      if limit.speedLimitValid:
        resolver = f'resolver {speed(limit.speedLimitFinal)}'
    except (KeyError, TypeError, AttributeError):
      pass
    return f'{mapbox} · {osm} · {resolver} {unit}'

  def _unload_texture(self):
    if self._texture:
      rl.unload_texture(self._texture)
      self._texture = None

  def close(self):
    self._unload_texture()

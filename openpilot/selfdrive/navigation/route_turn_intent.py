"""Route-derived turn intent for the driving model's desire pulse.

navd publishes the upcoming maneuver in ``navInstruction`` (type, modifier and distance).  This module turns those
fields into a single left/right hint per maneuver.  It never looks at road curvature, so ordinary curves, lane
changes and straight-ahead routing do not become turns.

The driving model has a fixed desire one-hot input (``ModelConstants.DESIRE_LEN``).  A route hint therefore uses the
existing ``log.Desire.turnLeft``/``turnRight`` pulse instead of adding a new model input, which would require a
retrained checkpoint.
"""
from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import tempfile
import time
from enum import IntEnum

import numpy as np

from openpilot.selfdrive.navigation.route_profile import route_id

# navd publishes navInstruction at 1 Hz.  Three missed updates are enough to stop trusting the route ahead.
NAV_INSTRUCTION_STALE_S = 3.0
# Start the hint this far before the maneuver.  At 20 m/s this is a three second approach.
TURN_ACTIVATION_DISTANCE_M = 60.0
# navd keeps the current step until it is MANEUVER_TRANSITION_THRESHOLD (10 m) behind the ego.  Stop trusting the
# hint a little after the maneuver point itself, while leaving room for small distance jitter around zero.
TURN_PASSED_MARGIN_M = 5.0
# A distance jump this large means navd moved to the next maneuver without a route change (or the fix jumped).
TURN_MANEUVER_RESET_JUMP_M = 25.0

# Persistent user toggle. Missing or unreadable values keep route hints enabled so upgraded devices keep the
# behavior from before the toggle existed.
ROUTE_TURN_HINTS_PARAM = "RouteTurnHintsToModel"
# modeld's hot loop reads the toggle through this cache instead of hitting Params every frame.
ROUTE_TURN_HINTS_REFRESH_S = 1.0

# Values match log.Desire.turnLeft/turnRight, which keeps the model-facing one-hot mapping trivial.
class RouteTurn(IntEnum):
  none = 0
  left = 1
  right = 2


LEFT_MODIFIERS = frozenset({"left", "slight left", "sharp left"})
RIGHT_MODIFIERS = frozenset({"right", "slight right", "sharp right"})
# Mapbox maneuver types that describe an actual route turn.  Other types ("continue", "new name", "merge",
# "fork", ...) are road-following or lane-choice instructions, not turns.
TURN_TYPES = frozenset({"turn", "end of road"})
ROUNDABOUT_TYPES = frozenset({"roundabout", "rotary", "roundabout turn", "exit roundabout", "exit rotary"})


@dataclass(frozen=True)
class RouteTurnHint:
  direction: RouteTurn = RouteTurn.none
  # Set only on the update where a maneuver first enters the activation window.  modeld passes this to the
  # model's existing rising-edge desire input.
  pulse: RouteTurn = RouteTurn.none

  @property
  def active(self) -> bool:
    return self.direction != RouteTurn.none


def direction_for_maneuver(maneuver_type: str | None, maneuver_modifier: str | None) -> RouteTurn:
  """Map a Mapbox banner maneuver to left/right, or none when the direction is absent or ambiguous."""
  maneuver_type = (maneuver_type or "").strip().lower()
  modifier = (maneuver_modifier or "").strip().lower()
  if not maneuver_type or not modifier:
    return RouteTurn.none
  if maneuver_type not in TURN_TYPES and maneuver_type not in ROUNDABOUT_TYPES:
    return RouteTurn.none
  if modifier in LEFT_MODIFIERS:
    return RouteTurn.left
  if modifier in RIGHT_MODIFIERS:
    return RouteTurn.right
  # "straight", "uturn" and unknown modifiers do not give an unambiguous left/right route turn.
  return RouteTurn.none


def nav_route_id(nav_route) -> str | None:
  """Stable identity for the active navRoute, or None when there is no route."""
  coordinates = getattr(nav_route, "coordinates", None)
  if coordinates is None or not len(coordinates):
    return None
  points = np.asarray([(c.longitude, c.latitude) for c in coordinates], dtype=np.float64)
  return route_id(points)


def build_desire_input(base_desire: int, hint: RouteTurnHint, desire_len: int) -> np.ndarray:
  """One-hot desire for the model, keeping the driver/lane-change desire ahead of the route hint."""
  vec_desire = np.zeros(desire_len, dtype=np.float32)
  if 0 < base_desire < desire_len:
    vec_desire[base_desire] = 1
  elif hint.pulse != RouteTurn.none:
    vec_desire[hint.pulse] = 1
  elif base_desire == 0:
    # Preserve the existing encoding: Desire.none is the first one-hot entry, not an all-zero vector.
    vec_desire[0] = 1
  return vec_desire


def route_turn_hints_enabled_from_value(value) -> bool:
  """Interpret the stored toggle value; missing or unreadable values keep hints enabled."""
  if value is None:
    return True
  if isinstance(value, bytes):
    try:
      value = value.decode("utf-8")
    except UnicodeDecodeError:
      return True
  if isinstance(value, str):
    return value.strip().lower() not in ("", "0", "false", "off", "no")
  return bool(value)


class RouteTurnHintsToggle:
  """Cached Params gate for route turn hints, defaulting to enabled when the key is absent."""

  def __init__(self, params, refresh_s: float = ROUTE_TURN_HINTS_REFRESH_S):
    self._params = params
    self._refresh_s = refresh_s
    self._enabled = True
    self._last_read: float | None = None

  def _read(self) -> bool:
    try:
      value = self._params.get(ROUTE_TURN_HINTS_PARAM, return_default=True)
    except TypeError:
      # Test doubles and older Params builds may not support return_default.
      try:
        value = self._params.get(ROUTE_TURN_HINTS_PARAM)
      except Exception:
        return self._read_path()
    except Exception:
      # Source-only updates can precede rebuilding libparams_c with the new key.
      return self._read_path()
    return route_turn_hints_enabled_from_value(value)

  def _read_path(self) -> bool:
    try:
      value = Path(self._params.get_param_path(ROUTE_TURN_HINTS_PARAM)).read_bytes().strip()
    except Exception:
      return True
    return route_turn_hints_enabled_from_value(value if value else None)

  def enabled(self, now: float | None = None) -> bool:
    now = time.monotonic() if now is None else now
    if self._last_read is None or now - self._last_read >= self._refresh_s:
      self._enabled = self._read()
      self._last_read = now
    return self._enabled


def write_route_turn_hints_enabled(params, enabled: bool) -> None:
  """Persist the toggle, including on a device whose prebuilt Params library lacks the new key."""
  try:
    params.put(ROUTE_TURN_HINTS_PARAM, bool(enabled))
    return
  except Exception as original_error:
    try:
      path = Path(params.get_param_path(ROUTE_TURN_HINTS_PARAM))
      fd, temporary_path = tempfile.mkstemp(prefix=".tmp_route_turn_hints_", dir=path.parent)
      try:
        with os.fdopen(fd, "wb") as temporary:
          temporary.write(b"1" if enabled else b"0")
          temporary.flush()
          os.fsync(temporary.fileno())
        os.replace(temporary_path, path)
        directory_fd = os.open(path.parent, os.O_RDONLY)
        try:
          os.fsync(directory_fd)
        finally:
          os.close(directory_fd)
      finally:
        if os.path.exists(temporary_path):
          os.unlink(temporary_path)
    except Exception:
      raise original_error


def build_route_turn_desire_input(intent: RouteTurnIntent, sm, base_desire: int, enabled: bool,
                                  desire_len: int, now: float | None = None) -> np.ndarray:
  """Model desire input with the route pulse applied only while the toggle is enabled.

  The intent is still updated while disabled so a later re-enable does not inject a pulse for a maneuver that became
  eligible during the disabled period.  With no pulse, the driver/lane-change desire encoding is unchanged.
  """
  hint = intent.update_from_submaster(sm, now=now, base_desire=base_desire)
  return build_desire_input(base_desire, hint if enabled else RouteTurnHint(), desire_len)


class RouteTurnIntent:
  """Turns navInstruction maneuvers into one desire pulse per maneuver, gated by route freshness."""

  def __init__(self, stale_s: float = NAV_INSTRUCTION_STALE_S,
               activation_distance_m: float = TURN_ACTIVATION_DISTANCE_M,
               passed_margin_m: float = TURN_PASSED_MARGIN_M):
    self.stale_s = stale_s
    self.activation_distance_m = activation_distance_m
    self.passed_margin_m = passed_margin_m
    self._evaluated_route_id: str | None = None
    self._current_route_id: str | None = None
    self._armed = True
    self._active = RouteTurn.none
    self._last_distance: float | None = None

  def _clear_maneuver(self, rearm: bool = True) -> None:
    if rearm:
      self._armed = True
    self._active = RouteTurn.none
    self._last_distance = None

  def update_from_submaster(self, sm, now: float | None = None, base_desire: int = 0) -> RouteTurnHint:
    """Update from an openpilot SubMaster (or a test double with the same fields)."""
    now = time.monotonic() if now is None else now
    if self._current_route_id is None or sm.updated.get("navRoute", False):
      has_route = bool(sm.seen.get("navRoute", False) and sm.valid.get("navRoute", False))
      self._current_route_id = nav_route_id(sm["navRoute"]) if has_route else None

    instruction = sm["navInstruction"]
    return self.update(
      now=now,
      received_at=sm.recv_time.get("navInstruction", 0.0),
      route_id_value=self._current_route_id,
      instruction_valid=bool(sm.seen.get("navInstruction", False) and sm.valid.get("navInstruction", False)),
      maneuver_type=instruction.maneuverType,
      maneuver_modifier=instruction.maneuverModifier,
      maneuver_distance=instruction.maneuverDistance,
      base_desire=base_desire,
    )

  def update(self, now: float, received_at: float, route_id_value: str | None, instruction_valid: bool,
             maneuver_type: str | None, maneuver_modifier: str | None,
             maneuver_distance: float, base_desire: int = 0) -> RouteTurnHint:
    # A route loss (None) is not a route change: keep the pulse state so the same maneuver does not re-pulse.
    route_changed = route_id_value is not None and self._evaluated_route_id is not None and \
                    route_id_value != self._evaluated_route_id
    if route_id_value is not None:
      self._evaluated_route_id = route_id_value

    if route_changed:
      # Clear for one update so a replaced/recomputed route cannot inherit the old maneuver's pulse.
      self._clear_maneuver(rearm=True)
      return RouteTurnHint()

    fresh = received_at > 0.0 and 0.0 <= now - received_at <= self.stale_s
    if not instruction_valid or not fresh or route_id_value is None:
      # Clearing is required, but do not re-arm: a navigation dropout must not pulse the same maneuver again.
      self._clear_maneuver(rearm=False)
      return RouteTurnHint()

    direction = direction_for_maneuver(maneuver_type, maneuver_modifier)
    distance = float(maneuver_distance)
    if direction == RouteTurn.none or distance < -self.passed_margin_m:
      self._clear_maneuver()
      return RouteTurnHint()

    if self._last_distance is not None and distance > self._last_distance + TURN_MANEUVER_RESET_JUMP_M:
      # The next maneuver is already close enough to skip the old one; treat it as a new maneuver.
      self._clear_maneuver()
    self._last_distance = distance

    if self._active != RouteTurn.none and direction != self._active:
      # The banner changed direction before the old maneuver passed.  Re-evaluate once the new one is in range.
      self._clear_maneuver()

    if self._armed and -self.passed_margin_m <= distance <= self.activation_distance_m:
      self._active = direction
      if base_desire <= 0:
        self._armed = False
        return RouteTurnHint(direction=direction, pulse=direction)
      # Hold the pulse until the driver/lane-change desire is idle instead of spending it this frame.
      return RouteTurnHint(direction=direction)

    return RouteTurnHint(direction=self._active)

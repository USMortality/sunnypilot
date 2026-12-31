"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.navigation.route_turn_intent import (
  NAV_INSTRUCTION_STALE_S, TURN_ACTIVATION_DISTANCE_M, TURN_PASSED_MARGIN_M, RouteTurn, RouteTurnIntent,
  build_desire_input,
)


class FakeSubMaster:
  """The SubMaster surface used by RouteTurnIntent.update_from_submaster."""

  def __init__(self):
    self.updated = {"navRoute": False, "navInstruction": False}
    self.valid = {"navRoute": False, "navInstruction": False}
    self.seen = {"navRoute": False, "navInstruction": False}
    self.recv_time = {"navRoute": 0.0, "navInstruction": 0.0}
    self.data = {
      "navRoute": SimpleNamespace(coordinates=[]),
      "navInstruction": SimpleNamespace(maneuverType="", maneuverModifier="", maneuverDistance=0.0),
    }

  def __getitem__(self, service):
    return self.data[service]

  def new_frame(self):
    self.updated = dict.fromkeys(self.updated, False)

  def set_route(self, coordinates):
    self.data["navRoute"] = SimpleNamespace(
      coordinates=[SimpleNamespace(longitude=lon, latitude=lat) for lon, lat in coordinates])
    self.seen["navRoute"] = True
    self.valid["navRoute"] = True
    self.updated["navRoute"] = True

  def set_instruction(self, maneuver_type, modifier, distance, now):
    self.data["navInstruction"] = SimpleNamespace(
      maneuverType=maneuver_type, maneuverModifier=modifier, maneuverDistance=distance)
    self.seen["navInstruction"] = True
    self.valid["navInstruction"] = True
    self.updated["navInstruction"] = True
    self.recv_time["navInstruction"] = now


class FakeDesireModelInput:
  """The existing rising-edge desire input from ModelState.run, without running the vision model."""

  def __init__(self):
    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)

  def run(self, vec_desire):
    model_input = np.where(vec_desire - self.prev_desire > .99, vec_desire, 0)
    self.prev_desire[:] = vec_desire
    return model_input


def test_route_turn_reaches_model_input_once_and_clears_after_passing():
  """At 20 m/s the 60 m approach plus the 5 m pass margin is a 66 m (3.3 s) activation window."""
  sm = FakeSubMaster()
  intent = RouteTurnIntent()
  model = FakeDesireModelInput()
  sm.set_route([(0.0, 0.0), (0.0, 0.001)])

  pulses = []
  cleared_at = None
  for i in range(200):
    sm.new_frame()
    now = 1000.0 + i * 0.05
    distance = 100.0 - i * 1.0
    sm.set_instruction("turn", "left", distance, now)

    hint = intent.update_from_submaster(sm, now=now, base_desire=log.Desire.none)
    vec_desire = build_desire_input(log.Desire.none, hint, ModelConstants.DESIRE_LEN)
    model_input = model.run(vec_desire)
    if model_input[log.Desire.turnLeft] > .5:
      pulses.append(distance)
    if cleared_at is None and distance < -TURN_PASSED_MARGIN_M and vec_desire[log.Desire.none] > .5:
      cleared_at = distance

  assert len(pulses) == 1
  pulse_distance = pulses[0]
  assert np.isclose(pulse_distance, TURN_ACTIVATION_DISTANCE_M)
  assert np.isclose(cleared_at, -6.0)
  assert np.isclose((pulse_distance - cleared_at) / 20.0, 3.3)


def test_stale_navigation_clears_model_input():
  sm = FakeSubMaster()
  intent = RouteTurnIntent()
  model = FakeDesireModelInput()
  sm.set_route([(0.0, 0.0), (0.0, 0.001)])
  sm.set_instruction("turn", "right", 30.0, now=100.0)

  hint = intent.update_from_submaster(sm, now=100.0, base_desire=log.Desire.none)
  assert model.run(build_desire_input(log.Desire.none, hint, ModelConstants.DESIRE_LEN))[log.Desire.turnRight] > .5

  stale_now = 100.0 + NAV_INSTRUCTION_STALE_S + 0.1
  hint = intent.update_from_submaster(sm, now=stale_now, base_desire=log.Desire.none)
  model_input = model.run(build_desire_input(log.Desire.none, hint, ModelConstants.DESIRE_LEN))
  assert model_input[log.Desire.none] > .5


def test_route_change_mid_maneuver_clears_before_new_route_pulse():
  sm = FakeSubMaster()
  intent = RouteTurnIntent()
  sm.set_route([(0.0, 0.0), (0.0, 0.001)])
  sm.set_instruction("turn", "left", 30.0, now=100.0)
  assert intent.update_from_submaster(sm, now=100.0).pulse == RouteTurn.left

  sm.new_frame()
  sm.set_route([(10.0, 0.0), (10.0, 0.001)])
  sm.set_instruction("turn", "left", 30.0, now=100.05)
  assert intent.update_from_submaster(sm, now=100.05).direction == RouteTurn.none

  sm.new_frame()
  sm.set_instruction("turn", "left", 30.0, now=100.1)
  assert intent.update_from_submaster(sm, now=100.1).pulse == RouteTurn.left


def test_lane_change_desire_is_not_replaced_by_route_turn():
  sm = FakeSubMaster()
  intent = RouteTurnIntent()
  sm.set_route([(0.0, 0.0), (0.0, 0.001)])
  sm.set_instruction("turn", "right", 30.0, now=100.0)

  hint = intent.update_from_submaster(sm, now=100.0, base_desire=log.Desire.laneChangeLeft)
  vec_desire = build_desire_input(log.Desire.laneChangeLeft, hint, ModelConstants.DESIRE_LEN)
  assert int(np.argmax(vec_desire)) == log.Desire.laneChangeLeft

  sm.new_frame()
  sm.set_instruction("turn", "right", 29.0, now=100.05)
  hint = intent.update_from_submaster(sm, now=100.05, base_desire=log.Desire.none)
  vec_desire = build_desire_input(log.Desire.none, hint, ModelConstants.DESIRE_LEN)
  assert int(np.argmax(vec_desire)) == log.Desire.turnRight

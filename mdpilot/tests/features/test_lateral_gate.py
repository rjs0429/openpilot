import unittest  # noqa: TID251

import cereal.messaging as messaging
from cereal import car, log
from openpilot.common.constants import CV
from openpilot.mdpilot.features.lateral_gate.gate import (BLINKER_SUSPEND_FRAMES, LOW_SPEED_LANE_CONFIRM_FRAMES,
                                                          LOW_SPEED_LANE_DROP_FRAMES, create)


def car_params(brand='avante_md', not_car=False):
  CP = car.CarParams.new_message()
  CP.brand = brand
  CP.notCar = not_car
  return CP.as_reader()


def car_state(kph, angle=0., left_blinker=False, right_blinker=False):
  CS = car.CarState.new_message()
  CS.vEgo = kph * CV.KPH_TO_MS
  CS.steeringAngleDeg = angle
  CS.leftBlinker = left_blinker
  CS.rightBlinker = right_blinker
  return CS.as_reader()


def model(prob=0.9, width=3.5, lane_change=False):
  m = messaging.new_message('modelV2').modelV2
  m.laneLineProbs = [prob] * 4
  lines = m.init('laneLines', 4)
  for i, y in enumerate((-width * 1.5, -width / 2, width / 2, width * 1.5)):
    lines[i].y = [y]
  if lane_change:
    m.meta.laneChangeState = log.LaneChangeState.laneChangeStarting
  return m.as_reader()


def run(gate, CS, model_v2, frames):
  out = None
  for _ in range(frames):
    out = gate.allowed(CS, model_v2)
  return out


class TestLateralGate(unittest.TestCase):
  def test_only_for_the_fork_car(self):
    self.assertIsNone(create(car_params('toyota')))
    self.assertIsNotNone(create(car_params()))

  def test_not_a_car_is_never_gated(self):
    gate = create(car_params(not_car=True))
    self.assertTrue(gate.allowed(car_state(10.), model(prob=0.)))

  def test_low_speed_needs_confirmed_lanes(self):
    gate = create(car_params())
    self.assertFalse(run(gate, car_state(10.), model(prob=0.1), 5))
    self.assertFalse(run(gate, car_state(10.), model(), LOW_SPEED_LANE_CONFIRM_FRAMES - 1))
    self.assertTrue(run(gate, car_state(10.), model(), 1))
    self.assertFalse(run(gate, car_state(10.), model(prob=0.1), LOW_SPEED_LANE_DROP_FRAMES))

  def test_implausible_lane_width_is_not_a_lane(self):
    gate = create(car_params())
    self.assertFalse(run(gate, car_state(10.), model(width=5.), 2 * LOW_SPEED_LANE_CONFIRM_FRAMES))

  def test_lane_width_has_hysteresis(self):
    gate = create(car_params())
    self.assertFalse(run(gate, car_state(10.), model(width=2.6), LOW_SPEED_LANE_CONFIRM_FRAMES))
    self.assertTrue(run(gate, car_state(10.), model(width=2.8), LOW_SPEED_LANE_CONFIRM_FRAMES))
    self.assertTrue(run(gate, car_state(10.), model(width=2.6), LOW_SPEED_LANE_DROP_FRAMES))
    self.assertFalse(run(gate, car_state(10.), model(width=2.4), LOW_SPEED_LANE_DROP_FRAMES))
    self.assertFalse(run(gate, car_state(10.), model(width=4.3), LOW_SPEED_LANE_CONFIRM_FRAMES))
    self.assertTrue(run(gate, car_state(10.), model(width=4.1), LOW_SPEED_LANE_CONFIRM_FRAMES))
    self.assertTrue(run(gate, car_state(10.), model(width=4.3), LOW_SPEED_LANE_DROP_FRAMES))
    self.assertFalse(run(gate, car_state(10.), model(width=4.5), LOW_SPEED_LANE_DROP_FRAMES))

  def test_speed_latch_has_hysteresis(self):
    gate = create(car_params())
    self.assertTrue(run(gate, car_state(35.), model(prob=0.), 1))
    self.assertTrue(run(gate, car_state(25.), model(prob=0.), 5))
    self.assertFalse(run(gate, car_state(15.), model(prob=0.), 1))
    self.assertFalse(run(gate, car_state(25.), model(prob=0.), 5))

  def test_slowing_down_with_clear_lanes_keeps_lateral(self):
    gate = create(car_params())
    run(gate, car_state(35.), model(), LOW_SPEED_LANE_CONFIRM_FRAMES)
    self.assertTrue(gate.allowed(car_state(15.), model()))

  def test_sharp_turn_at_low_speed_drops_lateral(self):
    gate = create(car_params())
    self.assertTrue(run(gate, car_state(10.), model(), LOW_SPEED_LANE_CONFIRM_FRAMES))
    self.assertFalse(run(gate, car_state(10., angle=100.), model(), 1))

  def test_sharp_turn_above_low_speed_keeps_lateral(self):
    gate = create(car_params())
    self.assertTrue(run(gate, car_state(35., angle=100.), model(), 5))
    self.assertTrue(run(gate, car_state(25., angle=100.), model(), 5))
    self.assertFalse(run(gate, car_state(15., angle=100.), model(), 1))

  def test_blinker_without_lane_change_suspends(self):
    gate = create(car_params())
    self.assertTrue(run(gate, car_state(50., left_blinker=True), model(), BLINKER_SUSPEND_FRAMES - 1))
    self.assertFalse(run(gate, car_state(50., left_blinker=True), model(), 1))
    self.assertTrue(run(gate, car_state(50., left_blinker=True), model(lane_change=True), 1))
    self.assertTrue(run(gate, car_state(50.), model(), 1))

  def test_hazard_lights_do_not_suspend(self):
    gate = create(car_params())
    hazard = car_state(100., left_blinker=True, right_blinker=True)
    self.assertTrue(run(gate, hazard, model(), 2 * BLINKER_SUSPEND_FRAMES))

  def test_changing_the_blinker_side_keeps_the_suspension(self):
    gate = create(car_params())
    self.assertFalse(run(gate, car_state(30., left_blinker=True), model(), BLINKER_SUSPEND_FRAMES))
    self.assertFalse(run(gate, car_state(30., left_blinker=True, right_blinker=True), model(), 1))
    self.assertFalse(run(gate, car_state(30., right_blinker=True), model(), 1))
    self.assertTrue(run(gate, car_state(30.), model(), LOW_SPEED_LANE_CONFIRM_FRAMES))

import unittest  # noqa: TID251
from unittest import mock  # noqa: TID251

from cereal import car
from openpilot.common.realtime import DT_CTRL
from openpilot.mdpilot import manifest
from openpilot.mdpilot.features.follow_cruise.alerts import CruiseOffAlert, FollowAlerts
from openpilot.mdpilot.features.lateral_gate.alerts import STEERING_OFF_TIME, SteeringOffAlert
from openpilot.mdpilot.upstream.alerts import AudibleAlert

ButtonType = car.CarState.ButtonEvent.Type


def carstate(cancel=False, **kwargs):
  CS = car.CarState.new_message(**kwargs)
  if cancel:
    CS.buttonEvents = [car.CarState.ButtonEvent.new_message(type=ButtonType.cancel, pressed=False)]
  return CS.as_reader()


class TestSteeringOffAlert(unittest.TestCase):
  def setUp(self):
    self.alert = SteeringOffAlert()

  def shown(self, CS, engaged):
    self.alert.update(CS, engaged)
    return bool(self.alert.alerts())

  def test_a_fault_that_ends_steering_asks_the_driver_to_take_over(self):
    for fault in ("steerFaultTemporary", "steerFaultPermanent"):
      with self.subTest(fault=fault):
        self.setUp()
        self.assertTrue(self.shown(carstate(cancel=True, **{fault: True}), engaged=True))
        later = [self.shown(carstate(**{fault: True}), engaged=False) for _ in range(round(2 * STEERING_OFF_TIME / DT_CTRL))]
        self.assertAlmostEqual(STEERING_OFF_TIME, (1 + sum(later)) * DT_CTRL, places=5)

  def test_heard_and_shown_over_the_cruise_alerts(self):
    follow = FollowAlerts()
    cruise = [follow.decel_limit_alert, follow.plan_lost_alert, follow.accel_alert, *CruiseOffAlert().reason_alerts]
    self.assertGreater(self.alert.alert.priority, max(alert.priority for alert in cruise))
    self.assertEqual(AudibleAlert.warningSoft, self.alert.alert.audible_alert)

  def test_stays_until_steering_is_back(self):
    self.assertTrue(self.shown(carstate(cancel=True, steerFaultTemporary=True), engaged=True))
    self.assertTrue(self.shown(carstate(buttonEnable=True), engaged=False))
    self.assertFalse(self.shown(carstate(), engaged=True))

  def test_quiet_without_a_fault_or_when_nothing_was_steering(self):
    for name, CS, engaged in (("driver's cancel", carstate(cancel=True), True),
                              ("fault while off", carstate(steerFaultTemporary=True), False),
                              ("not engaged", carstate(cancel=True, steerFaultTemporary=True), False),
                              ("standstill", carstate(cancel=True, steerFaultTemporary=True, standstill=True), True)):
      with self.subTest(name):
        self.assertFalse(self.shown(CS, engaged))

  def test_runs_only_on_this_car_and_with_the_feature_on(self):
    for brand, on, runs in (("avante_md", True, True), ("toyota", True, False), ("avante_md", False, False)):
      with self.subTest(brand=brand, on=on), mock.patch.dict(manifest.FEATURES, {"lateral_gate": on}):
        self.assertEqual(runs, SteeringOffAlert.create(car.CarParams.new_message(brand=brand).as_reader()) is not None)


if __name__ == "__main__":
  unittest.main()

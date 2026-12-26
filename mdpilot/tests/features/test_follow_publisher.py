import types
import unittest  # noqa: TID251
from dataclasses import fields
from unittest import mock  # noqa: TID251

import cereal.messaging as messaging
from openpilot.mdpilot.features.follow_cruise import publisher
from openpilot.mdpilot.features.follow_cruise.mode import GAP_ASSIST
from openpilot.mdpilot.features.follow_cruise.planner import FollowOutput
from openpilot.mdpilot.tests.features.test_cruise_mode import ModeParams
from openpilot.mdpilot.tests.features.test_follow_planner import Scene, make_cp


class CheckedView(dict):
  def __init__(self, view, healthy):
    super().__init__(view)
    self.healthy = healthy

  def all_checks(self, services):
    return self.healthy and set(services) <= set(self)


class TestFollowPublisher(unittest.TestCase):
  def setUp(self):
    with mock.patch.object(publisher.messaging, "PubMaster"):
      self.publisher = publisher.FollowPublisher.create(make_cp(), ModeParams(GAP_ASSIST))
    self.scene = Scene(v_ego=25., v_cruise=25.)
    self.scene.set_lead(40., 18.)

  def publish(self, healthy=True, frames=1):
    for _ in range(frames):
      self.publisher.publish(CheckedView(self.scene.view(), healthy), types.SimpleNamespace(fcw=False))
    (service, msg), _ = self.publisher.pm.send.call_args
    self.assertEqual('followPlanMD', service)
    return messaging.log_from_bytes(msg.to_bytes())

  def test_every_output_reaches_the_message(self):
    out = FollowOutput(**{f.name: {bool: True, int: 2, float: i + 0.5}[f.type] for i, f in enumerate(fields(FollowOutput))})
    with mock.patch.object(self.publisher.follow, "update", return_value=out):
      msg = self.publish()
    self.assertTrue(msg.valid)
    for name, value in vars(out).items():
      head, *rest = name.split("_")
      self.assertEqual(value, getattr(msg.followPlanMD, head + "".join(w.capitalize() for w in rest)), name)

  def test_unhealthy_inputs_make_an_invalid_plan_and_start_the_planner_over(self):
    self.assertTrue(self.publish(frames=20).followPlanMD.leadValid)
    msg = self.publish(healthy=False)
    self.assertFalse(msg.valid or msg.followPlanMD.active or msg.followPlanMD.coastRequest)
    msg = self.publish()
    self.assertTrue(msg.valid and msg.followPlanMD.active)
    self.assertFalse(msg.followPlanMD.leadValid)

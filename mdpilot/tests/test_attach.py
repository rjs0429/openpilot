"""The fork's features are connected to the upstream processes that carry them."""
import importlib
import types
import unittest  # noqa: TID251
from unittest import mock  # noqa: TID251

from cereal import car
from openpilot.mdpilot import hooks, manifest, processes
from openpilot.mdpilot.features.follow_cruise.alerts import FollowAlerts
from openpilot.mdpilot.features.follow_cruise.card import FollowCard
from openpilot.mdpilot.features.forward_watch.alerts import ForwardWatchAlerts
from openpilot.mdpilot.features.power.constants import OVERRIDES
from openpilot.mdpilot.features.torque_learning import BRANDS
from openpilot.mdpilot.processes import card_md, hardwared, plannerd_md, selfdrived_md, torqued, ui
from openpilot.mdpilot.runtime.guard import Guarded
from openpilot.mdpilot.tests.test_fallback import FakeCar, FakeSelfdriveD


class Recorder:
  """Accepts any call and keeps its name and arguments."""

  def __init__(self, calls, alerts=()):
    self._calls, self._alerts = calls, alerts

  def __getattr__(self, name):
    def method(*args):
      if name == "alerts":
        return self._alerts
      self._calls.append((name, *args))
    return method


class FakePlanner:
  def __init__(self, CP, init_v=0.):
    self.calls = [("init", CP, init_v)]

  def publish(self, sm, pm):
    self.calls.append(("publish", sm, pm))


class TestAttach(unittest.TestCase):
  def test_entries_swap_the_class_and_run_upstream(self):
    for name, attribute in (("card", "Car"), ("plannerd", "LongitudinalPlanner"), ("selfdrived", "SelfdriveD")):
      with self.subTest(name=name), mock.patch.object(hooks, "run_process") as run_process:
        module, features = processes.OVERRIDES[name]
        entry = importlib.import_module(module)
        stock = type(attribute, (), {})
        upstream = types.SimpleNamespace(**{attribute: stock})
        entry.attach(upstream)
        self.assertIsNot(stock, getattr(upstream, attribute))
        self.assertTrue(issubclass(getattr(upstream, attribute), stock))
        entry.main()
        run_process.assert_called_once_with(entry.UPSTREAM, entry.attach, features)

  def test_the_other_entries_change_what_upstream_uses(self):
    from openpilot.selfdrive.ui.mici.onroad import augmented_road_view
    from openpilot.system.hardware import power_monitoring
    stock = augmented_road_view.HudRenderer
    with mock.patch.object(augmented_road_view, "HudRenderer", stock):
      ui.attach(None)
      self.assertIsNot(stock, augmented_road_view.HudRenderer)
      self.assertTrue(issubclass(augmented_road_view.HudRenderer, stock))

    with mock.patch.multiple(power_monitoring, **dict.fromkeys(OVERRIDES)):
      hardwared.attach(None)
      self.assertEqual(OVERRIDES, {name: getattr(power_monitoring, name) for name in OVERRIDES})

    upstream = types.SimpleNamespace(ALLOWED_CARS=["toyota"])
    torqued.attach(upstream)
    self.assertEqual(["toyota", *BRANDS], upstream.ALLOWED_CARS)

  def test_the_command_reaches_the_port_before_upstream_sends(self):
    with mock.patch.object(FollowCard, "create", return_value="follow") as create:
      c = card_md.build(FakeCar)()
    create.assert_called_once_with(c.CP, c.CI)
    self.assertEqual("follow", c.md_follow.obj)

    CC = car.CarControl.new_message().as_reader()
    c.md_follow = Guarded(Recorder(c.calls), "follow_cruise", "card")
    c.state_update()
    c.controls_update("CS", CC)
    self.assertEqual(["state_update", ("update_car_state", "CS"), ("push_command", c.CI), ("controls_update", "CS", CC)], c.calls)

    c.calls.clear()
    c.sm.all_alive = lambda services: services != ['carControl']
    c.controls_update("CS", CC)
    self.assertEqual([("controls_update", "CS", CC)], c.calls)

  def test_the_follow_plan_goes_out_after_the_upstream_plan(self):
    with mock.patch.object(plannerd_md.FollowPublisher, "create", return_value="follow") as create:
      p = plannerd_md.build(FakePlanner)("CP", 3.)
    create.assert_called_once_with("CP")
    self.assertEqual("follow", p.md_follow.obj)

    p.md_follow = Guarded(Recorder(p.calls), "follow_cruise", "plannerd")
    p.publish("sm", "pm")
    self.assertEqual([("init", "CP", 3.), ("publish", "sm", "pm"), ("publish", "sm", p)], p.calls)

  def test_every_alert_is_updated_and_shown(self):
    classes = {"md_follow": "FollowAlerts", "md_cruise_off": "CruiseOffAlert", "md_steering_off": "SteeringOffAlert",
               "md_forward": "ForwardWatchAlerts"}
    for cls in classes.values():
      self.enterContext(mock.patch.object(getattr(selfdrived_md, cls), "create", return_value=cls))
    s = selfdrived_md.build(FakeSelfdriveD)()
    self.assertEqual(classes, {name: getattr(s, name).obj for name in classes})

    calls = []
    for name in (*classes, "md_status"):
      setattr(s, name, Guarded(Recorder(calls, alerts=[name]), "f", "x"))
    s.update_events("CS")
    self.assertCountEqual([("update_events", s.events, "CS"), ("update", "CS"), ("update", "CS", s.enabled), ("update",), ("update",)], calls)
    s.update_alerts("CS")
    self.assertCountEqual([*classes, "md_status"], s.AM.add_many.call_args.args[1])

  def test_the_fork_messages_are_read(self):
    params = mock.Mock(get=lambda *args, **kwargs: None)
    for feature, service, step in ((FollowCard(params), 'followPlanMD', lambda f: f.command()),
                                   (FollowAlerts(), 'followPlanMD', lambda f: f.update_events(mock.Mock(), car.CarState.new_message())),
                                   (ForwardWatchAlerts(params), 'forwardWatchState', lambda f: f.update())):
      with self.subTest(feature=type(feature).__name__):
        self.assertEqual([service], list(feature.sm.services))
        with mock.patch.object(feature.sm, "update") as update:
          for _ in range(100):
            step(feature)
        update.assert_called_with(0)

  def test_the_settings_join_the_page(self):
    from openpilot.mdpilot.ui import toggles

    def extend():
      layout = types.SimpleNamespace(_scroller=mock.Mock(), _refresh_toggles=(("x", "w"),))
      with mock.patch.object(toggles, "BigParamControl") as control, mock.patch.object(toggles, "BigMultiParamToggle") as choice:
        hooks.extend_toggles(layout)
      return layout, control, choice

    layout, control, choice = extend()
    control.assert_called_once_with("forward departure alert", "ForwardWatchEnabled")
    choice.assert_called_once_with("cruise mode", "MdCruiseMode", ["off", "cruise", "gap assist"])
    layout._scroller.add_widgets.assert_called_once_with([control.return_value, choice.return_value])
    self.assertEqual((("x", "w"), ("ForwardWatchEnabled", control.return_value)), layout._refresh_toggles)

    (selectable,), _ = choice.return_value.set_enabled.call_args
    for started in (False, True):
      with mock.patch.object(toggles.ui_state, "started", started):
        self.assertEqual(not started, selectable())

    with mock.patch.dict(manifest.FEATURES, {"follow_cruise": False, "forward_watch": False}):
      layout, _, _ = extend()
    layout._scroller.add_widgets.assert_not_called()
    self.assertEqual((("x", "w"),), layout._refresh_toggles)

  def test_a_failure_in_the_settings_leaves_the_page_stock(self):
    with mock.patch("openpilot.mdpilot.ui.toggles.extend", side_effect=ValueError), mock.patch.object(hooks, "report") as report:
      hooks.extend_toggles("layout")
    report.assert_called_once_with("ui", "toggles")

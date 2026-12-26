from openpilot.mdpilot.features.follow_cruise.alerts import CruiseOffAlert, FollowAlerts
from openpilot.mdpilot.features.forward_watch.alerts import ForwardWatchAlerts
from openpilot.mdpilot.features.lateral_gate.alerts import SteeringOffAlert
from openpilot.mdpilot.runtime.guard import guarded
from openpilot.mdpilot.runtime.status_alert import StatusAlert
from openpilot.mdpilot.upstream.alerts import ET


def build(SelfdriveD):
  class SelfdriveDMd(SelfdriveD):
    def __init__(self, *args, **kwargs):
      super().__init__(*args, **kwargs)
      self.md_follow = guarded(FollowAlerts.create, "follow_cruise", "selfdrived", self.CP)
      self.md_cruise_off = guarded(CruiseOffAlert.create, "follow_cruise", "selfdrived", self.CP)
      self.md_steering_off = guarded(SteeringOffAlert.create, "lateral_gate", "selfdrived", self.CP)
      self.md_forward = guarded(ForwardWatchAlerts.create, "forward_watch", "selfdrived", self.CP)
      self.md_status = guarded(StatusAlert, "status", "selfdrived")

    def _md_events_on(self) -> bool:
      # upstream update_events stops adding events before initialization and in dashcam mode
      return self.initialized and not self.CP.passive

    def update_events(self, CS):
      super().update_events(CS)
      if self._md_events_on():
        self.md_follow.call("update_events", self.events, CS)
        self.md_cruise_off.call("update", CS)
        self.md_steering_off.call("update", CS, self.enabled)
        self.md_forward.call("update")
      self.md_status.call("update")

    def update_alerts(self, CS):
      # The AlertManager keeps alerts by type, so adding these before upstream's own changes nothing else.
      alerts = []
      if self._md_events_on():
        alerts += [*self.md_forward.call("alerts", default=[]), *self.md_steering_off.call("alerts", default=[])]
        # Of equal priority, the later alert wins: these wait while upstream warns that steering is about to end.
        if ET.SOFT_DISABLE not in self.state_machine.current_alert_types:
          alerts += [*self.md_follow.call("alerts", default=[]), *self.md_cruise_off.call("alerts", default=[])]
      alerts += self.md_status.call("alerts", default=[])
      self.AM.add_many(self.sm.frame, alerts)
      super().update_alerts(CS)

  return SelfdriveDMd

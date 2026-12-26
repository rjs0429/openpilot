"""Runs inside selfdrived: asks the driver to take over when a fault ends steering on the move. The port reports every
end of steering as the driver's cancel, which upstream announces with the disengage chime alone."""
from openpilot.mdpilot import manifest
from openpilot.mdpilot.upstream import DT_CTRL, car
from openpilot.mdpilot.upstream.alerts import AlertSize, AlertStatus, AudibleAlert, Priority, VisualAlert, is_mici, permanent_alert

STEERING_OFF_TIME = 2.0
ButtonType = car.CarState.ButtonEvent.Type


class SteeringOffAlert:
  @classmethod
  def create(cls, CP):
    return cls() if manifest.enabled("lateral_gate") and CP.brand == manifest.BRAND else None

  def __init__(self):
    self.frames = 0
    self.alert = permanent_alert("steeringOffMD", ("take control", "steering unavailable") if is_mici() else
                                 ("Take Control", "Steering Unavailable"), AlertStatus.userPrompt, AlertSize.mid,
                                 Priority.HIGH, VisualAlert.none, AudibleAlert.warningSoft, 0.)

  def update(self, CS, engaged: bool) -> None:
    canceled = any(b.type == ButtonType.cancel for b in CS.buttonEvents)
    if engaged and canceled and (CS.steerFaultTemporary or CS.steerFaultPermanent) and not CS.standstill:
      self.frames = round(STEERING_OFF_TIME / DT_CTRL)
    elif engaged:
      self.frames = 0
    elif self.frames > 0:
      self.frames -= 1

  def alerts(self) -> list:
    return [self.alert] if self.frames > 0 else []

from openpilot.mdpilot.manifest import switched_off
from openpilot.mdpilot.runtime.health import read_status
from openpilot.mdpilot.upstream import Params
from openpilot.mdpilot.upstream.alerts import AlertSize, AlertStatus, AudibleAlert, Priority, VisualAlert, is_mici, permanent_alert

CHECK_EVERY = 100  # control frames
ANNOUNCE_CHECKS = 4
MAX_TEXT = 40


class StatusAlert:
  """Tells the driver which fork features a failure switched off: with a sound when the list changes, then quietly."""

  def __init__(self, params=None):
    self.params = params if params is not None else Params()
    self.frame = 0
    self.off: list[str] = []
    self.checks_unchanged = 0
    self.alert = None

  def update(self) -> None:
    if self.frame % CHECK_EVERY == 0:
      # The manager sets up the processes before it clears the recorded status, so its own switch-offs are read apart.
      off = sorted(read_status(self.params).keys() | switched_off())
      self.checks_unchanged = self.checks_unchanged + 1 if off == self.off else 0
      self.off = off
      self.alert = None
      if off:
        title = "md features off" if is_mici() else "MD Features Off"
        names = ", ".join(off)
        if len(names) > MAX_TEXT:
          names = names[:MAX_TEXT - 3] + "..."
        announced = self.checks_unchanged >= ANNOUNCE_CHECKS
        self.alert = permanent_alert("mdpilotStatus", (title, names),
                                     AlertStatus.normal if announced else AlertStatus.userPrompt, AlertSize.mid,
                                     Priority.LOWER if announced else Priority.LOW, VisualAlert.none,
                                     AudibleAlert.none if announced else AudibleAlert.prompt, 0.)
    self.frame += 1

  def alerts(self) -> list:
    return [self.alert] if self.alert is not None else []

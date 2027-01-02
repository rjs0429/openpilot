"""Everything the fork assumes about upstream, as checks. tests/test_contract.py runs them all; run it first after
every upstream sync. Each failure names what upstream changed; fix the matching module in upstream/ or processes/."""
import ast
import importlib
import inspect
import os
import textwrap
from types import SimpleNamespace

from openpilot.mdpilot.manifest import repo_root

REPO = repo_root()

# upstream module -> class its main() builds by global name, which processes/ swaps for a subclass
CLASS_SWAPS = {
  "openpilot.selfdrive.car.card": "Car",
  "openpilot.selfdrive.controls.plannerd": "LongitudinalPlanner",
  "openpilot.selfdrive.selfdrived.selfdrived": "SelfdriveD",
}

# upstream module -> class it builds by global name while the UI lays out, which processes/ui.py swaps for a subclass
UI_CLASS_SWAPS = {
  "openpilot.selfdrive.ui.mici.onroad.augmented_road_view": ("HudRenderer", "AugmentedRoadView.__init__"),
}

# (module, class, method, parameters) the fork overrides or calls
METHODS = (
  ("openpilot.selfdrive.car.card", "Car", "state_update", ["self"]),
  ("openpilot.selfdrive.car.card", "Car", "controls_update", ["self", "CS", "CC"]),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD", "update_events", ["self", "CS"]),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD", "update_alerts", ["self", "CS"]),
  ("openpilot.selfdrive.controls.lib.longitudinal_planner", "LongitudinalPlanner", "publish", ["self", "sm", "pm"]),
  ("openpilot.selfdrive.selfdrived.alertmanager", "AlertManager", "add_many", ["self", "frame", "alerts"]),
  ("openpilot.selfdrive.selfdrived.events", "Alert", "__init__", ["self", "alert_text_1", "alert_text_2", "alert_status",
   "alert_size", "priority", "visual_alert", "audible_alert", "duration", "creation_delay"]),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer", "_update_state", ["self"]),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer", "_draw_set_speed", ["self", "rect"]),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer", "drawing_top_icons", ["self"]),
)

# (module, function or class.method, text its source must contain)
SOURCES = (
  ("openpilot.mdpilot.upstream", "messaging.SubMaster.update", "self.update_msgs(time.monotonic(), msgs)"),
  ("openpilot.mdpilot.upstream", "messaging.SubMaster.update_msgs", "self.recv_time[s] = cur_time"),
  ("openpilot.selfdrive.car.card", "Car.__init__", "messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'])"),
  ("openpilot.selfdrive.car.card", "Car.controls_update", "self.sm.all_alive(['carControl'])"),
  ("openpilot.selfdrive.car.card", "Car.controls_update", "self.CI.apply("),
  ("openpilot.selfdrive.car.card", "Car.step", "CS, RD = self.state_update()"),
  ("openpilot.selfdrive.controls.lib.desire_helper", "DesireHelper.update", "v_ego < LANE_CHANGE_SPEED_MIN"),
  ("openpilot.selfdrive.selfdrived.alertmanager", "AlertManager.process_alerts",
   "(v.alert.priority, v.start_frame) > (ae.alert.priority, ae.start_frame)"),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.publish_selfdriveState",
   "if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events.names != self.events_prev):"),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.update_alerts", "self.state_machine.current_alert_types"),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.update_alerts", "self.AM.add_many(self.sm.frame"),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.update_alerts", "self.AM.process_alerts("),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.step", "self.update_events(CS)"),
  ("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.step",
   "self.enabled, self.active = self.state_machine.update(self.events)"),
  ("openpilot.selfdrive.controls.plannerd", "main", "longitudinal_planner.publish(sm, pm)"),
  ("openpilot.selfdrive.locationd.torqued", "TorqueEstimator.__init__", "CP.brand in ALLOWED_CARS"),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._update_state", "car_state.vCruiseCluster"),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._update_state", "self.set_speed ="),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._update_state", "self.is_cruise_set ="),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._draw_set_speed", "self._set_speed_changed_time"),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._draw_set_speed", "self._engaged"),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._draw_set_speed", "set_speed = self.set_speed"),
  ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer._render", "self._draw_set_speed(rect)"),
  ("openpilot.selfdrive.ui.mici.onroad.alert_renderer", "AlertRenderer._draw_text",
   "elif len(alert_text1) <= 16:\n      can_draw_second_line = True"),
)

# processes the fork replaces by name
PROCESSES = ("card", "plannerd", "selfdrived", "torqued", "hardwared", "ui")

# processes the features need while this car drives
ONROAD_PROCESSES = ("card", "controlsd", "modeld", "plannerd", "radard", "selfdrived", "hardwared", "soundd", "ui")

# upstream parameters the fork reads
PARAMS = ("LateralManeuverMode",)

# sounds the fork's alerts use -> times each one plays, None to repeat while the alert shows
SOUNDS = {"prompt": 1, "promptRepeat": None, "warningSoft": None}

# services the fork subscribes to or publishes
SERVICES = ("carState", "carControl", "radarState", "modelV2", "driverMonitoringState", "followPlanMD", "forwardWatchState")

# services the follow planner reads from plannerd's own SubMaster
PLANNERD_SERVICES = ("carState", "carControl", "radarState", "modelV2", "selfdriveState")

# (schema struct path, fields the fork reads or writes)
FIELDS = (
  ("car.CarParams", ("brand", "notCar")),
  ("car.CarState", ("vEgo", "vEgoCluster", "aEgo", "standstill", "gearShifter", "leftBlinker", "rightBlinker",
                    "steeringAngleDeg", "vCruise", "vCruiseCluster", "cruiseState", "doorOpen", "seatbeltUnlatched",
                    "parkingBrake", "steerFaultTemporary", "steerFaultPermanent", "canValid", "buttonEvents",
                    "buttonEnable")),
  ("car.CarState.CruiseState", ("speed", "speedCluster")),
  ("car.CarControl", ("orientationNED", "latActive")),
  ("log.RadarState", ("leadOne",)),
  ("log.SelfdriveState", ("personality",)),
  ("log.RadarState.LeadData", ("status", "dRel", "vLead", "vLeadK", "yRel", "modelProb")),
  ("log.ModelDataV2", ("laneLines", "laneLineProbs", "meta", "action", "confidence")),
  ("log.XYZTData", ("y",)),
  ("log.ModelDataV2.MetaData", ("laneChangeState",)),
  ("log.ModelDataV2.Action", ("shouldStop",)),
  ("log.DriverMonitoringState", ("visionPolicyState",)),
  ("log.DriverMonitoringState.VisionPolicyState", ("faceDetected", "isDistracted")),
)

# (schema enum path, values the fork uses)
ENUMS = (
  ("car.CarState.GearShifter", ("park", "reverse", "drive", "sport")),
  ("car.CarState.ButtonEvent.Type", ("cancel",)),
  ("log.ModelDataV2.ConfidenceClass", ("green", "yellow")),
  ("log.LaneChangeState", ("off",)),
)

# SelfdriveD.update_events returns early on these conditions; SelfdriveDMd skips the fork events on the same ones
EVENT_EARLY_RETURNS = ("not self.initialized", "self.CP.passive")

POWER_MONITORING = "openpilot.system.hardware.power_monitoring"
TOGGLES_FILE = "selfdrive/ui/mici/layouts/settings/toggles.py"
TOGGLES_TEXT = ("self._scroller.add_widgets(", "self._refresh_toggles = (", "for key, item in self._refresh_toggles:")


def _attr(obj, dotted: str):
  for part in dotted.split("."):
    obj = getattr(obj, part)
  return obj


def check_imports() -> None:
  for name in ("openpilot.mdpilot.upstream", "openpilot.mdpilot.upstream.planner", "openpilot.mdpilot.upstream.alerts",
               "openpilot.mdpilot.upstream.ui", *UI_CLASS_SWAPS):
    importlib.import_module(name)


def check_class_swaps() -> None:
  for module, cls in CLASS_SWAPS.items():
    mod = importlib.import_module(module)
    assert inspect.isclass(getattr(mod, cls, None)), f"{module} no longer defines {cls}"
    assert cls in mod.main.__code__.co_names, f"{module}.main() no longer builds {cls} by its global name"
  for module, (cls, builder) in UI_CLASS_SWAPS.items():
    mod = importlib.import_module(module)
    assert inspect.isclass(getattr(mod, cls, None)), f"{module} no longer imports {cls}"
    assert f"{cls}()" in inspect.getsource(_attr(mod, builder)), f"{module}.{builder} no longer builds {cls} by its global name"


def check_methods() -> None:
  for module, cls, method, params in METHODS:
    fn = getattr(getattr(importlib.import_module(module), cls), method, None)
    assert fn is not None, f"{module}.{cls}.{method} is gone"
    got = list(inspect.signature(fn).parameters)
    assert got == params, f"{module}.{cls}.{method} takes {got}, the fork expects {params}"


def check_sources() -> None:
  for module, dotted, text in SOURCES:
    src = inspect.getsource(_attr(importlib.import_module(module), dotted))
    assert text in src, f"{module}.{dotted} no longer contains {text!r}"


def check_processes() -> None:
  from openpilot.mdpilot import manifest, processes
  from openpilot.system.manager import process_config
  from openpilot.system.manager.process import PythonProcess
  assert "module" in inspect.signature(PythonProcess.__init__).parameters, "PythonProcess no longer takes a module"
  managed = process_config.managed_processes
  missing = [name for name in PROCESSES if name not in managed]
  assert not missing, f"upstream no longer has the processes {missing}"
  off = os.environ.get(manifest.OFF_ENV)
  assert not off, f"process_config switched off {off}: a fork process entry could not be set up"
  for name, (entry, features) in processes.OVERRIDES.items():
    if not any(manifest.FEATURES.get(f) for f in features):
      continue
    processes._check(managed[name], (entry, features))
    stock = getattr(managed[name], "stock_module", None)
    assert stock is not None, f"{name} was not attached"
    upstream = importlib.import_module(entry).UPSTREAM
    assert stock.removeprefix("openpilot.") == upstream.removeprefix("openpilot."), \
      f"upstream runs {name} from {stock}, the fork attaches to {upstream}"


def check_onroad_processes() -> None:
  from opendbc.car.avante_md.interface import CarInterface
  from openpilot.system.manager.process_config import managed_processes
  CP = CarInterface.get_non_essential_params("AVANTE_MD_2012")
  no_params = SimpleNamespace(get_bool=lambda key: False)
  procs = [managed_processes[name] for name in ONROAD_PROCESSES]
  stopped = [p.name for p in procs if not (p.enabled and p.should_run(True, no_params, CP))]
  assert not stopped, f"upstream no longer runs {stopped} while this car drives"


def check_params() -> None:
  from openpilot.common.params import Params
  missing = [key for key in PARAMS if key.encode() not in Params().all_keys()]
  assert not missing, f"upstream no longer has the parameters {missing}"


def _function_ast(module: str, dotted: str) -> ast.AST:
  return ast.parse(textwrap.dedent(inspect.getsource(_attr(importlib.import_module(module), dotted))))


def check_plannerd_services() -> None:
  tree = _function_ast("openpilot.selfdrive.controls.plannerd", "main")
  calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func).endswith("SubMaster")]
  assert calls and isinstance(calls[0].args[0], ast.List), "plannerd no longer builds a SubMaster from a list"
  subscribed = {e.value for e in calls[0].args[0].elts if isinstance(e, ast.Constant)}
  missing = [s for s in PLANNERD_SERVICES if s not in subscribed]
  assert not missing, f"plannerd no longer subscribes to {missing}"


def check_event_early_returns() -> None:
  tree = _function_ast("openpilot.selfdrive.selfdrived.selfdrived", "SelfdriveD.update_events")
  returns = {ast.unparse(n.test) for n in ast.walk(tree)
             if isinstance(n, ast.If) and n.body and isinstance(n.body[-1], ast.Return)}
  missing = [c for c in EVENT_EARLY_RETURNS if c not in returns]
  assert not missing, f"SelfdriveD.update_events no longer returns early on {missing}"


def check_enums() -> None:
  from cereal import car, log
  from openpilot.common.realtime import Priority
  roots = {"car": car, "log": log}
  for path, values in ENUMS:
    root, *rest = path.split(".")
    have = set(_attr(roots[root], ".".join(rest)).schema.enumerants)
    missing = [v for v in values if v not in have]
    assert not missing, f"{path} lost {missing}"
  assert hasattr(Priority, "CTRL_LOW"), "realtime Priority.CTRL_LOW is gone"


def check_alerts() -> None:
  from openpilot.selfdrive.selfdrived.events import ET, EVENTS, EventName
  assert hasattr(EventName, "fcw"), "EventName.fcw is gone"
  assert ET.PERMANENT == "permanent", "ET.PERMANENT changed"
  assert ET.PERMANENT in EVENTS[EventName.fcw], "the collision warning no longer shows while openpilot is off"
  assert hasattr(ET, "SOFT_DISABLE"), "ET.SOFT_DISABLE is gone"


def check_canceled_fault() -> None:
  from openpilot.selfdrive.selfdrived.events import ET, Events, EventName
  from openpilot.selfdrive.selfdrived.state import State, StateMachine
  state_machine, events = StateMachine(), Events()
  state_machine.state = State.enabled
  events.add(EventName.buttonCancel)
  events.add(EventName.steerTempUnavailable)
  state_machine.update(events)
  shown = state_machine.current_alert_types
  assert shown == [ET.PERMANENT, ET.USER_DISABLE], f"upstream now shows {shown} for a fault with a cancel, see SteeringOffAlert"


def check_silent_selfdrived() -> None:
  from openpilot.mdpilot.processes.card_md import SELFDRIVED_TIMEOUT
  from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME
  from openpilot.selfdrive.ui import soundd
  from openpilot.selfdrive.ui.mici.onroad import alert_renderer
  warned = max(soundd.SELFDRIVE_STATE_TIMEOUT, alert_renderer.SELFDRIVE_STATE_TIMEOUT)
  # The last onroadEvents can be a second older than the selfdriveState the warning counts from.
  assert warned + 1 + SOFT_DISABLE_TIME <= SELFDRIVED_TIMEOUT < warned + 2 * SOFT_DISABLE_TIME, \
    f"upstream warns after {warned} s without selfdrived, card ends steering after {SELFDRIVED_TIMEOUT} s"


def check_sounds() -> None:
  from openpilot.mdpilot.upstream.alerts import AudibleAlert
  from openpilot.selfdrive.ui.soundd import sound_list
  plays = {name: sound_list[getattr(AudibleAlert, name)][1] for name in SOUNDS}
  assert plays == SOUNDS, f"the alert sounds now play {plays} times, the fork expects {SOUNDS}"


def check_lead() -> None:
  from cereal import log
  from openpilot.mdpilot.upstream import lead_present
  from openpilot.selfdrive.controls import radard
  car_ahead = SimpleNamespace(x=[30.], y=[-2.], v=[8.], a=[0.])
  lead, unsure = (log.RadarState.LeadData.new_message(**radard.get_lead(10., True, {}, car_ahead, 10., prob))
                  for prob in (0.6, 0.5))
  assert lead_present(lead) and not lead_present(unsure), "radard no longer takes a lead from probability 0.5 up"
  got = {name: round(getattr(lead, name), 3) for name in ("dRel", "yRel", "vLead", "vLeadK")}
  want = {"dRel": 30. - radard.RADAR_TO_CAMERA, "yRel": 2., "vLead": 8., "vLeadK": 8.}
  assert got == want, f"a car 30 m ahead, 2 m to the left, at 8 m/s is now {got}, the fork expects {want}"


def check_radar() -> None:
  from opendbc.car.avante_md.interface import CarInterface
  RI = CarInterface.RadarInterface(CarInterface.get_non_essential_params("AVANTE_MD_2012"))
  sent = sum(RI.update([]) is not None for _ in range(100))
  assert sent == 20, f"a car without a radar now publishes radar data {sent} times a second, radard expects 20"


def check_services() -> None:
  from cereal.services import SERVICE_LIST
  missing = [s for s in SERVICES if s not in SERVICE_LIST]
  assert not missing, f"services missing: {missing}"


def check_fields() -> None:
  from cereal import car, log
  roots = {"car": car, "log": log}
  for path, fields in FIELDS:
    root, *rest = path.split(".")
    struct = _attr(roots[root], ".".join(rest))
    have = set(struct.schema.fields)
    missing = [f for f in fields if f not in have]
    assert not missing, f"{path} lost the fields {missing}"


def check_planner() -> None:
  from opendbc.car.avante_md.interface import CarInterface
  from openpilot.mdpilot.upstream import planner
  CP = CarInterface.get_non_essential_params("AVANTE_MD_2012").as_reader()
  from cereal import log
  lp = planner.LongitudinalPlanner(CP)
  assert isinstance(planner.fcw(lp), bool)
  for personality in log.LongitudinalPersonality.schema.enumerants.values():
    assert planner.follow_time(personality) > 0.


def check_car_controller() -> None:
  from opendbc.car.avante_md.interface import CarInterface
  CI = CarInterface(CarInterface.get_non_essential_params("AVANTE_MD_2012"))
  for method in ("set_follow_command", "set_cruise_enabled", "cruise_display_kph"):
    assert callable(getattr(CI.CC, method, None)), f"the car port controller has no {method}"


def check_power_monitoring() -> None:
  from openpilot.mdpilot.features.power.constants import OVERRIDES
  pm = importlib.import_module(POWER_MONITORING)
  missing = [name for name in OVERRIDES if not hasattr(pm, name)]
  assert not missing, f"power_monitoring no longer defines {missing}"
  src = inspect.getsource(pm.PowerMonitoring.should_shutdown)
  unread = [name for name in OVERRIDES if name not in src]
  assert not unread, f"PowerMonitoring.should_shutdown no longer reads {unread}"


def check_torqued() -> None:
  torqued = importlib.import_module("openpilot.selfdrive.locationd.torqued")
  assert isinstance(torqued.ALLOWED_CARS, list), "torqued.ALLOWED_CARS is no longer a list"


def check_toggles() -> None:
  path = REPO / TOGGLES_FILE
  if not path.exists():
    path = REPO / "openpilot" / TOGGLES_FILE
  src = path.read_text()
  missing = [text for text in TOGGLES_TEXT if text not in src]
  assert not missing, f"{TOGGLES_FILE} no longer has {missing}"
  from openpilot.mdpilot.upstream.ui import BigMultiParamToggle, BigParamControl
  inspect.signature(BigParamControl).bind("title", "param")
  inspect.signature(BigMultiParamToggle).bind("title", "param", ["option"])


CHECKS = (check_imports, check_class_swaps, check_methods, check_sources, check_processes, check_onroad_processes,
          check_params, check_plannerd_services, check_event_early_returns, check_services, check_fields, check_enums,
          check_planner, check_lead, check_radar, check_car_controller, check_power_monitoring, check_torqued,
          check_toggles, check_alerts, check_canceled_fault, check_silent_selfdrived, check_sounds)

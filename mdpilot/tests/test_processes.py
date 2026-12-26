import ast
import importlib.util
import re
import types
import unittest  # noqa: TID251
from pathlib import Path
from unittest import mock  # noqa: TID251

from cereal.services import SERVICE_LIST
from openpilot.mdpilot import manifest, processes
from openpilot.system.manager.process import PythonProcess


ALL_ON = dict.fromkeys(manifest.FEATURES, True)
# process -> the module that subscribes for it, where that is not its entry
SUBSCRIBERS = {"ui": "openpilot.selfdrive.ui.ui_state", "forwardwatchd": "openpilot.mdpilot.features.forward_watch.daemon"}


def reads(p, service: str) -> bool:
  if p.name == "loggerd":
    return SERVICE_LIST[service].should_log
  module = SUBSCRIBERS.get(p.name) or getattr(p, "stock_module", getattr(p, "module", None))
  if module is None:
    return False
  spec = importlib.util.find_spec("openpilot." + module.removeprefix("openpilot."))
  calls = [n for n in ast.walk(ast.parse(Path(spec.origin).read_text())) if isinstance(n, ast.Call)]
  return any(isinstance(arg, ast.Constant) and arg.value == service
             for call in calls if ast.unparse(call.func).endswith(("SubMaster", "sub_sock")) for arg in ast.walk(call))


def upstream_procs():
  cond = lambda started, params, CP: started  # noqa: E731
  return [PythonProcess(name, f"selfdrive.fake.{name}", cond) for name in (*processes.OVERRIDES, "radard")], cond


class TestProcesses(unittest.TestCase):
  def test_overrides_keep_upstream_conditions(self):
    procs, cond = upstream_procs()
    with mock.patch.dict(manifest.FEATURES, ALL_ON):
      out = {p.name: p for p in processes.apply(procs)}
    for name, (module, _) in processes.OVERRIDES.items():
      self.assertEqual(module, out[name].module)
      self.assertIs(cond, out[name].should_run)
    self.assertEqual("selfdrive.fake.radard", out["radard"].module)
    self.assertTrue("forwardwatchd" in out)

  def test_upstream_entries_are_not_modified_in_place(self):
    procs, _ = upstream_procs()
    processes.apply(procs)
    self.assertTrue(all(p.module.startswith("selfdrive.fake.") for p in procs))

  def test_switched_off_feature_is_not_attached(self):
    procs, _ = upstream_procs()
    with mock.patch.dict(manifest.FEATURES, {"power": False, "forward_watch": False}):
      out = {p.name: p for p in processes.apply(procs)}
    self.assertEqual("selfdrive.fake.hardwared", out["hardwared"].module)
    self.assertNotIn("forwardwatchd", out)
    self.assertEqual(processes.OVERRIDES["selfdrived"][0], out["selfdrived"].module)

  def test_manager_runs_the_fork_entries(self):
    from openpilot.system.manager.process_config import managed_processes
    for name, (module, features) in processes.OVERRIDES.items():
      if any(manifest.enabled(f) for f in features):
        self.assertEqual(module, managed_processes[name].module)
      else:
        self.assertNotEqual(module, managed_processes[name].module)
    self.assertEqual("openpilot.mdpilot.processes.forwardwatchd", managed_processes["forwardwatchd"].module)

  def test_forwardwatchd_runs_onroad_in_a_car(self):
    params = types.SimpleNamespace(get_bool=lambda key: False)
    for started, not_car, runs in ((True, False, True), (False, False, False), (True, True, False)):
      with self.subTest(started=started, not_car=not_car):
        self.assertEqual(runs, processes.runs_forwardwatchd(started, params, types.SimpleNamespace(notCar=not_car)))

  def test_msgq_has_room_for_every_car_state_reader(self):
    from openpilot.system.manager.process_config import procs
    header = (manifest.repo_root() / "msgq_repo/msgq/msgq.h").read_text()
    room = int(re.search(r"#define NUM_READERS (\d+)", header).group(1))
    for mode in ("", "LateralManeuverMode", "LongitudinalManeuverMode", "JoystickDebugMode"):
      params = types.SimpleNamespace(get_bool=lambda key, mode=mode: key == mode)
      readers = [p.name for p in procs if reads(p, "carState") and p.should_run(True, params, types.SimpleNamespace(notCar=False))]
      with self.subTest(mode=mode):
        self.assertLessEqual({"selfdrived", "loggerd", "ui"}, set(readers))
        self.assertLessEqual(len(readers), room, readers)

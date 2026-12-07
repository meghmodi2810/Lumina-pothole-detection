import ast
import os
import time
import types
import unittest


def _load_thermal_helper():
    app_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "app.py")
    with open(app_path, "r", encoding="utf-8") as fh:
        source = fh.read()
    tree = ast.parse(source, filename=app_path)
    target_node = None
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "_get_ai_loop_interval":
            target_node = node
            break
    if target_node is None:
        raise AssertionError("_get_ai_loop_interval not found in app.py")

    mod = types.ModuleType("thermal_eval")
    mod.__dict__["time"] = time
    mod.__dict__["_last_stream_view_time"] = 0.0
    mod.__dict__["_client_connected"] = False
    mod.__dict__["is_drive_engaged"] = False
    mod.__dict__["active_drive_mode"] = "manual"
    mod.__dict__["motor"] = None
    mod.__dict__["auto_driver"] = None
    mod.__dict__["get_pi_cpu_temp"] = lambda: 45.0

    code_obj = compile(ast.Module(body=[target_node], type_ignores=[]), app_path, "exec")
    exec(code_obj, mod.__dict__)
    return mod


class TestThermalThrottle(unittest.TestCase):
    def setUp(self):
        self.mod = _load_thermal_helper()

    def test_idle_parked_skips_ai_inference(self):
        should_run, sleep_sec = self.mod._get_ai_loop_interval()
        self.assertFalse(should_run)
        self.assertEqual(sleep_sec, 0.50)

    def test_high_cpu_temperature_activates_thermal_throttle(self):
        self.mod.get_pi_cpu_temp = lambda: 73.5
        self.mod._client_connected = True
        should_run, sleep_sec = self.mod._get_ai_loop_interval()
        self.assertTrue(should_run)
        self.assertEqual(sleep_sec, 0.90)

    def test_autonomous_engaged_uses_fast_cadence(self):
        self.mod._client_connected = True
        self.mod.active_drive_mode = "autonomous"
        self.mod.is_drive_engaged = True
        should_run, sleep_sec = self.mod._get_ai_loop_interval()
        self.assertTrue(should_run)
        self.assertEqual(sleep_sec, 0.12)

    def test_streaming_or_manual_driving_uses_moderate_cadence(self):
        self.mod._last_stream_view_time = time.time()
        should_run, sleep_sec = self.mod._get_ai_loop_interval()
        self.assertTrue(should_run)
        self.assertEqual(sleep_sec, 0.25)

    def test_connected_but_parked_no_stream_uses_slow_heartbeat_cadence(self):
        self.mod._client_connected = True
        should_run, sleep_sec = self.mod._get_ai_loop_interval()
        self.assertTrue(should_run)
        self.assertEqual(sleep_sec, 1.20)


if __name__ == "__main__":
    unittest.main()

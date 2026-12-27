"""Only loopback simulated devices are used for these transport and API checks."""

import json
import unittest
from http.client import HTTPConnection
from threading import Thread
from time import monotonic, sleep
from unittest.mock import Mock, patch

from mddriver.config import RobotConfig
from mddriver.modbus import ModbusClient, ModbusError
from mddriver.robot import RobotController
from mddriver.web import WebServer
from tests.modbus_peer import FlexivSimulator


class IoReadOnlyTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch("mddriver.modbus.sleep"))
        self.enterContext(patch("mddriver.web.FEEDBACK_INTERVAL", 0.1))
        peer = self.enterContext(FlexivSimulator())
        self.config = RobotConfig(host="127.0.0.1", port=peer.port)
        self.model = peer.model
        self.model.vision_bits.update({21, 32, 33})
        self.model.plan_id = 15
        self.model.progress = (3, 0, 2, 5, 4, 3, 2, -1)

    def start(self):
        self.controller = RobotController(self.config, io_read_only=True)
        self.server = self.enterContext(WebServer(0, self.controller, allow_start=True, managed=True))
        thread = Thread(target=self.server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 5)
        self.addCleanup(self.server.shutdown)

    def request(self, path, method="GET"):
        conn = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            conn.request(method, path)
            response = conn.getresponse()
            data = response.read()
            return response.status, json.loads(data) if response.getheader("Content-Type", "").startswith(
                "application/json"
            ) else data.decode()
        finally:
            conn.close()

    def wait_for(self, ready):
        deadline = monotonic() + 4
        while monotonic() < deadline:
            status, result = self.request("/api/job-progress")
            self.assertEqual(status, 200)
            if ready(result):
                return result
            sleep(0.025)
        self.fail(str(result))

    def test_observe_idle_running_paused_and_stop_without_handshakes(self):
        self.start()
        idle = self.wait_for(lambda r: r["sample"])
        self.assertTrue(idle["enabled"] and idle["read_only"])
        self.assertIsNone(idle["job_progress"])
        self.assertEqual(list(idle["sample"]["outputs"].values()), list(self.model.progress))
        self.assertEqual(self.request("/api/status")[1]["status"]["plan_id"], 15)
        self.model._running_until = monotonic() + 60
        job = self.wait_for(lambda r: r["job_progress"])["job_progress"]
        self.assertEqual((job["program_id"], job["io"], job["point"], job["action_index"]), (15, [3, 0, 2], 1, 2))
        self.model.plan_id = 17
        board = self.wait_for(lambda r: r["sample"] and r["sample"]["plan_id"] == 17)["job_progress"]
        self.assertEqual(board["finished"], [6])
        self.assertEqual(board["passed"], [])
        self.model.progress = (3, 0, 2, 5, 4, 3, 2, 1)
        self.model.paused = True
        self.model.plan_id = 16
        rail = self.wait_for(lambda r: r["sample"] and r["sample"]["plan_id"] == 16)["job_progress"]
        self.assertEqual((rail["phase"], rail["point"]), ("paused", 3))
        self.model.paused = False
        self.model._running_until = None
        self.wait_for(lambda r: r["sample"] and r["job_progress"] is None)
        self.assertEqual(set(self.model.reads), {(3, 202, 46)})
        self.assertEqual(self.model.write_log, [])

    def test_monitor_in_control_mode_does_not_own_control_progress(self):
        self.model._running_until = monotonic() + 60
        self.model.vision_bits.clear()
        controller = RobotController(self.config)
        with WebServer(0, controller, allow_start=True, managed=True, job_progress=True) as server:
            self.assertTrue(server.connection.allow_start)
            self.assertFalse(server.progress_payload(monitor=True)["connected"])
            controller.connect()
            server._keep_robot_once()
            data = server.progress_payload(monitor=True)
            self.assertTrue(data["connected"])
            self.assertFalse(data["read_only"])
            self.assertEqual(data["job_progress"]["point"], 1)
            self.assertIsNone(server.progress_payload()["job_progress"])
            self.assertEqual(self.model.write_log, [])

    def test_fail_closed_at_http_and_transport(self):
        self.start()
        self.wait_for(lambda r: r["sample"])
        self.assertIsNone(self.server.e350)
        self.assertTrue(self.request("/api/tasks")[1]["paused"])
        self.assertFalse(self.request("/api/config")[1]["manual_write_allowed"])
        self.assertFalse(self.request("/api/config")[1]["start_allowed"])
        for path in (
            "/api/connection",
            "/api/tasks",
            "/api/robot/control",
            "/api/agv/navigate",
            "/api/write",
            "/api/programs/start",
            "/e350/api/start",
            "/api/v1/vision-tasks",
        ):
            self.assertEqual(self.request(path, "POST")[0], 403, path)
        tasks = self.request("/tasks")[1]
        self.assertIn("data-io-read-only", tasks)
        self.assertIn('id="program-form"', tasks)
        self.assertIn('href="/monitor"', tasks)
        self.assertNotIn('src="/e350.js"', tasks)
        status, monitor = self.request("/monitor")
        self.assertEqual(status, 200)
        self.assertIn('href="/tasks"', monitor)
        self.assertIn('src="/job-progress.js"', monitor)
        self.assertNotIn("<form", monitor)
        with ModbusClient("127.0.0.1", self.config.port, 1, 2, read_only=True) as client:
            for method, value in (
                (client.write_holding, (1,)),
                (client.write_single_coil, True),
                (client.write_coils, [True]),
                (client.read_coils, 1),
            ):
                with self.assertRaisesRegex(ModbusError, "FC03"):
                    method(64, value)
        self.assertEqual(self.model.write_log, [])

    def test_changed_sample_and_read_failure_never_look_live(self):
        self.start()
        self.wait_for(lambda r: r["sample"])
        with patch.object(self.controller, "read_status", side_effect=ModbusError("offline")):
            failed = self.wait_for(lambda r: r["sample"] is None)
            self.assertIsNone(failed["job_progress"])
            self.assertEqual(self.request("/api/status")[0], 502)
        self.wait_for(lambda r: r["sample"])
        client = Mock()
        client.read_holding.side_effect = [(0,) * 46, (0,) * 45 + (1,)]
        status = self.controller._read(client)
        self.assertNotIn(232, status.registers)
        self.assertEqual(self.model.write_log, [])

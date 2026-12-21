"""模拟后端与 HTTP 接口的离线测试（标准库 unittest）。

运行：python -B -m unittest discover -s tests -v
"""
import json
import sys
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mock_backend import MockBackend  # noqa: E402
import server  # noqa: E402


def wait_idle(b, timeout=6.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if not b.state()["busy"]:
            return b.state()
        time.sleep(0.02)
    raise AssertionError("动作超时未完成")


def do(b, name):
    ok, msg = b.action(name)
    assert ok, f"{name} 未被接受：{msg}"
    return wait_idle(b)


class MockBackendTest(unittest.TestCase):
    def setUp(self):
        self.b = MockBackend()

    def tearDown(self):
        self.b.close()

    def test_initial_state(self):
        s = self.b.state()
        self.assertEqual(s["backend"], "mock")
        self.assertEqual(s["tcp_mm"], [320.0, 0.0, 260.0])
        self.assertEqual(s["gripper"]["percent"], 100)
        self.assertFalse(s["busy"])
        self.assertFalse(s["held"])
        self.assertEqual(s["step_mm"], 40)

    def test_move_and_limits(self):
        s = do(self.b, "x+")
        self.assertEqual(s["tcp_mm"][0], 360.0)
        for _ in range(20):
            s = do(self.b, "y+")
        self.assertEqual(s["tcp_mm"][1], 320.0)          # 上界
        ok, msg = self.b.action("y+")
        self.assertTrue(ok)                              # 仍入队，由执行层返回未移动
        s = wait_idle(self.b)
        self.assertEqual(s["tcp_mm"][1], 320.0)
        self.assertIn("限位", s["message"])

    def test_step_validation(self):
        self.assertTrue(self.b.set_step(20))
        self.assertEqual(self.b.state()["step_mm"], 20)
        self.assertFalse(self.b.set_step(3))
        self.assertFalse(self.b.set_step(500))
        self.assertFalse(self.b.set_step("abc"))
        do(self.b, "y-")
        self.assertEqual(self.b.state()["tcp_mm"][1], -20.0)

    def test_busy_rejects_second_action(self):
        ok1, _ = self.b.action("x+")
        self.assertTrue(ok1)
        ok2, msg = self.b.action("x-")
        self.assertFalse(ok2)
        self.assertIn("上一步", msg)
        s = wait_idle(self.b)
        self.assertEqual(s["tcp_mm"][0], 360.0)

    def test_pick_and_place(self):
        b = self.b
        for _ in range(3):
            do(b, "x+")      # 320 -> 440（方块在 450）
        for _ in range(3):
            do(b, "y+")      # 0 -> 120
        for _ in range(6):
            s = do(b, "z-")  # 260 -> 40
        self.assertEqual(s["tcp_mm"][2], 40.0)
        s = do(b, "grip_close")
        self.assertTrue(s["held"])
        s = do(b, "z+")
        s = do(b, "z+")
        self.assertEqual(s["tcp_mm"][2], 120.0)
        self.assertTrue(s["held"])
        self.assertEqual(s["object_mm"], [440.0, 120.0, 95.0])   # 方块跟着上升
        s = do(b, "grip_open")
        self.assertFalse(s["held"])
        self.assertEqual(s["object_mm"][2], 15.0)                 # 回到桌面
        self.assertEqual(s["object_mm"][:2], [440.0, 120.0])

    def test_close_far_from_cube_misses(self):
        s = do(self.b, "grip_close")
        self.assertFalse(s["held"])
        self.assertIn("未夹到", s["message"])

    def test_stop_halts_motion(self):
        b = self.b
        b.set_step(40)
        ok, _ = b.action("z+")           # 40mm 至少 0.25s
        time.sleep(0.08)
        s = b.stop()
        self.assertTrue(s[1])
        st = wait_idle(b)
        self.assertLess(st["tcp_mm"][2], 300.0)   # 没走完 40 mm
        self.assertGreater(st["tcp_mm"][2], 260.0)
        self.assertIn("中止", st["message"])

    def test_reset(self):
        do(self.b, "x+")
        ok, _ = self.b.action("reset")
        self.assertTrue(ok)
        s = self.b.state()
        self.assertEqual(s["tcp_mm"], [320.0, 0.0, 260.0])
        self.assertFalse(s["busy"])

    def test_yaw_and_speed(self):
        b = self.b
        self.assertEqual(b.state()["yaw_deg"], 0.0)
        s = do(b, "yaw+")
        self.assertEqual(s["yaw_deg"], 15.0)
        self.assertEqual(s["rpy_deg"][2], 15.0)
        s = do(b, "yaw-")
        self.assertEqual(s["yaw_deg"], 0.0)
        s = do(b, "yaw-")
        self.assertEqual(s["yaw_deg"], -15.0)
        self.assertTrue(b.set_speed(30))
        self.assertEqual(b.state()["speed_mm_s"], 30.0)
        self.assertFalse(b.set_speed(500))
        self.assertFalse(b.set_speed("fast"))
        self.assertEqual(b.state()["speed_mm_s"], 30.0)
        b.set_speed(100)
        t0 = time.monotonic()
        s = do(b, "x+")
        dt = time.monotonic() - t0
        self.assertEqual(s["tcp_mm"][0], 360.0)
        self.assertLess(dt, 1.5)                          # 100 mm/s 下 40 mm 约 0.4 s（15 mm/s 要 2.67 s）

    def test_gripper_set_percent(self):
        b = self.b
        for _ in range(3):
            do(b, "x+")
        for _ in range(3):
            do(b, "y+")
        for _ in range(6):
            do(b, "z-")
        ok, msg = b.gripper_set(30)                       # 30% = raw 300，已低于夹住阈值 350
        self.assertTrue(ok, msg)
        s = wait_idle(b)
        self.assertEqual(s["gripper"]["percent"], 30)
        self.assertTrue(s["held"])
        self.assertIn("已夹住", s["message"])
        ok, msg = b.gripper_set(100)                      # 张开超过 520 → 放下
        self.assertTrue(ok, msg)
        s = wait_idle(b)
        self.assertEqual(s["gripper"]["percent"], 100)
        self.assertFalse(s["held"])
        self.assertEqual(s["object_mm"][2], 15.0)
        ok, msg = b.gripper_set(150)
        self.assertFalse(ok)
        self.assertIn("0–100", msg)
        ok, msg = b.gripper_set("abc")
        self.assertFalse(ok)
        self.assertEqual(b.state()["gripper"]["percent"], 100)

    def test_unknown_action(self):
        ok, msg = self.b.action("fly")
        self.assertFalse(ok)
        self.assertIn("未知动作", msg)


class ServerApiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.backend = MockBackend()
        cls.httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        cls.httpd.daemon_threads = True
        cls.httpd.backend = cls.backend
        cls.port = cls.httpd.server_address[1]
        cls.thread = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()
        cls.backend.close()

    def get(self, path):
        with urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=3) as r:
            return r.status, r.headers.get("Content-Type", ""), r.read()

    def post(self, path, obj):
        req = Request(f"http://127.0.0.1:{self.port}{path}", data=json.dumps(obj).encode(),
                      headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(req, timeout=3) as r:
            return json.loads(r.read().decode("utf-8"))

    def test_static_pages(self):
        code, ctype, body = self.get("/")
        self.assertEqual(code, 200)
        self.assertIn("text/html", ctype)
        self.assertIn("机械臂操作台", body.decode("utf-8"))
        for p in ("/static/style.css", "/static/app.js"):
            code, _, body = self.get(p)
            self.assertEqual(code, 200)
            self.assertGreater(len(body), 500)
        # 目录穿越应 404
        with self.assertRaises(Exception):
            self.get("/static/../server.py")

    def test_state_and_action_roundtrip(self):
        code, _, body = self.get("/api/state")
        self.assertEqual(code, 200)
        s = json.loads(body)
        self.assertEqual(s["backend"], "mock")
        self.assertIn("tcp_mm", s)

        res = self.post("/api/step", {"step_mm": 20})
        self.assertTrue(res["ok"])
        self.assertEqual(res["state"]["step_mm"], 20)

        res = self.post("/api/action", {"action": "x+"})
        self.assertTrue(res["ok"])
        self.assertTrue(res["state"]["busy"])
        # 等到完成
        for _ in range(200):
            _, _, body = self.get("/api/state")
            s = json.loads(body)
            if not s["busy"]:
                break
            time.sleep(0.03)
        self.assertFalse(s["busy"])
        self.assertAlmostEqual(s["tcp_mm"][0], 340.0, places=1)
        self.assertTrue(any(e["label"] == "前进 +X" for e in s["log"]))

        res = self.post("/api/action", {"action": "nope"})
        self.assertFalse(res["ok"])

        res = self.post("/api/step", {"step_mm": 999})
        self.assertFalse(res["ok"])

        res = self.post("/api/action", {"action": "reset"})
        self.assertTrue(res["ok"])
        self.assertEqual(res["state"]["tcp_mm"], [320.0, 0.0, 260.0])

    def wait_idle_http(self, timeout=8.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            _, _, body = self.get("/api/state")
            s = json.loads(body)
            if not s["busy"]:
                return s
            time.sleep(0.03)
        raise AssertionError("动作超时未完成")

    def test_speed_gripper_yaw_endpoints(self):
        res = self.post("/api/speed", {"speed_mm_s": 30})
        self.assertTrue(res["ok"])
        self.assertEqual(res["state"]["speed_mm_s"], 30.0)
        self.assertFalse(self.post("/api/speed", {"speed_mm_s": 999})["ok"])

        res = self.post("/api/action", {"action": "yaw+"})
        self.assertTrue(res["ok"])
        s = self.wait_idle_http()
        self.assertEqual(s["yaw_deg"], 15.0)

        res = self.post("/api/gripper", {"percent": 50})
        self.assertTrue(res["ok"])
        s = self.wait_idle_http()
        self.assertEqual(s["gripper"]["percent"], 50)

        res = self.post("/api/gripper", {"percent": 150})
        self.assertFalse(res["ok"])
        self.assertIn("0–100", res["message"])

    def test_bad_requests(self):
        req = Request(f"http://127.0.0.1:{self.port}/api/action", data=b"not json",
                      headers={"Content-Type": "application/json"}, method="POST")
        with self.assertRaises(Exception):
            urlopen(req, timeout=3)
        with self.assertRaises(HTTPError) as ctx:
            self.get("/api/cam/high.jpg")
        self.assertEqual(ctx.exception.code, 404)
        self.assertFalse(json.loads(ctx.exception.read())["ok"])


class ImportTest(unittest.TestCase):
    def test_ec66_backend_imports_without_deps(self):
        import ec66_backend  # 顶层不导入 numpy/serial，Windows 也能 import
        self.assertTrue(hasattr(ec66_backend, "Ec66Backend"))


if __name__ == "__main__":
    unittest.main()

"""SSH 远程后端（remote_backend.py）与本机假 ssh 的联调测试。

用 tests/fake_ssh.py 替代 OpenSSH：走同一套 zip 打包上传、常驻子进程、JSON 行协议、
状态推送、动作回执、相机帧缓存与断线重连逻辑，只把远端驱动换成模拟后端。
不连接实验室、不发真实运动指令。
"""
import base64
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from remote_backend import RemoteBackend  # noqa: E402

FAKE_SSH = Path(__file__).resolve().parent / "fake_ssh.py"


class RemoteBackendTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self._old_root = os.environ.get("FAKE_REMOTE_ROOT")
        self._old_fail = os.environ.get("FAKE_SSH_FAIL")
        os.environ["FAKE_REMOTE_ROOT"] = self.tmp.name
        os.environ.pop("FAKE_SSH_FAIL", None)
        self.b = None

    def tearDown(self):
        if self.b is not None:
            self.b.close()
        if self._old_root is None:
            os.environ.pop("FAKE_REMOTE_ROOT", None)
        else:
            os.environ["FAKE_REMOTE_ROOT"] = self._old_root
        if self._old_fail is None:
            os.environ.pop("FAKE_SSH_FAIL", None)
        else:
            os.environ["FAKE_SSH_FAIL"] = self._old_fail
        self.tmp.cleanup()

    def make(self, hosts=("fakehost",), **kw):
        kw.setdefault("driver", "mock")
        self.b = RemoteBackend(ssh_hosts=hosts, ssh_cmd=[sys.executable, str(FAKE_SSH)], **kw)
        return self.b

    def wait_for(self, pred, timeout=15.0, desc="条件"):
        t0 = time.time()
        last = None
        while time.time() - t0 < timeout:
            last = self.b.state()
            if pred(last):
                return last
            time.sleep(0.05)
        raise AssertionError(f"{desc} 超时；最后状态：{json.dumps(last, ensure_ascii=False)[:400]}")

    def connect(self):
        return self.wait_for(lambda s: s["connected"] and s["tcp_mm"], desc="远端就绪")

    # ---------- 正常链路 ----------
    def test_connect_and_state(self):
        b = self.make()
        s = self.connect()
        self.assertEqual(s["backend"], "ec66")
        self.assertIn("远端", s["backend_label"])
        self.assertEqual(s["tcp_mm"], [320.0, 0.0, 260.0])
        self.assertEqual(s["step_mm"], 40)
        self.assertFalse(s["readonly"])
        self.assertEqual(s["capabilities"], {"motion": True, "gripper": True, "cameras": "snapshot"})
        self.assertIn("未现场验证", s["warning"])
        for key in ("rpy_deg", "yaw_deg", "joints_deg", "speed_mm_s", "robot_mode_text",
                    "servo_on", "collision", "phase"):
            self.assertIn(key, s)
        self.assertTrue((Path(self.tmp.name) / "skydive_bridge" / "EC66-Library" / "zwt_ec66" / "elite.py").is_file())
        self.assertTrue((Path(self.tmp.name) / "skydive_bridge" / "EC66-Library" / "assets"
                         / "ec66_description.urdf").is_file())

    def test_action_roundtrip_and_log(self):
        b = self.make()
        self.connect()
        ok, msg = b.action("x+")
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: s["tcp_mm"][0] == 360.0 and not s["busy"], desc="x+ 完成")
        self.assertTrue(any(e["label"] == "前进 +X" for e in s["log"]))
        ok, msg = b.action("nope")
        self.assertFalse(ok)
        self.assertIn("未知动作", msg)

    def test_step_and_grip(self):
        b = self.make()
        self.connect()
        self.assertTrue(b.set_step(20))
        s = self.wait_for(lambda s: s["step_mm"] == 20, desc="步长生效")
        ok, msg = b.action("z-")
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: s["tcp_mm"][2] == 240.0 and not s["busy"], desc="z- 一步")
        self.assertFalse(b.set_step(999))
        ok, msg = b.action("grip_close")
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: s["gripper"]["percent"] == 0 and not s["busy"], desc="夹爪闭合")
        self.assertEqual(s["gripper"]["text"], "夹紧")

    def test_speed_yaw_and_gripper_set(self):
        b = self.make()
        self.connect()
        self.assertTrue(b.set_speed(30))
        s = self.wait_for(lambda s: abs(s["speed_mm_s"] - 30.0) < 0.01, desc="速度生效")
        self.assertFalse(b.set_speed(999))
        ok, msg = b.action("yaw+")
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: s["yaw_deg"] == 15.0 and not s["busy"], desc="左转 +15")
        ok, msg = b.action("yaw-")
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: s["yaw_deg"] == 0.0 and not s["busy"], desc="右转回 0")
        ok, msg = b.gripper_set(50)
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: s["gripper"]["percent"] == 50 and not s["busy"], desc="夹爪 50%")
        ok, msg = b.gripper_set(200)
        self.assertFalse(ok)
        self.assertIn("0–100", msg)

    def test_stop(self):
        b = self.make()
        self.connect()
        b.set_speed(15)
        self.wait_for(lambda s: abs(s["speed_mm_s"] - 15.0) < 0.01, desc="低速生效")
        ok, msg = b.action("x+")
        self.assertTrue(ok, msg)
        self.wait_for(lambda s: s["tcp_mm"] and s["tcp_mm"][0] > 320.0, timeout=5, desc="开始移动")
        ok, msg = b.stop()
        self.assertTrue(ok, msg)
        s = self.wait_for(lambda s: not s["busy"], desc="停止后空闲")
        self.assertLess(s["tcp_mm"][0], 360.0)
        self.assertGreater(s["tcp_mm"][0], 320.0)

    # ---------- 相机帧缓存 ----------
    def test_camera_frames(self):
        b = self.make()
        self.connect()
        with self.assertRaises(LookupError):
            b.camera("high")
        b._handle_line(json.dumps({"type": "cam", "role": "high",
                                   "jpeg": base64.b64encode(b"\xff\xd8FAKE").decode()}))
        data, ctype = b.camera("high")
        self.assertEqual(data, b"\xff\xd8FAKE")
        self.assertEqual(ctype, "image/jpeg")
        with self.assertRaises(KeyError):
            b.camera("side")

    # ---------- 故障切换与断线 ----------
    def test_failover_to_second_host(self):
        os.environ["FAKE_SSH_FAIL"] = "badhost"
        b = self.make(hosts=("badhost", "goodhost"))
        s = self.wait_for(lambda s: s["connected"] and s["tcp_mm"], timeout=20, desc="切换到可用 host")
        self.assertEqual(s["tcp_mm"], [320.0, 0.0, 260.0])

    def test_all_hosts_unreachable_reports_error(self):
        os.environ["FAKE_SSH_FAIL"] = "h1,h2"
        b = self.make(hosts=("h1", "h2"))
        s = self.wait_for(lambda s: "SSH 失败（h1）" in (s.get("message") or ""), timeout=12, desc="报错")
        self.assertFalse(s["connected"])
        self.assertIn("Connection refused", s["message"])
        ok, msg = b.action("x+")
        self.assertFalse(ok)
        self.assertIn("SSH", msg)

    def test_reconnect_after_remote_dies(self):
        b = self.make()
        self.connect()
        proc = b._proc
        self.assertIsNotNone(proc)
        proc.stdin.close()                                 # 模拟远端会话结束（桥接读到 EOF 退出）
        s = self.wait_for(lambda s: s["connected"] and b._proc is not proc and b._proc is not None,
                          timeout=20, desc="重连成功")
        self.assertTrue(s["tcp_mm"])


if __name__ == "__main__":
    unittest.main()

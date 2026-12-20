import base64
import json

import cv2
import numpy as np
import pytest

import depth_query
import shadow_loop

NOW = 1_700_000_000_000_000_000
SERIALS = shadow_loop.station.SERIALS
K = [[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]]


def encode(img):
    return base64.b64encode(cv2.imencode(".png", img)[1]).decode("ascii")


def make_cam(role, t=NOW, depth=None, serial=None, low_depth=False):
    if depth is None:
        depth = np.full((480, 640), 800, np.uint16)
    if serial is None:
        serial = SERIALS[role]
    return {"serial": serial, "captured_ns": t,
            "rgb": encode(np.zeros((480, 640, 3), np.uint8)),
            "depth": encode(depth), "low_depth": low_depth,
            "fraction": 1.0, "K": K, "distortion": [0.0, 0.0, 0.0, 0.0, 0.0]}


def report(t=NOW, depth_high=None, depth_wrist=None):
    return {
        "time": "2026-12-20T05:00:00+00:00", "motion_permitted": False, "errors": {},
        "arm": {"joints_deg": [0, 0, 0, 0, 0, 0], "robot_state": 0, "collision_state": 0,
                "robot_mode": 2, "servo_status": False, "motor_status": True, "captured_ns": t},
        "gripper": {"motion_state": 2, "motion_state_text": "停止", "fault": 0,
                    "temperature_C": 28, "position": 0, "force_setting": 1000, "captured_ns": t},
        "force": {"values": [0, 0, 0, 0, 0, 0], "source": "192.168.1.11:8010",
                  "age_ms": 1.0, "units": None, "captured_ns": t},
        "cam_high": make_cam("cam_high", t, depth_high),
        "cam_wrist": make_cam("cam_wrist", t, depth_wrist),
    }


def frame_ids(payload):
    text = payload["messages"][1]["content"][0]["text"]
    return {k: v["frame_id"] for k, v in json.loads(text)["cameras"].items()}


class FakeClient:
    def __init__(self, replies):
        self.replies = list(replies)
        self.payloads = []

    def __call__(self, payload):
        self.payloads.append(payload)
        if not self.replies:
            raise AssertionError("unexpected extra model call")
        item = self.replies.pop(0)
        if callable(item):
            item = item(payload)
        if isinstance(item, Exception):
            raise item
        content = item if isinstance(item, str) else json.dumps(item)
        return {"model": "deepseek-flash", "content": content,
                "usage": {"prompt_tokens": 10, "completion_tokens": 5, "total_tokens": 15}}


def run(tmp_path, rep, replies, clock=None, **kw):
    client = FakeClient(replies)
    summary = shadow_loop.run_session(
        tmp_path / "run", fetch=lambda: rep, client=client,
        clock=clock or (lambda: NOW), **kw)
    return summary, client


def test_happy_path_records_request_depth_and_non_executable_candidate(tmp_path):
    def depth_reply(payload):
        fid = frame_ids(payload)["cam_high"]
        return {"tool": "depth", "camera": "cam_high", "frame_id": fid, "u": 500, "v": 500}

    def target_reply(payload):
        fid = frame_ids(payload)["cam_high"]
        return {"tool": "select_target", "camera": "cam_high", "frame_id": fid, "u": 500, "v": 500}

    summary, client = run(tmp_path, report(), [depth_reply, target_reply, {"tool": "finish"}])

    assert summary["status"] == "finished"
    assert summary["model_calls"] == 3 and summary["executable_actions"] == 0
    assert summary["motion_permitted"] is False
    assert summary["usage"]["total_tokens"] == 45
    assert len(summary["candidates"]) == 1
    cand = summary["candidates"][0]
    assert cand["executable"] is False and cand["reason"] == "no_verified_calibration"
    assert cand["depth_mm"] == 800.0

    req = client.payloads[0]
    assert req["model"] == "deepseek-flash"
    assert req["response_format"] == {"type": "json_object"}
    assert req["thinking"] == {"type": "disabled"}
    assert "影子模式" in req["messages"][0]["content"]
    blocks = req["messages"][1]["content"]
    assert [b["type"] for b in blocks] == ["text", "image_url", "image_url"]
    assert all(b["image_url"]["url"].startswith("data:image/png;base64,") for b in blocks[1:])
    state = json.loads(blocks[0]["text"])
    assert state["instruction"] == "抓起桌上的白色方块" and state["motion_permitted"] is False
    assert set(state["cameras"]) == {"cam_high", "cam_wrist"}

    run_dir = tmp_path / "run"
    rd = run_dir / "round-01"
    for name in ("cam_high.png", "cam_high_depth_mm.png", "cam_wrist.png",
                 "cam_wrist_depth_mm.png", "observation.json", "transcript.jsonl"):
        assert (rd / name).is_file(), name
    lines = [json.loads(x) for x in (rd / "transcript.jsonl").read_text(encoding="utf8").splitlines()]
    assert len(lines) == 3
    first = lines[0]["tool_result"]
    assert first["ok"] is True and first["depth_mm"] == 800.0
    assert first["xyz_camera_m"] == [0.0, 0.0, 0.8]
    assert first["valid_fraction"] == 1.0
    assert lines[1]["tool_result"]["recorded"] is True
    assert lines[1]["tool_result"]["executable"] is False
    # turn 2 carries the previous assistant reply plus the depth tool result
    assert client.payloads[1]["messages"][2] == {"role": "assistant", "content": json.dumps(
        {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(client.payloads[0])["cam_high"],
         "u": 500, "v": 500})}
    assert "depth 结果" in client.payloads[1]["messages"][3]["content"][0]["text"]
    assert (run_dir / "summary.json").is_file()


def test_stale_frames_are_rejected_before_model_call(tmp_path):
    summary, client = run(tmp_path, report(t=NOW - 30_000_000_000), [{"tool": "finish"}],
                          max_age_ms=10000)
    assert summary["status"] == "observation_invalid" and client.payloads == []
    reasons = {e["stream"]: e["reason"] for e in summary["rounds"][0]["observation"]["errors"]}
    for stream in ("arm", "gripper", "force", "cam_high", "cam_wrist"):
        assert reasons[stream].startswith("stale_")


def test_camera_swap_rejected(tmp_path):
    rep = report()
    rep["cam_high"]["serial"] = SERIALS["cam_wrist"]
    summary, client = run(tmp_path, rep, [{"tool": "finish"}])
    assert summary["status"] == "observation_invalid" and client.payloads == []
    assert any(e["reason"] == "camera_serial_mismatch"
               for e in summary["rounds"][0]["observation"]["errors"])


def test_serial_occupied_or_missing_reading_rejected(tmp_path):
    rep = report()
    rep["errors"]["gripper"] = "port occupied or uncertain"
    del rep["gripper"]
    summary, client = run(tmp_path, rep, [{"tool": "finish"}])
    assert summary["status"] == "observation_invalid" and client.payloads == []
    reasons = [e["reason"] for e in summary["rounds"][0]["observation"]["errors"]]
    assert any("port occupied" in r for r in reasons)


def test_missing_target_model_aborts(tmp_path):
    summary, client = run(tmp_path, report(), [{"tool": "abort", "reason": "未见白色方块"}])
    assert summary["status"] == "aborted"
    assert summary["rounds"][0]["reason"] == "未见白色方块"
    assert summary["executable_actions"] == 0


def test_depth_hole_and_sparse_neighborhood_return_reasons(tmp_path):
    hole = np.full((480, 640), 800, np.uint16)
    hole[240, 320] = 0
    summary, client = run(tmp_path, report(depth_high=hole), [
        lambda p: {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(p)["cam_high"],
                   "u": 500, "v": 500},
        {"tool": "finish"}])
    first = [json.loads(x) for x in
             (tmp_path / "run/round-01/transcript.jsonl").read_text(encoding="utf8").splitlines()][0]
    assert first["tool_result"]["ok"] is False and first["tool_result"]["reason"] == "depth_hole"
    assert summary["status"] == "finished"

    sparse = np.zeros((480, 640), np.uint16)
    sparse[240, 320] = 800
    summary, _ = run(tmp_path / "b", report(depth_high=sparse), [
        lambda p: {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(p)["cam_high"],
                   "u": 500, "v": 500},
        {"tool": "finish"}])
    first = [json.loads(x) for x in
             (tmp_path / "b/run/round-01/transcript.jsonl").read_text(encoding="utf8").splitlines()][0]
    assert first["tool_result"]["ok"] is False
    assert first["tool_result"]["reason"] == "neighborhood_sparse"


def test_depth_query_goes_stale_at_query_time(tmp_path):
    now = [NOW]

    def late_depth(payload):
        now[0] += 20_000_000_000  # clock moved on before the depth lookup runs
        return {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(payload)["cam_high"],
                "u": 500, "v": 500}

    summary, _ = run(tmp_path, report(), [late_depth, {"tool": "finish"}],
                     clock=lambda: now[0])
    first = [json.loads(x) for x in
             (tmp_path / "run/round-01/transcript.jsonl").read_text(encoding="utf8").splitlines()][0]
    assert first["tool_result"]["ok"] is False and first["tool_result"]["reason"] == "stale_frame"
    assert summary["status"] == "finished"


def test_network_error_is_recorded_and_stops(tmp_path):
    summary, _ = run(tmp_path, report(), [shadow_loop.ModelError("network_error")])
    assert summary["status"] == "model_error"
    assert summary["rounds"][0]["reason"] == "network_error"
    lines = (tmp_path / "run/round-01/transcript.jsonl").read_text(encoding="utf8").splitlines()
    assert json.loads(lines[0])["error"] == "network_error"


@pytest.mark.parametrize("reply,expected", [
    ("not json", "not_json"),
    ("[1,2]", "not_object"),
    ({"tool": "move", "x": 1}, "unknown_tool"),
    ({"tool": "finish", "extra": 1}, "extra_fields"),
    ({"tool": "abort", "reason": 5}, "bad_reason"),
])
def test_rejected_model_output(tmp_path, reply, expected):
    summary, _ = run(tmp_path, report(), [reply])
    assert summary["status"] == "model_rejected"
    assert summary["rounds"][0]["reason"] == expected
    lines = (tmp_path / "run/round-01/transcript.jsonl").read_text(encoding="utf8").splitlines()
    assert json.loads(lines[0])["validation"] == {"ok": False, "reason": expected}


@pytest.mark.parametrize("make_reply,expected", [
    (lambda p: {"tool": "depth", "camera": "cam_high", "frame_id": "r01-cam_high-deadbeef",
                "u": 500, "v": 500}, "stale_or_unknown_frame"),
    (lambda p: {"tool": "depth", "camera": "cam_left", "frame_id": frame_ids(p)["cam_high"],
                "u": 500, "v": 500}, "unknown_camera"),
    (lambda p: {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(p)["cam_high"],
                "u": 1001, "v": 500}, "uv_out_of_range"),
    (lambda p: {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(p)["cam_high"],
                "u": True, "v": 500}, "bad_number"),
    (lambda p: {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(p)["cam_high"],
                "u": 500}, "missing_or_extra_fields"),
])
def test_rejected_tool_arguments(tmp_path, make_reply, expected):
    summary, _ = run(tmp_path, report(), [make_reply])
    assert summary["status"] == "model_rejected"
    assert summary["rounds"][0]["reason"] == expected


def test_repeated_depth_call_is_deduplicated(tmp_path):
    def q(payload):
        return {"tool": "depth", "camera": "cam_wrist", "frame_id": frame_ids(payload)["cam_wrist"],
                "u": 500, "v": 500}

    summary, _ = run(tmp_path, report(), [q, q, {"tool": "finish"}])
    assert summary["status"] == "finished" and summary["model_calls"] == 3
    lines = [json.loads(x) for x in
             (tmp_path / "run/round-01/transcript.jsonl").read_text(encoding="utf8").splitlines()]
    assert "duplicate" not in lines[0]["tool_result"]
    assert lines[1]["tool_result"]["duplicate"] is True
    assert lines[1]["tool_result"]["depth_mm"] == lines[0]["tool_result"]["depth_mm"] == 800.0


def test_max_turns_stops(tmp_path):
    def q(payload):
        return {"tool": "depth", "camera": "cam_high", "frame_id": frame_ids(payload)["cam_high"],
                "u": 500, "v": 500}

    summary, client = run(tmp_path, report(), [q, q], max_turns=2)
    assert summary["status"] == "max_turns_reached"
    assert summary["model_calls"] == 2 and len(client.payloads) == 2


def test_capture_failed_and_existing_run_dir(tmp_path):
    def boom():
        raise RuntimeError("ssh failed")

    client = FakeClient([])
    summary = shadow_loop.run_session(tmp_path / "run", fetch=boom, client=client,
                                      clock=lambda: NOW)
    assert summary["status"] == "capture_failed" and client.payloads == []

    with pytest.raises(FileExistsError):
        shadow_loop.run_session(tmp_path / "run", fetch=lambda: report(), client=client,
                                clock=lambda: NOW)


def test_multi_round_continues_after_finish(tmp_path):
    summary, client = run(tmp_path, report(), [{"tool": "finish"}, {"tool": "finish"}], rounds=2)
    assert summary["status"] == "finished" and summary["model_calls"] == 2
    assert (tmp_path / "run/round-01").is_dir() and (tmp_path / "run/round-02").is_dir()
    assert frame_ids(client.payloads[0]) != frame_ids(client.payloads[1])


def test_depth_query_unit():
    d = np.full((480, 640), 1000, np.uint16)
    res = depth_query.query(d, K, 1000, 0)
    assert res["ok"] is True and res["pixel"] == [639, 0] and res["depth_mm"] == 1000.0
    assert res["xyz_camera_m"] == [pytest.approx((639 - 320) / 600), pytest.approx(-240 / 600), 1.0]
    assert depth_query.query(d, K, -1, 500)["reason"] == "uv_out_of_range"
    assert depth_query.query(d, K, float("nan"), 500)["reason"] == "uv_not_number"
    assert depth_query.query(d, K, 500, 500, age_ms=20000, max_age_ms=10000)["reason"] == "stale_frame"
    assert depth_query.query(np.zeros((480, 640), np.uint16), K, 500, 500)["reason"] == "depth_hole"
    assert depth_query.query(np.full((480, 640), 9000, np.uint16), K, 500, 500)["reason"] == "depth_out_of_range"
    assert depth_query.query(d, [[0, 0, 0]], 500, 500)["reason"] == "bad_intrinsics"

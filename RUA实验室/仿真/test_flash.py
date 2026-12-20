from flash import request,run,replay
import base64


def test_images_no_detection():
    def choose(payload):
        assert payload["model"]=="deepseek-flash"
        blocks=payload["messages"][1]["content"]
        assert [x["type"] for x in blocks]==["text","image_url","image_url"]
        assert all(k not in blocks[0]["text"] for k in ("visible","color","target_xy","object","next_tool"))
        for block in blocks[1:]:
            assert base64.b64decode(block["image_url"]["url"].split(",")[1]).startswith(b"\x89PNG")
        return {"tool":"abort"}
    assert not run(choose)["success"]


def test_finish_is_not_proof():
    assert not run(lambda _:{"tool":"finish"})["success"]


def test_recording():
    replay()


def test_scripted_pick_succeeds():
    import json
    import cv2
    import numpy as np

    def choose(payload):
        state = json.loads(payload["messages"][1]["content"][0]["text"])
        turn = state["turn"]
        if turn == 1:
            url = payload["messages"][1]["content"][1]["image_url"]["url"]
            img = cv2.imdecode(np.frombuffer(base64.b64decode(url.split(",", 1)[1]), np.uint8), cv2.IMREAD_COLOR)
            b, g, r = cv2.split(img)
            ys, xs = np.nonzero((r > 180) & (g < 65) & (b < 65))
            h, w = r.shape
            return {"tool": "point", "u": round(1000 * xs.mean() / (w - 1)),
                    "v": round(1000 * ys.mean() / (h - 1)), "height": 20}
        if turn == 2:
            return {"tool": "grip", "gap": 30}
        if turn == 3:
            return {"tool": "shift", "dx": 0, "dy": 0, "dz": 110}
        return {"tool": "finish"}

    result = run(choose)
    assert result["success"] and result["bilateral"] and result["lift_mm"] >= 100

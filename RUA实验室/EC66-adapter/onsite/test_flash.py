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

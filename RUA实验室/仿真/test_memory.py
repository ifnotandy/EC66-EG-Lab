import numpy as np
import pytest
from memory_cell import MemoryCell, Rejected, compare_snapshot, flange


def acquire(cell):
    return cell.take_over(("arm",), mode="hold", gripper_limits={})


@pytest.fixture
def cell():
    return MemoryCell(np.zeros(6), 0.8)


def test_scope(cell):
    assert not cell.observe()["owned"]
    with pytest.raises(Rejected):
        cell.take_over(("other",), mode="hold", gripper_limits={})
    h = acquire(cell)
    with pytest.raises(Rejected):
        acquire(cell)
    assert h.alive() == {"arm": True} and h.alerts() == []


def test_isolation(cell):
    h = acquire(cell)
    q = np.full(6, 0.1)
    h.command({"arm": q})
    q[:] = 0
    assert cell.observe()["opening"] == 0.8
    h.joints()["arm"][:] = 1
    for x in (0, 0, 1):
        assert h.grip({"arm": x}) == {"arm": x}
        np.testing.assert_allclose(h.joints()["arm"], 0.1)
    assert cell.observe()["grasp_success"] is None


@pytest.mark.parametrize("q", [[0]*5, [0]*7, [np.inf]*6, [np.nan]*6,
                               [0, 0, 3, 0, 0, 0], [False]*6, [7]*6])
def test_invalid_joint(cell, q):
    h = acquire(cell)
    before = cell.observe()
    with pytest.raises(Rejected):
        h.command({"arm": q})
    assert cell.observe() == before


@pytest.mark.parametrize("x", [-0.1, 1.1, float("nan"), True, "1", None])
def test_invalid_opening(cell, x):
    h = acquire(cell)
    with pytest.raises(Rejected):
        h.grip({"arm": x})
    assert cell.observe()["opening"] == 0.8


def test_mode(cell):
    h = acquire(cell)
    h.set_mode("float")
    for call in (lambda: h.command({"arm": np.zeros(6)}), lambda: h.grip({"arm": 0}),
                 lambda: h.set_mode("unknown")):
        with pytest.raises(Rejected):
            call()
    h.set_mode("hold")
    h.command({"arm": np.zeros(6)})
    with pytest.raises(Rejected):
        h.command({"other": np.zeros(6)})


def test_stale_handle(cell):
    first = acquire(cell)
    cell.disable_all()
    second = acquire(cell)
    first.release()
    assert second.alive()["arm"] and not first.alive()["arm"]
    second.release()
    second.release()
    for h in (first, second):
        with pytest.raises(Rejected):
            h.grip({"arm": 1})
        with pytest.raises(Rejected):
            h.command({"arm": np.zeros(6)})


def test_snapshot_regression():
    data = compare_snapshot()
    assert data["distance_mm"] == pytest.approx(0.73123, abs=0.001)
    with pytest.raises(Rejected):
        flange(np.deg2rad(data["raw_deg"]))
    r = flange(np.deg2rad(data["geometry_only_deg"]))[:3, :3]
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)

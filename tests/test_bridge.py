import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "bridge"))

from robot_bridge import FakeArm, process_request  # noqa: E402

KEY = {"X-API-Key": "bridge-test-key"}


def test_status_open_on_localhost():
    status, body = process_request("GET", "/robot/status", {}, {}, FakeArm())
    assert status == 200
    assert body["mode"] == "fake"
    assert body["motion_enabled"] is False


def test_motion_refused_when_disabled(monkeypatch):
    monkeypatch.setenv("BRIDGE_API_KEY", "bridge-test-key")
    monkeypatch.delenv("ROBOT_MOTION_ENABLED", raising=False)
    status, body = process_request("POST", "/robot/move_by", KEY, {"dx": 10}, FakeArm())
    assert status == 403
    assert body["error"] == "motion_disabled"


def test_motion_refused_without_key(monkeypatch):
    monkeypatch.setenv("BRIDGE_API_KEY", "bridge-test-key")
    monkeypatch.setenv("ROBOT_MOTION_ENABLED", "true")
    status, body = process_request("POST", "/robot/move_by", {}, {"dx": 10}, FakeArm())
    assert status == 401


def test_fake_move_within_caps(monkeypatch):
    monkeypatch.setenv("BRIDGE_API_KEY", "bridge-test-key")
    monkeypatch.setenv("ROBOT_MOTION_ENABLED", "true")
    arm = FakeArm()
    status, body = process_request(
        "POST", "/robot/move_by", KEY,
        {"dx": 20, "dy": -10, "dz": 5, "speed_percent": 10}, arm)
    assert status == 200
    assert body["position_mm"] == {"x": 20.0, "y": -10.0, "z": 5.0}


def test_step_cap_50mm(monkeypatch):
    monkeypatch.setenv("BRIDGE_API_KEY", "bridge-test-key")
    monkeypatch.setenv("ROBOT_MOTION_ENABLED", "true")
    status, body = process_request("POST", "/robot/move_by", KEY, {"dx": 51}, FakeArm())
    assert status == 422
    assert body["error"] == "step_too_large"
    assert body["max_step_mm"] == 50.0


def test_speed_cap(monkeypatch):
    monkeypatch.setenv("BRIDGE_API_KEY", "bridge-test-key")
    monkeypatch.setenv("ROBOT_MOTION_ENABLED", "true")
    status, body = process_request(
        "POST", "/robot/move_by", KEY, {"dx": 10, "speed_percent": 90}, FakeArm())
    assert status == 422
    assert body["error"] == "speed_out_of_range"


def test_gripper_and_home_and_stop(monkeypatch):
    monkeypatch.setenv("BRIDGE_API_KEY", "bridge-test-key")
    monkeypatch.setenv("ROBOT_MOTION_ENABLED", "true")
    arm = FakeArm()
    assert process_request("POST", "/robot/home", KEY, {}, arm)[0] == 200
    status, body = process_request("POST", "/robot/gripper", KEY, {"open": False}, arm)
    assert status == 200 and body["gripper_open"] is False
    # Stop is always allowed, even without a key.
    assert process_request("POST", "/robot/stop", {}, {}, arm)[0] == 200

"""Robot bridge for the Intelitek SCORBOT-ER 4u (Windows, 32-bit Python).

Why a separate bridge? Scorbase talks to the USB controller through
Intelitek's proprietary 32-bit USBC.dll. A 32-bit DLL can only be
loaded by a 32-bit Python process, so this small bridge holds the DLL
session and exposes localhost-only HTTP endpoints. The main vision
API (64-bit) and any dashboard talk to this bridge, never to the DLL
directly.

SAFETY (read before changing anything):
- Motion is DISABLED by default. ROBOT_MOTION_ENABLED must be exactly
  "true" AND a BRIDGE_API_KEY must be set AND sent as X-API-Key.
- Every move is capped at 50 mm per axis and a speed cap.
- Every motion call is logged to bridge_motion.log.
- The physical red stop on the controller is the ONLY emergency stop.
  This software stop is not a safety device.
- USBC.dll functions are undocumented. Real DLL calls below are
  marked TODO-VERIFY and deliberately raise instead of guessing a
  signature. First run check_setup.py and send its output for review
  before enabling any real motion.

Modes:
- ROBOT_MODE=fake (default): FakeArm, no hardware, safe for testing.
- ROBOT_MODE=real: loads USBC.dll for discovery/status only until
  signatures are verified.
"""
from __future__ import annotations

import json
import os
import sys
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pe_exports import inspect_pe  # noqa: E402

MAX_STEP_MM = 50.0
DEFAULT_SPEED_CAP_PERCENT = 25.0
LOG_PATH = Path(__file__).resolve().parent / "bridge_motion.log"


class FakeArm:
    """Same interface as the real arm, moves nothing. For testing."""

    def __init__(self) -> None:
        self.position = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.gripper_open = True
        self.homed = False
        self.stopped = False

    def status(self) -> dict:
        return {
            "mode": "fake",
            "connected": True,
            "homed": self.homed,
            "position_mm": dict(self.position),
            "gripper_open": self.gripper_open,
            "stopped": self.stopped,
        }

    def home(self) -> dict:
        self.position = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.homed = True
        self.stopped = False
        return self.status()

    def move_by(self, dx: float, dy: float, dz: float, speed_percent: float) -> dict:
        self.position["x"] += dx
        self.position["y"] += dy
        self.position["z"] += dz
        self.stopped = False
        return self.status()

    def gripper(self, open_gripper: bool) -> dict:
        self.gripper_open = bool(open_gripper)
        return self.status()

    def stop(self) -> dict:
        self.stopped = True
        return self.status()


class RealArm:
    """Skeleton for the real ER-4u through USBC.dll.

    Discovery (finding the DLL and listing its exports) works today.
    Motion calls are TODO-VERIFY: Intelitek does not document the DLL
    signatures, so we refuse to guess. After check_setup.py output is
    reviewed against known open-source wrappers (MTIS / ScorBot
    Toolbox / scorbot-er4u-python), verified calls go here.
    """

    def __init__(self, dll_path: str | None = None) -> None:
        self.dll_path = dll_path or find_usbc_dll()
        self.dll = None
        self.dll_info: dict = {}
        if self.dll_path:
            self.dll_info = inspect_pe(self.dll_path)

    def load_dll(self):
        if not self.dll_path:
            raise RuntimeError("USBC.dll not found. Run check_setup.py first.")
        if sys.maxsize > 2**32:
            raise RuntimeError("USBC.dll is 32-bit: run this bridge with 32-bit Python.")
        import ctypes

        # Exports are MSVC __cdecl (verified by demangling Maysam's
        # export list, docs/dll-exports-decoded.md): CDLL, not WinDLL.
        self.dll = ctypes.CDLL(self.dll_path)  # noqa: S106 - local vendor DLL
        return self.dll

    def status(self) -> dict:
        return {
            "mode": "real",
            "connected": self.dll is not None,
            "dll_path": self.dll_path,
            "dll_machine": self.dll_info.get("machine"),
            "dll_export_count": self.dll_info.get("export_count"),
            "motion_verified": False,
            "note": "TODO-VERIFY: DLL signatures not yet verified; motion refused.",
        }

    def _refuse(self, action: str):
        raise NotImplementedError(
            f"TODO-VERIFY: real '{action}' is disabled until USBC.dll "
            "signatures are verified from check_setup.py output."
        )

    def home(self) -> dict:
        self._refuse("home")

    def move_by(self, dx: float, dy: float, dz: float, speed_percent: float) -> dict:
        self._refuse("move_by")

    def gripper(self, open_gripper: bool) -> dict:
        self._refuse("gripper")

    def stop(self) -> dict:
        # Software stop placeholder. The physical red stop is the real one.
        return {"mode": "real", "stopped": True, "note": "Use the physical red stop in an emergency."}


def find_usbc_dll() -> str | None:
    env_path = os.getenv("USBC_DLL_PATH", "").strip()
    if env_path and Path(env_path).exists():
        return env_path
    candidates = [
        Path(r"C:\Intelitek\SCORBASE"),
        Path(r"C:\Program Files (x86)\Intelitek\SCORBASE"),
        Path(r"C:\Program Files\Intelitek\SCORBASE"),
    ]
    scorbase_dir = os.getenv("SCORBASE_DIR", "").strip()
    if scorbase_dir:
        candidates.insert(0, Path(scorbase_dir))
    for folder in candidates:
        if folder.exists():
            for match in folder.rglob("USBC.dll"):
                return str(match)
            for match in folder.rglob("usbc.dll"):
                return str(match)
    return None


def motion_enabled() -> bool:
    return os.getenv("ROBOT_MOTION_ENABLED", "false").strip().lower() == "true"


def speed_cap() -> float:
    try:
        return float(os.getenv("ROBOT_SPEED_CAP_PERCENT", str(DEFAULT_SPEED_CAP_PERCENT)))
    except ValueError:
        return DEFAULT_SPEED_CAP_PERCENT


def log_motion(action: str, payload: dict, outcome: str) -> None:
    record = {
        "time_utc": datetime.now(timezone.utc).isoformat(),
        "action": action,
        "payload": payload,
        "outcome": outcome,
    }
    with LOG_PATH.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def process_request(method: str, path: str, headers: dict, body: dict, arm) -> tuple[int, dict]:
    """Pure request logic, separated from HTTP so it can be unit-tested."""
    headers = {k.lower(): v for k, v in (headers or {}).items()}
    body = body or {}

    if method == "GET" and path == "/robot/status":
        return 200, {"motion_enabled": motion_enabled(), **arm.status()}

    motion_paths = {"/robot/home", "/robot/move_by", "/robot/gripper", "/robot/stop"}
    if method != "POST" or path not in motion_paths:
        return 404, {"error": "not_found", "path": path}

    action = path.rsplit("/", 1)[-1]

    # Stop is always allowed (it only ever makes things safer).
    if action == "stop":
        result = arm.stop()
        log_motion(action, body, "ok")
        return 200, result

    expected_key = os.getenv("BRIDGE_API_KEY", "").strip()
    if not expected_key:
        log_motion(action, body, "refused_no_bridge_api_key_set")
        return 403, {"error": "bridge_api_key_not_set", "hint": "Set BRIDGE_API_KEY before enabling motion."}
    if headers.get("x-api-key") != expected_key:
        log_motion(action, body, "refused_bad_api_key")
        return 401, {"error": "invalid_or_missing_api_key"}
    if not motion_enabled():
        log_motion(action, body, "refused_motion_disabled")
        return 403, {
            "error": "motion_disabled",
            "hint": "Set ROBOT_MOTION_ENABLED=true only when you are at the robot, area clear, red stop in reach.",
        }

    try:
        if action == "home":
            result = arm.home()
        elif action == "gripper":
            if "open" not in body:
                return 422, {"error": "missing_field", "field": "open"}
            result = arm.gripper(bool(body["open"]))
        elif action == "move_by":
            dx, dy, dz = (float(body.get(axis, 0.0)) for axis in ("dx", "dy", "dz"))
            speed = float(body.get("speed_percent", speed_cap()))
            for axis, value in (("dx", dx), ("dy", dy), ("dz", dz)):
                if abs(value) > MAX_STEP_MM:
                    log_motion(action, body, f"refused_step_cap_{axis}")
                    return 422, {"error": "step_too_large", "axis": axis, "max_step_mm": MAX_STEP_MM}
            if speed <= 0 or speed > speed_cap():
                log_motion(action, body, "refused_speed_cap")
                return 422, {"error": "speed_out_of_range", "max_speed_percent": speed_cap()}
            result = arm.move_by(dx, dy, dz, speed)
        else:  # pragma: no cover
            return 404, {"error": "not_found"}
    except NotImplementedError as exc:
        log_motion(action, body, "refused_todo_verify")
        return 501, {"error": "not_verified_yet", "detail": str(exc)}
    except (TypeError, ValueError):
        return 422, {"error": "invalid_numbers"}

    log_motion(action, body, "ok")
    return 200, result


def make_arm():
    mode = os.getenv("ROBOT_MODE", "fake").strip().lower()
    return RealArm() if mode == "real" else FakeArm()


class BridgeHandler(BaseHTTPRequestHandler):
    arm = None  # set in main()

    def _handle(self, method: str) -> None:
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b""
        try:
            body = json.loads(raw.decode("utf-8")) if raw else {}
        except json.JSONDecodeError:
            body = {}
        status, payload = process_request(method, self.path, dict(self.headers), body, self.arm)
        data = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self) -> None:
        self._handle("GET")

    def do_POST(self) -> None:
        self._handle("POST")

    def log_message(self, format, *args) -> None:  # keep console quiet
        pass


def main() -> None:
    port = int(os.getenv("BRIDGE_PORT", "8765"))
    BridgeHandler.arm = make_arm()
    server = ThreadingHTTPServer(("127.0.0.1", port), BridgeHandler)
    print(f"Robot bridge on http://127.0.0.1:{port}  mode={os.getenv('ROBOT_MODE', 'fake')}  "
          f"motion_enabled={motion_enabled()}")
    print("Localhost only. Physical red stop is the only emergency stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

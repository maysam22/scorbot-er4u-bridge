"""Parameter scan v8 for Intelitek USBC.dll Initialization (SCORBOT-ER 4u).

WHY v8 EXISTS
=============
Evidence 25 Dec 2026:
- Separate-process runs: 3-arg sMode=1, 4-arg (1, 0) and 4-arg
  (0, 0) online all fired fnErrMessage INSTANTLY, ErrorInfo
  int32[0] = 533, string 'Invalid parameter'. 4-arg (1, 41)
  online and (2, 41) simulation hang with no callback.
- v7 scanned 56 combinations inside ONE process: attempt 1
  (3-arg sMode=0) errored 533 instantly, attempts 2-56 ALL
  callback=none. Conclusion: after the first Initialization the
  DLL state is poisoned for that process and CloseUSBC() does
  NOT reset it. So v7 attempts 2-56 prove nothing.

v8 fixes exactly that: the parent spawns a FRESH CHILD PROCESS
per attempt (sys.executable + this file with --child). Each
child loads USBC.dll, makes ONE Initialization call with fresh
callbacks, waits --wait seconds (default 4) pumping
MyPumpMessages, prints ONE JSON line with the result, calls
CloseUSBC and exits. The parent captures the JSON with a hard
timeout of wait+10 seconds and kills the child if it overruns
(e.g. Initialization itself blocks), prints one table line per
attempt, and STOPS IMMEDIATELY on fnInitEnd success.

Scan plan (62 attempts):
    3-arg: sMode in [0,1,2,3,4,5,6,7,8,9,10,20,41,100]      (14)
    4-arg: sMode in [0,1,2,3] x
           sSystemType in [0,1,2,3,4,5,10,20,40,41,42,100]  (48)
Worst case every attempt waits the full 4s: ~4-5 minutes
including child startup. Instant errors make it much faster.
--quick uses a 2s wait. --wait N overrides.

--online IS REQUIRED TO RUN AT ALL. Some scanned sMode values
may connect to the real robot (that is the point of the scan),
so there is no simulation-safe mode: without --online this
script refuses and explains why. Scorbase must be CLOSED,
controller ON, area clear, hand near the red button. No motion
or energise call exists in this script -- Initialization,
MyPumpMessages and CloseUSBC are the only DLL functions called.

RUNNER NOTE -- exact command
============================
    py -3.12-32 bridge\\scan_params_v8.py --online | Tee-Object v8-scan.txt

Send the FULL output to Muse. If a line says init_end, STOP:
do not run anything else until it is reviewed.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import platform
import struct
import subprocess
import sys
import threading
import time
from collections import Counter
from pathlib import Path

DEFAULT_DLL = Path(r"C:\Intelitek\SCORBASE\BIN\USBC.dll")

PUMP_INTERVAL = 0.05   # pump every ~50 ms while waiting
SETTLE_SECONDS = 0.3   # pause between child processes
DUMP_BYTES = 128       # same read-only callback copy as v6/v7
CHILD_TIMEOUT_EXTRA = 10.0  # parent kills child after wait + this

SCAN_3ARG_MODES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 20, 41, 100]
SCAN_4ARG_MODES = [0, 1, 2, 3]
SCAN_4ARG_SYSTEM_TYPES = [0, 1, 2, 3, 4, 5, 10, 20, 40, 41, 42, 100]

# Mangled export names, demangled with llvm-undname from the actual
# export list; see docs/dll-exports-decoded.md. __cdecl => CDLL.
MANGLED_INIT_3ARG = "?Initialization@@YAHFP6AXPAX@Z1@Z"    # (short, cb, cb)
MANGLED_INIT_4ARG = "?Initialization@@YAHFFP6AXPAX@Z1@Z"   # (short, short, cb, cb)
MANGLED_CLOSE_USBC = "?CloseUSBC@@YAXXZ"
MANGLED_MY_PUMP_MESSAGES = "?MyPumpMessages@@YAHXZ"

INI_NAMES = ("usbc.ini", "er4conf.ini")

# void (__cdecl *)(void *) -- the CallBackFun type.
CALLBACK_TYPE = ctypes.CFUNCTYPE(None, ctypes.c_void_p)


def find_dll() -> Path | None:
    """Locate USBC.dll: USBC_DLL_PATH, then SCORBASE_DIR, then default."""
    env_dll = os.getenv("USBC_DLL_PATH", "").strip()
    if env_dll and Path(env_dll).exists():
        return Path(env_dll)
    scorbase_dir = os.getenv("SCORBASE_DIR", "").strip()
    if scorbase_dir:
        for candidate in (
            Path(scorbase_dir) / "BIN" / "USBC.dll",
            Path(scorbase_dir) / "USBC.dll",
        ):
            if candidate.exists():
                return candidate
    if DEFAULT_DLL.exists():
        return DEFAULT_DLL
    return None


def scan_plan() -> list[tuple[str, int, int | None]]:
    """(variant, sMode, sSystemType or None for 3-arg) per attempt."""
    plan: list[tuple[str, int, int | None]] = [
        ("3arg", mode, None) for mode in SCAN_3ARG_MODES
    ]
    plan += [
        ("4arg", mode, system)
        for mode in SCAN_4ARG_MODES
        for system in SCAN_4ARG_SYSTEM_TYPES
    ]
    return plan


class AttemptLog:
    """Records callbacks + copies struct bytes (child process only).

    The copy happens IMMEDIATELY inside the callback, while the DLL
    guarantees the pointer is valid. Read-only, same as v6/v7.
    """

    def __init__(self) -> None:
        self.started_at: float | None = None
        # (kind, elapsed, copied bytes or None); kind: init_end/error
        self.events: list[tuple[str, float, bytes | None]] = []
        self.done = threading.Event()

    def _record(self, kind: str, pointer: int | None) -> None:
        elapsed = time.monotonic() - self.started_at if self.started_at else 0.0
        data: bytes | None = None
        if pointer:
            try:
                data = ctypes.string_at(pointer, DUMP_BYTES)
            except Exception:  # noqa: BLE001 - result reports code=None
                data = None
        self.events.append((kind, elapsed, data))
        self.done.set()

    def on_init_end(self, pointer: int | None) -> None:
        self._record("init_end", pointer)

    def on_error(self, pointer: int | None) -> None:
        self._record("error", pointer)


def first_printable_string(data: bytes) -> str | None:
    """First printable ASCII run of length >= 4 (v6 extract, slim)."""
    run: list[str] = []
    for byte in data:
        if 32 <= byte < 127:
            run.append(chr(byte))
        else:
            if len(run) >= 4:
                return "".join(run)
            run = []
    return "".join(run) if len(run) >= 4 else None


def error_summary(data: bytes | None) -> tuple[int | None, str | None]:
    """(int32[0] code, first printable string) from an ErrorInfo copy."""
    if not data or len(data) < 4:
        return None, None
    code = struct.unpack("<i", data[:4])[0]
    return code, first_printable_string(data)


# ----------------------------------------------------------------------
# Child mode: ONE attempt, ONE JSON line on stdout, then exit.
# Diagnostics go to stderr so stdout stays machine-readable.
# ----------------------------------------------------------------------

def child_main(variant: str, s_mode: int, s_system: int | None,
               wait_seconds: float) -> int:
    result: dict = {
        "variant": variant,
        "s_mode": s_mode,
        "s_system": s_system,
        "init_return": None,
        "init_exception": None,
        "callback": "child_error",
        "elapsed": 0.0,
        "error_code": None,
        "error_message": None,
    }

    def emit(code: int) -> int:
        print(json.dumps(result), flush=True)
        return code

    if platform.system() != "Windows":
        result["error_message"] = "not Windows"
        return emit(2)
    if struct.calcsize("P") * 8 != 32:
        result["error_message"] = "not 32-bit Python"
        return emit(2)

    dll_path = find_dll()
    if dll_path is None:
        result["error_message"] = "USBC.dll NOT FOUND"
        return emit(2)

    try:
        os.chdir(dll_path.parent)
    except OSError as exc:
        print(f"child: chdir failed: {exc}", file=sys.stderr)
    if hasattr(os, "add_dll_directory"):
        try:
            os.add_dll_directory(str(dll_path.parent))
        except OSError as exc:
            print(f"child: add_dll_directory note: {exc}", file=sys.stderr)

    try:
        dll = ctypes.CDLL(str(dll_path))  # __cdecl exports
    except OSError as exc:
        result["error_message"] = f"DLL LOAD FAILED: {exc}"
        return emit(1)

    try:
        init_3arg = getattr(dll, MANGLED_INIT_3ARG)
        init_4arg = getattr(dll, MANGLED_INIT_4ARG)
        close_usbc = getattr(dll, MANGLED_CLOSE_USBC)
    except AttributeError as exc:
        result["error_message"] = f"export NOT FOUND: {exc}"
        return emit(1)
    init_3arg.restype = ctypes.c_int
    init_3arg.argtypes = [ctypes.c_short, CALLBACK_TYPE, CALLBACK_TYPE]
    init_4arg.restype = ctypes.c_int
    init_4arg.argtypes = [
        ctypes.c_short, ctypes.c_short, CALLBACK_TYPE, CALLBACK_TYPE]
    close_usbc.restype = None
    close_usbc.argtypes = []

    pump = None
    try:
        pump = getattr(dll, MANGLED_MY_PUMP_MESSAGES)
        pump.restype = ctypes.c_int
        pump.argtypes = []
    except AttributeError:
        print("child: MyPumpMessages not found; no pumping",
              file=sys.stderr)

    log = AttemptLog()
    fn_init_end = CALLBACK_TYPE(log.on_init_end)
    fn_error = CALLBACK_TYPE(log.on_error)
    keep_alive = [fn_init_end, fn_error]  # noqa: F841 - held on purpose

    started = time.monotonic()
    try:
        log.started_at = started
        try:
            if variant == "3arg":
                result["init_return"] = init_3arg(
                    s_mode, fn_init_end, fn_error)
            else:
                result["init_return"] = init_4arg(
                    s_mode, s_system, fn_init_end, fn_error)
        except Exception as exc:  # noqa: BLE001 - report, never hide
            result["init_exception"] = f"{type(exc).__name__}: {exc}"

        deadline = started + wait_seconds
        while not log.done.is_set() and time.monotonic() < deadline:
            if pump is not None:
                try:
                    pump()
                except Exception:  # noqa: BLE001 - best-effort
                    pass
            log.done.wait(timeout=PUMP_INTERVAL)
    finally:
        try:
            close_usbc()
        except Exception as exc:  # noqa: BLE001 - report, never hide
            print(f"child: CloseUSBC EXCEPTION: {exc}", file=sys.stderr)

    if log.events:
        kind, elapsed, data = log.events[0]
    else:
        kind, elapsed, data = "none", time.monotonic() - started, None
    code, message = error_summary(data) if kind == "error" else (None, None)
    result.update({
        "callback": kind,
        "elapsed": round(elapsed, 3),
        "error_code": code,
        "error_message": message,
    })
    return emit(0)


# ----------------------------------------------------------------------
# Parent mode: spawn one fresh child per attempt.
# ----------------------------------------------------------------------

def run_child_attempt(variant: str, s_mode: int, s_system: int | None,
                      wait_seconds: float) -> dict:
    """Spawn a fresh process for one attempt; kill it on overrun."""
    system_arg = "-" if s_system is None else str(s_system)
    command = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--child", variant, str(s_mode), system_arg,
        "--wait", str(wait_seconds),
    ]
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    base = {
        "variant": variant,
        "s_mode": s_mode,
        "s_system": s_system,
        "init_return": None,
        "init_exception": None,
        "callback": "child_error",
        "elapsed": 0.0,
        "error_code": None,
        "error_message": None,
    }
    started = time.monotonic()
    try:
        completed = subprocess.run(
            command, capture_output=True, text=True,
            timeout=wait_seconds + CHILD_TIMEOUT_EXTRA, env=env,
        )
    except subprocess.TimeoutExpired:
        # subprocess.run has already killed the child.
        base.update({
            "callback": "killed",
            "elapsed": round(time.monotonic() - started, 3),
            "error_message": (
                f"child killed after {wait_seconds + CHILD_TIMEOUT_EXTRA:.0f}s "
                "(Initialization itself may have blocked)"),
        })
        return base
    except OSError as exc:
        base["error_message"] = f"could not spawn child: {exc}"
        return base

    # The child prints exactly one JSON line; take the last JSON-looking
    # line defensively in case anything else reached stdout.
    for line in reversed(completed.stdout.splitlines()):
        line = line.strip()
        if line.startswith("{") and line.endswith("}"):
            try:
                parsed = json.loads(line)
            except json.JSONDecodeError:
                continue
            base.update(parsed)
            return base

    base["elapsed"] = round(time.monotonic() - started, 3)
    detail = (completed.stderr or completed.stdout or "").strip()
    base["error_message"] = (
        f"child exit={completed.returncode}, no JSON result"
        + (f": {detail[-300:]}" if detail else ""))
    return base


def format_attempt(index: int, total: int, result: dict) -> str:
    system = "-" if result["s_system"] is None else str(result["s_system"])
    line = (
        f"[{index:>2}/{total}] {result['variant']} "
        f"sMode={result['s_mode']:<3} sSystemType={system:<4} "
        f"init_return={result['init_return']} "
        f"callback={result['callback']:<11} "
        f"elapsed={result['elapsed']:.2f}s"
    )
    if result.get("init_exception"):
        line += f"  EXCEPTION {result['init_exception']}"
    if result["callback"] == "error":
        line += f"  error_code={result['error_code']}"
    if result.get("error_message"):
        line += f"  {result['error_message']!r}"
    return line


def print_summary(results: list[dict], total_planned: int) -> None:
    print("\n" + "=" * 60)
    print(f"Scan summary: {len(results)} of {total_planned} attempts run.")
    by_callback = Counter(r["callback"] for r in results)
    print(f"  callbacks: {dict(by_callback)}")
    error_codes = Counter(
        r["error_code"] for r in results if r["callback"] == "error")
    if error_codes:
        print(f"  error codes: {dict(error_codes)}")
    hangs = [r for r in results if r["callback"] in ("none", "killed")]
    if hangs:
        print("  no-callback attempts -- interesting, send these:")
        for r in hangs:
            system = "-" if r["s_system"] is None else r["s_system"]
            print(f"    {r['variant']} sMode={r['s_mode']} "
                  f"sSystemType={system} init_return={r['init_return']} "
                  f"callback={r['callback']}")
    winner = next((r for r in results if r["callback"] == "init_end"), None)
    if winner:
        system = "-" if winner["s_system"] is None else winner["s_system"]
        print(f"  WINNER: {winner['variant']} sMode={winner['s_mode']} "
              f"sSystemType={system}")
    print("=" * 60)


def report_ini_files(dll_dir: Path) -> None:
    print("Config files next to USBC.dll (names only, contents not read):")
    try:
        present = {entry.name.lower(): entry.name for entry in dll_dir.iterdir()}
    except OSError as exc:
        print(f"  could not list {dll_dir}: {exc}")
        return
    for name in INI_NAMES:
        found = present.get(name)
        print(f"  {name}: {'FOUND as ' + found if found else 'NOT FOUND'}")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="USBC.dll Initialization parameter scan v8 "
        "(fresh child process per attempt). --online is required: "
        "some scanned values may connect to the real robot."
    )
    parser.add_argument(
        "--online", action="store_true",
        help="Required. Acknowledges the scan may connect to the "
        "real robot controller. No motion command is ever sent.",
    )
    parser.add_argument(
        "--wait", type=float, default=None,
        help="Seconds to wait per attempt (default 4, or 2 with --quick).",
    )
    parser.add_argument(
        "--quick", action="store_true",
        help="Use a 2s wait per attempt instead of 4s.",
    )
    parser.add_argument(
        "--child", nargs=3, metavar=("VARIANT", "SMODE", "SSYSTEMTYPE"),
        help="Internal: run ONE attempt and print one JSON line. "
        "SSYSTEMTYPE is '-' for 3arg. Used by the parent scan only.",
    )
    args = parser.parse_args()

    wait_seconds = args.wait if args.wait is not None else (
        2.0 if args.quick else 4.0)

    if args.child:
        variant, s_mode_text, s_system_text = args.child
        s_system = None if s_system_text == "-" else int(s_system_text)
        return child_main(variant, int(s_mode_text), s_system, wait_seconds)

    if not args.online:
        print("REFUSING TO RUN without --online.")
        print("This scan tries many sMode/sSystemType values; some of")
        print("them may connect to the REAL robot controller, so there")
        print("is no simulation-safe way to run it. If Scorbase is")
        print("closed, the controller is on, the area is clear and")
        print("your hand is near the red button, run:")
        print("    py -3.12-32 bridge\\scan_params_v8.py --online")
        print("No motion command exists in this script either way.")
        return 2

    plan = scan_plan()

    print("=" * 60)
    print("USBC.dll Initialization parameter scan v8")
    print("Fresh child process per attempt (v7 proved one process")
    print("is poisoned after its first Initialization).")
    print(f"Attempts planned: {len(plan)} "
          f"(14x 3-arg + 48x 4-arg), wait {wait_seconds:.1f}s each.")
    print(f"Worst case if every attempt times out: "
          f"~{len(plan) * (wait_seconds + SETTLE_SECONDS + 1) / 60:.1f} "
          "minutes. Instant errors make it much faster.")
    print("Stops immediately on fnInitEnd success. Ctrl+C is safe.")
    print("No motion or energise call exists in this script.")
    print("=" * 60)
    print("WARNING: scanned values may connect to the REAL robot.")
    print("Area clear. Hand near the red button. Scorbase closed.")
    print("Controller on. This script still sends no motion command.")
    print()
    print(f"Operating system : {platform.system()} {platform.release()} "
          f"({platform.machine()})")
    print(f"Python           : {platform.python_version()}  "
          f"executable: {sys.executable}")
    bitness = struct.calcsize("P") * 8
    print(f"Python bitness   : {bitness}-bit")

    if platform.system() != "Windows":
        print("\nThis scan only runs on the Windows laptop connected "
              "to the robot.")
        print("Nothing was loaded and nothing was called.")
        return 2
    if bitness != 32:
        print("\nUSBC.dll is 32-bit and cannot load in 64-bit Python.")
        print("Run it like this instead:")
        print("    py -3.12-32 bridge\\scan_params_v8.py --online")
        return 2

    dll_path = find_dll()
    print(f"USBC.dll         : {dll_path if dll_path else 'NOT FOUND'}")
    if dll_path is None:
        print("Set SCORBASE_DIR to your Scorbase folder, e.g.:")
        print(r"    set SCORBASE_DIR=C:\Intelitek\SCORBASE")
        return 2
    report_ini_files(dll_path.parent)
    print()

    results: list[dict] = []
    winner: dict | None = None
    try:
        for index, (variant, s_mode, s_system) in enumerate(plan, start=1):
            result = run_child_attempt(variant, s_mode, s_system, wait_seconds)
            results.append(result)
            print(format_attempt(index, len(plan), result), flush=True)
            if result["callback"] == "init_end":
                winner = result
                break
            time.sleep(SETTLE_SECONDS)
    except KeyboardInterrupt:
        print("\nCtrl+C: scan stopped by user. Partial results below.")

    print_summary(results, len(plan))

    if winner is not None:
        system = "-" if winner["s_system"] is None else winner["s_system"]
        print("\nSTOP HERE: fnInitEnd fired -- Initialization SUCCEEDED.")
        print(f"Winning parameters: variant={winner['variant']} "
              f"sMode={winner['s_mode']} sSystemType={system} "
              f"init_return={winner['init_return']} "
              f"elapsed={winner['elapsed']:.2f}s")
        print("The child already called CloseUSBC and exited.")
        print("Do NOT run anything else. Send this FULL output to Muse.")
        print("Motion stays locked (ROBOT_MOTION_ENABLED=false).")
        return 0

    print("\nNo winning parameters found in this scan.")
    print("Send this FULL output back to Muse. Motion stays locked")
    print("(ROBOT_MOTION_ENABLED=false) until it is reviewed.")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

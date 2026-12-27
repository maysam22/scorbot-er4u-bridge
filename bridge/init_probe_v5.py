"""Initialization probe v5 for Intelitek USBC.dll (SCORBOT-ER 4u).

WHY v5 EXISTS
=============
The v4 probe (bridge/init_probe.py) called the 4-arg overload
Initialization(sMode, 41, fnInitEnd, fnErrMessage) and got NO
callback within 10 s -- in simulation AND online (25 Dec 2026,
controller on, Scorbase closed, driver working after the one-boot
signature bypass, Scorbase itself goes On and the arm homes;
USBC.LOG shows only Scorbase entries, nothing from the probe).

So the driver/hardware path is proven; something about HOW we call
Initialization (or how we wait for its answer) is wrong. v5 tries
ONE variant per process run, so each result is attributable:

    --variant 3arg     3-arg overload: Initialization(sMode,
                       fnInitEnd, fnErrMessage)
                       (?Initialization@@YAHFP6AXPAX@Z1@Z)
    --variant auto     4-arg overload with sSystemType=0
                       (auto-detect instead of explicit 41)
    --variant default  4-arg overload with sMode=0, sSystemType=0
                       ("default / last used" per the reference)
    --variant wait     4-arg (41), then WaitUSBCCommunication()
                       in a DAEMON thread (it may block; the main
                       thread never blocks on it) while pumping
                       MyPumpMessages
    --variant pumpwin  4-arg (41) plus a real Windows message
                       pump (user32 PeekMessage / TranslateMessage
                       / DispatchMessage) alongside MyPumpMessages

SIMULATION BY DEFAULT. Online (sMode=1, the real robot) only with
the explicit --online flag. Exception: --variant default always
passes sMode=0, whatever --online says, because "default" is the
thing being tested; the reference says 0 = default/last used, which
may well mean ONLINE. Treat a default-variant run as a real-robot
run: area clear, hand near the red button, Scorbase closed,
controller on -- even without --online.

This script contains no motion or energise call of any kind. It
calls Initialization (one variant), waits up to 20 s while pumping,
then read-only getters, GetParameterFolder, GetCurrentPosition,
and CloseUSBC() in a finally block.

IMPORTANT: close Scorbase before every run. Only ONE connection to
the DLL/controller is allowed at a time.

RUNNER NOTE -- exact commands (online, one variant at a time)
=============================================================
From the package folder, Scorbase CLOSED, controller ON, area
clear, hand near the red button. Run ONE, send the FULL output to
Muse, wait for review before running the next. Stop as soon as a
variant reports fnInitEnd -- that is the answer; do not run the
rest.

    py -3.12-32 bridge\\init_probe_v5.py --variant 3arg --online
    py -3.12-32 bridge\\init_probe_v5.py --variant auto --online
    py -3.12-32 bridge\\init_probe_v5.py --variant wait --online
    py -3.12-32 bridge\\init_probe_v5.py --variant pumpwin --online
    py -3.12-32 bridge\\init_probe_v5.py --variant default --online

(Simulation versions are the same commands without --online;
remember default still passes sMode=0, see above.)

Notes:
- Standard library only. No pip installs needed.
- Each DLL call is announced (and flushed) BEFORE it runs, so if
  the DLL crashes the process, the last printed line names the
  call that did it.
- Callback pointers are printed as addresses only; the
  ConfigData/ErrorInfo layouts are not verified, so their contents
  are never read.
- The physical red button on the controller is the only emergency
  cut-off. This probe never asks the robot to do anything, but it
  does not replace that button either.
"""
from __future__ import annotations

import argparse
import ctypes
import os
import platform
import struct
import sys
import threading
import time
from pathlib import Path

DEFAULT_DLL = Path(r"C:\Intelitek\SCORBASE\BIN\USBC.dll")

# Mode / system-type values from the USBC function reference.
MODE_DEFAULT = 0
MODE_ONLINE = 1        # real robot -- only with explicit --online
MODE_SIMULATION = 2    # default in this probe: cannot touch the robot
SYSTEM_AUTO = 0
SYSTEM_ER4USB = 41     # SCORBOT-ER 4u USB controller

WAIT_SECONDS = 20.0    # v4 waited 10 s; v5 allows 20 s
PUMP_INTERVAL = 0.05   # pump every ~50 ms while waiting

VARIANTS = ("3arg", "auto", "default", "wait", "pumpwin")

# Mangled export names, demangled with llvm-undname from the actual
# export list; see docs/dll-exports-decoded.md. __cdecl => CDLL.
MANGLED_INIT_3ARG = "?Initialization@@YAHFP6AXPAX@Z1@Z"    # (short, cb, cb)
MANGLED_INIT_4ARG = "?Initialization@@YAHFFP6AXPAX@Z1@Z"   # (short, short, cb, cb)
MANGLED_CLOSE_USBC = "?CloseUSBC@@YAXXZ"
MANGLED_GET_CURRENT_POSITION = "?GetCurrentPosition@@YAHPAY07J00@Z"
MANGLED_MY_PUMP_MESSAGES = "?MyPumpMessages@@YAHXZ"
MANGLED_GET_PARAMETER_FOLDER = "?GetParameterFolder@@YAHPAD@Z"
MANGLED_WAIT_COMM = "?WaitUSBCCommunication@@YAHXZ"       # int (void)

INI_NAMES = ("usbc.ini", "er4conf.ini")

GETTERS = {
    "?GetVersion@@YAHPAK@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_ulong)]),
    "?GetUSBDeviceNumber@@YAHPAH@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_int)]),
    "?IsOnLineOk@@YAHXZ": (ctypes.c_int, []),
    "?IsEmergency@@YAHXZ": (ctypes.c_int, []),
    "?GetMode@@YAFXZ": (ctypes.c_short, []),
}

# void (__cdecl *)(void *) -- the CallBackFun type.
CALLBACK_TYPE = ctypes.CFUNCTYPE(None, ctypes.c_void_p)

PM_REMOVE = 0x0001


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


class CallbackLog:
    """Records which Initialization callback fired, and when."""

    def __init__(self) -> None:
        self.started_at: float | None = None
        self.events: list[tuple[str, float, int | None]] = []
        self.init_end = threading.Event()
        self.error = threading.Event()

    def _record(self, name: str, pointer: int | None) -> None:
        elapsed = time.monotonic() - self.started_at if self.started_at else 0.0
        self.events.append((name, elapsed, pointer))

    def on_init_end(self, pointer: int | None) -> None:
        self._record("fnInitEnd (SUCCESS, ConfigData*)", pointer)
        self.init_end.set()

    def on_error(self, pointer: int | None) -> None:
        self._record("fnErrMessage (ERROR, ErrorInfo*)", pointer)
        self.error.set()


def call_getter(dll, mangled: str, restype, argtypes, out_value=None) -> None:
    label = mangled.split("@@")[0].lstrip("?")
    print(f"Calling {label} ...", flush=True)
    try:
        func = getattr(dll, mangled)
    except AttributeError:
        print(f"  {label}: EXPORT NOT FOUND in this DLL ({mangled})")
        return
    func.restype = restype
    func.argtypes = argtypes
    try:
        if out_value is not None:
            rc = func(ctypes.byref(out_value))
            print(f"  {label}: return={rc}  out_value={out_value.value}")
        else:
            rc = func()
            print(f"  {label}: return={rc}")
    except Exception as exc:  # noqa: BLE001 - report, never hide
        print(f"  {label}: EXCEPTION {type(exc).__name__}: {exc}")


def call_get_current_position(dll) -> None:
    print("Calling GetCurrentPosition ...", flush=True)
    try:
        func = getattr(dll, MANGLED_GET_CURRENT_POSITION)
    except AttributeError:
        print(f"  GetCurrentPosition: EXPORT NOT FOUND ({MANGLED_GET_CURRENT_POSITION})")
        return
    array_type = ctypes.c_long * 8
    func.restype = ctypes.c_int
    func.argtypes = [ctypes.POINTER(array_type)] * 3
    arrays = [array_type(*([0] * 8)) for _ in range(3)]
    try:
        rc = func(*(ctypes.byref(a) for a in arrays))
        print(f"  GetCurrentPosition: return={rc}")
        for index, array in enumerate(arrays, start=1):
            print(f"    array{index} = {list(array)}")
        print("    (Units/meaning of these arrays still unverified.")
        print("     Values only, no guessing.)")
    except Exception as exc:  # noqa: BLE001 - report, never hide
        print(f"  GetCurrentPosition: EXCEPTION {type(exc).__name__}: {exc}")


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


def call_get_parameter_folder(dll) -> None:
    print("Calling GetParameterFolder ...", flush=True)
    try:
        func = getattr(dll, MANGLED_GET_PARAMETER_FOLDER)
    except AttributeError:
        print(f"  GetParameterFolder: EXPORT NOT FOUND ({MANGLED_GET_PARAMETER_FOLDER})")
        return
    func.restype = ctypes.c_int
    func.argtypes = [ctypes.c_char_p]
    buffer = ctypes.create_string_buffer(512)
    try:
        rc = func(buffer)
        print(f"  GetParameterFolder: return={rc}  folder={buffer.value!r}")
    except Exception as exc:  # noqa: BLE001 - report, never hide
        print(f"  GetParameterFolder: EXCEPTION {type(exc).__name__}: {exc}")


class WaitCommThread:
    """Runs WaitUSBCCommunication() on a daemon thread.

    Its blocking behaviour is unknown; it may wait until init
    completes, or forever. Daemon thread + main-thread timeout
    reporting means this probe can never hang on it. If it is still
    blocked at the end, that fact is printed before CloseUSBC, and
    process exit abandons the thread.
    """

    def __init__(self, dll) -> None:
        self.dll = dll
        self.thread: threading.Thread | None = None
        self.started_at: float | None = None
        self.finished_at: float | None = None
        self.result: int | None = None
        self.exception: str | None = None
        self.missing_export = False

    def start(self) -> None:
        try:
            func = getattr(self.dll, MANGLED_WAIT_COMM)
        except AttributeError:
            self.missing_export = True
            print(f"WaitUSBCCommunication export NOT FOUND ({MANGLED_WAIT_COMM});")
            print("variant 'wait' cannot test anything on this DLL.")
            return
        func.restype = ctypes.c_int
        func.argtypes = []

        def run() -> None:
            # Announced from the thread itself, flushed, before the
            # call -- if this call crashes the process, the last
            # line names it.
            print("Calling WaitUSBCCommunication (daemon thread) ...", flush=True)
            try:
                self.result = func()
            except Exception as exc:  # noqa: BLE001 - report, never hide
                self.exception = f"{type(exc).__name__}: {exc}"
            self.finished_at = time.monotonic()
            print(f"WaitUSBCCommunication returned: result={self.result} "
                  f"exception={self.exception}", flush=True)

        self.started_at = time.monotonic()
        self.thread = threading.Thread(
            target=run, name="wait-usbc-communication", daemon=True
        )
        self.thread.start()

    def report(self) -> None:
        if self.missing_export:
            print("WaitUSBCCommunication: export missing, never called.")
        elif self.thread is None:
            print("WaitUSBCCommunication: not started.")
        elif self.finished_at is not None:
            elapsed = self.finished_at - (self.started_at or self.finished_at)
            print(f"WaitUSBCCommunication: finished after {elapsed:.2f}s, "
                  f"return={self.result}, exception={self.exception}")
        else:
            elapsed = time.monotonic() - (self.started_at or time.monotonic())
            print(f"WaitUSBCCommunication: STILL BLOCKED after {elapsed:.1f}s "
                  "on its daemon thread (main thread was never blocked).")
            print("  CloseUSBC will now be called while that thread is "
                  "inside the DLL; process exit abandons the thread.")


class WinMessagePump:
    """Real Windows message pump via user32 (variant 'pumpwin').

    MyPumpMessages may only pump the DLL's own queue; if the DLL
    posts messages to the calling thread's Windows queue and
    expects a GUI-style loop, a console process must dispatch them
    itself. PeekMessage with PM_REMOVE drains without blocking.
    """

    def __init__(self) -> None:
        self.user32 = None
        self.msg = None
        self.dispatched = 0
        self.errors = 0
        self.first_error: str | None = None

    def setup(self) -> bool:
        print("Loading user32 and preparing MSG structure ...", flush=True)
        try:
            from ctypes import wintypes

            class MSG(ctypes.Structure):
                _fields_ = [
                    ("hwnd", wintypes.HWND),
                    ("message", wintypes.UINT),
                    ("wParam", wintypes.WPARAM),
                    ("lParam", wintypes.LPARAM),
                    ("time", wintypes.DWORD),
                    ("pt", wintypes.POINT),
                ]

            self.user32 = ctypes.WinDLL("user32")
            self.user32.PeekMessageW.argtypes = [
                ctypes.POINTER(MSG), wintypes.HWND,
                wintypes.UINT, wintypes.UINT, wintypes.UINT,
            ]
            self.user32.PeekMessageW.restype = wintypes.BOOL
            self.user32.TranslateMessage.argtypes = [ctypes.POINTER(MSG)]
            self.user32.TranslateMessage.restype = wintypes.BOOL
            self.user32.DispatchMessageW.argtypes = [ctypes.POINTER(MSG)]
            self.user32.DispatchMessageW.restype = wintypes.LPARAM
            self.msg = MSG()
        except Exception as exc:  # noqa: BLE001 - report, never hide
            print(f"  user32 setup FAILED: {type(exc).__name__}: {exc}")
            self.user32 = None
            return False
        print("  user32 ready. PeekMessage/TranslateMessage/DispatchMessage "
              "will run every pump cycle.", flush=True)
        return True

    def pump_once(self) -> None:
        """Drain all queued messages for this thread (non-blocking)."""
        if self.user32 is None:
            return
        try:
            while self.user32.PeekMessageW(
                ctypes.byref(self.msg), None, 0, 0, PM_REMOVE
            ):
                self.user32.TranslateMessage(ctypes.byref(self.msg))
                self.user32.DispatchMessageW(ctypes.byref(self.msg))
                self.dispatched += 1
        except Exception as exc:  # noqa: BLE001 - count, never hide
            self.errors += 1
            if self.first_error is None:
                self.first_error = f"{type(exc).__name__}: {exc}"

    def report(self) -> None:
        print(f"Windows message pump: {self.dispatched} message(s) dispatched"
              + (f", {self.errors} error(s), first: {self.first_error}"
                 if self.errors else ", no errors."))


def variant_plan(variant: str, online: bool) -> tuple[int, int | None, str]:
    """Return (sMode, sSystemType or None for 3-arg, description)."""
    mode = MODE_ONLINE if online else MODE_SIMULATION
    if variant == "3arg":
        return mode, None, f"3-arg Initialization(sMode={mode}, fnInitEnd, fnErrMessage)"
    if variant == "auto":
        return mode, SYSTEM_AUTO, (
            f"4-arg Initialization(sMode={mode}, sSystemType=0 auto-detect, "
            "fnInitEnd, fnErrMessage)"
        )
    if variant == "default":
        return MODE_DEFAULT, SYSTEM_AUTO, (
            "4-arg Initialization(sMode=0 default/last-used, "
            "sSystemType=0 auto-detect, fnInitEnd, fnErrMessage) "
            "-- sMode=0 regardless of --online"
        )
    if variant == "wait":
        return mode, SYSTEM_ER4USB, (
            f"4-arg Initialization(sMode={mode}, sSystemType=41, ...) "
            "then WaitUSBCCommunication on a daemon thread"
        )
    if variant == "pumpwin":
        return mode, SYSTEM_ER4USB, (
            f"4-arg Initialization(sMode={mode}, sSystemType=41, ...) "
            "plus real Windows message pump"
        )
    raise ValueError(f"unknown variant {variant!r}")  # argparse prevents this


def main() -> int:
    parser = argparse.ArgumentParser(
        description="USBC.dll Initialization probe v5: one variant per run, "
        "simulation by default."
    )
    parser.add_argument(
        "--variant", required=True, choices=VARIANTS,
        help="Which Initialization variant to test in this process.",
    )
    parser.add_argument(
        "--online", action="store_true",
        help="Use ONLINE mode (sMode=1, the real robot). "
        "Variant 'default' passes sMode=0 either way.",
    )
    parser.add_argument(
        "--wait", type=float, default=WAIT_SECONDS,
        help=f"Seconds to wait for a callback (default {WAIT_SECONDS:.0f}).",
    )
    args = parser.parse_args()

    s_mode, s_system, plan = variant_plan(args.variant, args.online)
    real_robot = args.online or args.variant == "default"
    mode_name = (
        "ONLINE (real robot)" if s_mode == MODE_ONLINE
        else "DEFAULT sMode=0 (treat as real robot)"
        if s_mode == MODE_DEFAULT
        else "SIMULATION (no real robot)"
    )

    print("=" * 60)
    print("USBC.dll Initialization probe v5")
    print(f"Variant: {args.variant} -- {plan}")
    print(f"Mode: {mode_name}  (sMode={s_mode}"
          + (f", sSystemType={s_system})" if s_system is not None else ", 3-arg)"))
    print(f"Waiting up to {args.wait:.0f} seconds for a callback.")
    print("No motion or energise call exists in this script.")
    print("=" * 60)
    if real_robot:
        print("WARNING: this run connects to the REAL robot controller.")
        print("Area clear. Hand near the red button. Scorbase closed.")
        print("Controller on. This script still sends no motion command.")
    else:
        print("Simulation mode: the real robot is not contacted.")
    print("IMPORTANT: Scorbase must be CLOSED. Only one connection is allowed.")
    print()
    print(f"Operating system : {platform.system()} {platform.release()} ({platform.machine()})")
    print(f"Python           : {platform.python_version()}  executable: {sys.executable}")
    bitness = struct.calcsize("P") * 8
    print(f"Python bitness   : {bitness}-bit")

    if platform.system() != "Windows":
        print("\nThis probe only runs on the Windows laptop connected to the robot.")
        print("Nothing was loaded and nothing was called.")
        return 2
    if bitness != 32:
        print("\nUSBC.dll is 32-bit and cannot load in 64-bit Python.")
        print("Run it like this instead:")
        print(f"    py -3.12-32 bridge\\init_probe_v5.py --variant {args.variant}"
              + (" --online" if args.online else ""))
        return 2

    dll_path = find_dll()
    print(f"USBC.dll         : {dll_path if dll_path else 'NOT FOUND'}")
    if dll_path is None:
        print("Set SCORBASE_DIR to your Scorbase folder, e.g.:")
        print(r"    set SCORBASE_DIR=C:\Intelitek\SCORBASE")
        return 2

    print(f"Working directory before chdir: {Path.cwd()}")
    try:
        os.chdir(dll_path.parent)
    except OSError as exc:
        print(f"chdir to DLL folder FAILED: {exc}")
        print("Continuing anyway; send this full output back to Muse.")
    print(f"Working directory now          : {Path.cwd()}")
    report_ini_files(dll_path.parent)
    print()

    if hasattr(os, "add_dll_directory"):
        try:
            os.add_dll_directory(str(dll_path.parent))
        except OSError as exc:
            print(f"add_dll_directory note: {exc}")

    print("\nLoading DLL ...", flush=True)
    try:
        dll = ctypes.CDLL(str(dll_path))  # __cdecl exports
    except OSError as exc:
        print(f"DLL LOAD FAILED: {exc}")
        print("Send this full output back to Muse.")
        return 1
    print("DLL loaded OK.\n")

    mangled = MANGLED_INIT_3ARG if args.variant == "3arg" else MANGLED_INIT_4ARG
    try:
        initialization = getattr(dll, mangled)
    except AttributeError:
        print(f"Initialization export NOT FOUND ({mangled})")
        print("Send this full output back to Muse.")
        return 1
    initialization.restype = ctypes.c_int  # documented bool; print raw value
    if args.variant == "3arg":
        initialization.argtypes = [ctypes.c_short, CALLBACK_TYPE, CALLBACK_TYPE]
    else:
        initialization.argtypes = [
            ctypes.c_short, ctypes.c_short, CALLBACK_TYPE, CALLBACK_TYPE,
        ]

    log = CallbackLog()
    # Keep these ctypes callback objects alive for the whole probe.
    fn_init_end = CALLBACK_TYPE(log.on_init_end)
    fn_error = CALLBACK_TYPE(log.on_error)
    keep_alive = [fn_init_end, fn_error]  # noqa: F841 - held on purpose

    wait_comm = WaitCommThread(dll) if args.variant == "wait" else None
    win_pump = WinMessagePump() if args.variant == "pumpwin" else None

    try:
        print(f"Calling {plan} ...", flush=True)
        log.started_at = time.monotonic()
        try:
            if args.variant == "3arg":
                init_return = initialization(s_mode, fn_init_end, fn_error)
            else:
                init_return = initialization(
                    s_mode, s_system, fn_init_end, fn_error
                )
        except Exception as exc:  # noqa: BLE001 - report, never hide
            print(f"  Initialization: EXCEPTION {type(exc).__name__}: {exc}")
        else:
            print(f"  Initialization return value = {init_return}")
            print("  (Return value alone does NOT prove success.")
            print("   Only the fnInitEnd callback proves success.)")

        if wait_comm is not None:
            wait_comm.start()
        if win_pump is not None:
            win_pump.setup()

        pump = None
        try:
            pump = getattr(dll, MANGLED_MY_PUMP_MESSAGES)
            pump.restype = ctypes.c_int
            pump.argtypes = []
        except AttributeError:
            print(f"MyPumpMessages export NOT FOUND ({MANGLED_MY_PUMP_MESSAGES});")
            print("waiting without MyPumpMessages pumping.")

        print(f"\nWaiting up to {args.wait:.0f} seconds for a callback "
              f"(pumping every ~{PUMP_INTERVAL * 1000:.0f} ms) ...", flush=True)
        deadline = time.monotonic() + args.wait
        next_report = time.monotonic()
        pump_calls = 0
        pump_errors = 0
        first_pump_error: str | None = None
        while time.monotonic() < deadline:
            if log.init_end.is_set() or log.error.is_set():
                break
            if pump is not None:
                try:
                    pump()
                    pump_calls += 1
                except Exception as exc:  # noqa: BLE001 - count, never hide
                    pump_errors += 1
                    if first_pump_error is None:
                        first_pump_error = f"{type(exc).__name__}: {exc}"
            if win_pump is not None:
                win_pump.pump_once()
            now = time.monotonic()
            if now >= next_report:
                extra = ""
                if win_pump is not None:
                    extra = f", win messages dispatched: {win_pump.dispatched}"
                if wait_comm is not None and wait_comm.thread is not None:
                    extra = (", WaitUSBCCommunication: "
                             + ("returned" if wait_comm.finished_at else "blocked"))
                print(f"  waiting ... {deadline - now:.0f}s left "
                      f"(MyPumpMessages calls so far: {pump_calls}{extra})",
                      flush=True)
                next_report = now + 1.0
            log.init_end.wait(timeout=PUMP_INTERVAL)
        print(f"MyPumpMessages called {pump_calls} time(s)"
              + (f", {pump_errors} error(s), first: {first_pump_error}"
                 if pump_errors else ", no errors."))
        if win_pump is not None:
            win_pump.report()
        if wait_comm is not None:
            wait_comm.report()

        print("\nCallback result:")
        if log.events:
            for name, elapsed, pointer in log.events:
                address = f"0x{pointer:08X}" if pointer else "NULL"
                print(f"  {name} fired after {elapsed:.2f}s, pointer={address}")
                print("    (Pointer printed only. Struct layout not verified,")
                print("     so the contents were not read.)")
        else:
            print(f"  NO callback fired within {args.wait:.0f} seconds "
                  f"for variant '{args.variant}'.")
            print("  Send this FULL output to Muse before trying")
            print("  the next variant. One variant per run, on purpose.")

        if log.init_end.is_set():
            print(f"\nInitialization SUCCEEDED (fnInitEnd fired) "
                  f"with variant '{args.variant}'.")
            print("STOP HERE: do not run the remaining variants.")
        elif log.error.is_set():
            print(f"\nInitialization FAILED (fnErrMessage fired) "
                  f"with variant '{args.variant}'.")
        else:
            print(f"\nInitialization result UNKNOWN (timeout, no callback) "
                  f"for variant '{args.variant}'.")

        print("\nRead-only getters after Initialization:")
        call_getter(dll, "?GetVersion@@YAHPAK@Z", *GETTERS["?GetVersion@@YAHPAK@Z"],
                    out_value=ctypes.c_ulong(0))
        call_getter(dll, "?GetUSBDeviceNumber@@YAHPAH@Z",
                    *GETTERS["?GetUSBDeviceNumber@@YAHPAH@Z"],
                    out_value=ctypes.c_int(-1))
        call_getter(dll, "?IsOnLineOk@@YAHXZ", *GETTERS["?IsOnLineOk@@YAHXZ"])
        if s_mode == MODE_SIMULATION:
            print("    (IsOnLineOk = 0/false in SIMULATION is expected by")
            print("     design -- no real controller is online. Not a failure.)")
        call_getter(dll, "?IsEmergency@@YAHXZ", *GETTERS["?IsEmergency@@YAHXZ"])
        call_getter(dll, "?GetMode@@YAFXZ", *GETTERS["?GetMode@@YAFXZ"])
        call_get_parameter_folder(dll)
        call_get_current_position(dll)
    finally:
        print("\nCalling CloseUSBC() to release the connection ...", flush=True)
        try:
            close_usbc = getattr(dll, MANGLED_CLOSE_USBC)
            close_usbc.restype = None
            close_usbc.argtypes = []
            close_usbc()
            print("  CloseUSBC done.")
        except Exception as exc:  # noqa: BLE001 - report, never hide
            print(f"  CloseUSBC: EXCEPTION {type(exc).__name__}: {exc}")

    print("\nProbe v5 finished. No motion or energise call was made.")
    print("The robot was not asked to do anything.")
    print("Send this FULL output back to Muse. Motion stays locked")
    print("(ROBOT_MOTION_ENABLED=false) until it is reviewed.")
    return 0 if log.init_end.is_set() else 1


if __name__ == "__main__":
    raise SystemExit(main())

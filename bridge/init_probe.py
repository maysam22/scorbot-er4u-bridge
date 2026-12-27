"""Initialization probe for Intelitek USBC.dll (SCORBOT-ER 4u).

SIMULATION BY DEFAULT -- DOES NOT TOUCH THE REAL ROBOT.
=======================================================
This script calls Initialization() in SIMULATION mode (sMode=2),
waits for its callbacks, then calls read-only getters, then
CloseUSBC(). In simulation mode the DLL behaves as if a robot is
online and homed, but no real robot is contacted and nothing moves.

Online mode (sMode=1, the real robot) is used ONLY if you pass the
explicit flag:

    py -3.12-32 bridge\\init_probe.py --online

Do NOT use --online yet. First run simulation, send the full output
to Muse, and wait for review. Even in online mode this script calls
no Home, Move, gripper, Control or Stop function -- those names are
not referenced in this file at all. But Initialization itself opens
the one allowed connection to the controller, so treat --online as
a real-robot step: area clear, hand near the red stop.

IMPORTANT: close Scorbase before running this. Only ONE connection
to the DLL/controller is allowed at a time. If Scorbase is open,
Initialization can fail or hang.

What the function reference says (USBC-document.pdf, found
25 Dec 2026; see docs/dll-exports-decoded.md):

    bool Initialization(short sMode [, short sSystemType],
                        CallBackFun fnInitEnd,
                        CallBackFun fnErrMessage);

    sMode       0 = default, 1 = online (real robot),
                2 = simulation
    sSystemType 0 = auto-detect, 41 = ER4USB (this robot)
    fnInitEnd   called with a ConfigData* when init SUCCEEDS
    fnErrMessage called with an ErrorInfo* when init FAILS

The return value alone does NOT prove success. Only the fnInitEnd
callback proves it. So this probe waits up to 10 seconds, records
which callback fires and when, and prints everything. The callback
pointers are printed as addresses only -- the ConfigData/ErrorInfo
layouts are not verified yet, so this probe does not read them.

First simulation run (Maysam's laptop, 25 Dec 2026): Initialization
returned 0, NO callback fired within 8 s, and every getter still
returned 0. Two likely causes, both addressed in this version:

1. Config files. The reference says usbc.ini must sit with
   usbc.dll; it points to er4conf.ini and the log file, and
   er4conf.ini points to the PAR parameter folders. If the DLL
   looks for those files relative to the process working directory,
   running from the package folder means it never finds them. So
   this probe now chdir()s into the DLL's own folder before loading
   it, prints the working directory, and lists whether usbc.ini /
   er4conf.ini are present there (names only, contents not read).
2. Message pump. The DLL exports MyPumpMessages() (bool, no args),
   which strongly suggests it posts Windows messages and expects
   the host application to pump them; without pumping, the init
   callbacks may never be delivered in a console process. The wait
   loop now calls MyPumpMessages() every ~50-100 ms while waiting.

Note: IsOnLineOk returning false/0 in SIMULATION mode is expected
by design (no real controller is online); it is not by itself a
failure sign. The callback is still the success criterion.

Why this step: the read-only probe on Maysam's laptop (25 Dec 2026)
showed the DLL loads in 32-bit Python and its getters return 0 with
values 0 / -1 before Initialization, with no crash. That means the
getters need an initialised session first. This probe creates that
session in simulation and asks the same getters again, plus
GetCurrentPosition, to see what changes.

Run it with 32-bit Python on the Windows laptop, from the package
folder, with Scorbase CLOSED:

    py -3.12-32 bridge\\init_probe.py

Send the FULL output back to Muse. Motion stays locked
(ROBOT_MOTION_ENABLED=false) until the output is reviewed.

Notes:
- Standard library only. No pip installs needed.
- Each call is announced (and flushed) BEFORE it runs, so if the
  DLL crashes the process, the last printed line names the call
  that did it.
- The physical red stop on the controller is the only emergency
  stop. This probe never asks the robot to move, but it does not
  replace the red stop either.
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

WAIT_SECONDS = 10.0    # reference suggests ~5 s timeout; we allow 10
PUMP_INTERVAL = 0.05   # call MyPumpMessages() every ~50 ms while waiting

# Mangled export names. Decoded with llvm-undname from Maysam's
# actual export list; see docs/dll-exports-decoded.md. __cdecl =>
# ctypes.CDLL (not WinDLL, which is __stdcall).
MANGLED_INITIALIZATION = "?Initialization@@YAHFFP6AXPAX@Z1@Z"  # 4-arg overload
MANGLED_CLOSE_USBC = "?CloseUSBC@@YAXXZ"
MANGLED_GET_CURRENT_POSITION = "?GetCurrentPosition@@YAHPAY07J00@Z"
MANGLED_MY_PUMP_MESSAGES = "?MyPumpMessages@@YAHXZ"        # bool MyPumpMessages(void)
MANGLED_GET_PARAMETER_FOLDER = "?GetParameterFolder@@YAHPAD@Z"  # int GetParameterFolder(char *)

# Config files the reference says must sit with usbc.dll. usbc.ini
# points to er4conf.ini + the log; er4conf.ini points to the PAR
# parameter folders. Checked case-insensitively, names only.
INI_NAMES = ("usbc.ini", "er4conf.ini")

# Read-only getters: mangled name -> (restype, argtypes).
GETTERS = {
    "?GetVersion@@YAHPAK@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_ulong)]),
    "?GetUSBDeviceNumber@@YAHPAH@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_int)]),
    "?IsOnLineOk@@YAHXZ": (ctypes.c_int, []),
    "?IsEmergency@@YAHXZ": (ctypes.c_int, []),
    "?GetMode@@YAFXZ": (ctypes.c_short, []),
}

# void (__cdecl *)(void *) -- the CallBackFun type.
CALLBACK_TYPE = ctypes.CFUNCTYPE(None, ctypes.c_void_p)


def find_dll() -> Path | None:
    """Locate USBC.dll: USBC_DLL_PATH, then SCORBASE_DIR, then default.

    Same logic as bridge/dll_probe.py.
    """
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
    """Records which Initialization callback fired, and when.

    Callbacks may run on a DLL-owned thread, so recording is kept
    minimal: append to a list and set an Event. Printing happens
    later, on the main thread.
    """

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
    """Call one read-only getter, printing return code and out value."""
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
    """GetCurrentPosition(long[8], long[8], long[8]) -- read-only."""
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
        print("    (What these numbers mean -- joints, XYZ, encoder counts,")
        print("     units -- is not verified yet. Values only, no guessing.)")
    except Exception as exc:  # noqa: BLE001 - report, never hide
        print(f"  GetCurrentPosition: EXCEPTION {type(exc).__name__}: {exc}")


def report_ini_files(dll_dir: Path) -> None:
    """List usbc.ini / er4conf.ini presence next to the DLL (names only)."""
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
    """GetParameterFolder(char buffer) -- read-only, shows PAR folder path."""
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


def main() -> int:
    parser = argparse.ArgumentParser(
        description="USBC.dll Initialization probe (simulation by default)."
    )
    parser.add_argument(
        "--online",
        action="store_true",
        help="Use ONLINE mode (sMode=1, the real robot). "
        "Do not use until Muse has reviewed the simulation output.",
    )
    args = parser.parse_args()

    mode = MODE_ONLINE if args.online else MODE_SIMULATION
    mode_name = "ONLINE (real robot)" if args.online else "SIMULATION (no real robot)"

    print("=" * 60)
    print("USBC.dll Initialization probe")
    print(f"Mode: {mode_name}  (sMode={mode}, sSystemType={SYSTEM_ER4USB} ER4USB)")
    print("No Home, no Move, no gripper, no Control, no Stop in this script.")
    print("=" * 60)
    if args.online:
        print("WARNING: --online connects to the REAL robot controller.")
        print("Area clear. Hand near the red stop. Scorbase must be closed.")
        print("This script still sends no motion command.")
    else:
        print("Simulation mode: the DLL acts as if a robot is online and")
        print("homed, but the real robot is not contacted. Nothing can move.")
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
        print("    py -3.12-32 bridge\\init_probe.py")
        return 2

    dll_path = find_dll()
    print(f"USBC.dll         : {dll_path if dll_path else 'NOT FOUND'}")
    if dll_path is None:
        print("Set SCORBASE_DIR to your Scorbase folder, e.g.:")
        print(r"    set SCORBASE_DIR=C:\Intelitek\SCORBASE")
        return 2

    # The reference says usbc.ini must sit with usbc.dll (it points to
    # er4conf.ini + log; er4conf.ini points to the PAR folders). If the
    # DLL resolves those relative to the working directory, running
    # from the package folder hides them -- the likely cause of the
    # first simulation run timing out with no callback (25 Dec 2026).
    # So move into the DLL's own folder before loading it.
    print(f"Working directory before chdir: {Path.cwd()}")
    try:
        os.chdir(dll_path.parent)
    except OSError as exc:
        print(f"chdir to DLL folder FAILED: {exc}")
        print("Continuing anyway; send this full output back to Muse.")
    print(f"Working directory now          : {Path.cwd()}")
    report_ini_files(dll_path.parent)
    print()

    # Let Windows find any sibling DLLs USBC.dll itself depends on.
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

    try:
        initialization = getattr(dll, MANGLED_INITIALIZATION)
    except AttributeError:
        print(f"Initialization export NOT FOUND ({MANGLED_INITIALIZATION})")
        print("Send this full output back to Muse.")
        return 1
    initialization.restype = ctypes.c_int  # documented as bool; print raw value
    initialization.argtypes = [
        ctypes.c_short,   # sMode
        ctypes.c_short,   # sSystemType
        CALLBACK_TYPE,    # fnInitEnd
        CALLBACK_TYPE,    # fnErrMessage
    ]

    log = CallbackLog()
    # Keep these ctypes callback objects alive for the whole probe.
    # If Python garbage-collects them, the DLL would call freed memory.
    fn_init_end = CALLBACK_TYPE(log.on_init_end)
    fn_error = CALLBACK_TYPE(log.on_error)
    keep_alive = [fn_init_end, fn_error]  # noqa: F841 - held on purpose

    init_return: int | None = None
    try:
        print(f"Calling Initialization(sMode={mode}, sSystemType={SYSTEM_ER4USB}, "
              "fnInitEnd, fnErrMessage) ...", flush=True)
        log.started_at = time.monotonic()
        try:
            init_return = initialization(mode, SYSTEM_ER4USB, fn_init_end, fn_error)
        except Exception as exc:  # noqa: BLE001 - report, never hide
            print(f"  Initialization: EXCEPTION {type(exc).__name__}: {exc}")
        else:
            print(f"  Initialization return value = {init_return}")
            print("  (Return value alone does NOT prove success.")
            print("   Only the fnInitEnd callback proves success.)")

        # The DLL exports MyPumpMessages(): it likely posts Windows
        # messages and the init callbacks are only delivered while
        # the host pumps them. The first simulation run waited
        # without pumping and no callback arrived in 8 s, so now we
        # pump every ~50 ms for up to 10 s.
        pump = None
        try:
            pump = getattr(dll, MANGLED_MY_PUMP_MESSAGES)
            pump.restype = ctypes.c_int  # documented bool; print raw if needed
            pump.argtypes = []
        except AttributeError:
            print(f"MyPumpMessages export NOT FOUND ({MANGLED_MY_PUMP_MESSAGES});")
            print("waiting without pumping.")

        print(f"\nWaiting up to {WAIT_SECONDS:.0f} seconds for a callback "
              f"(pumping MyPumpMessages every ~{PUMP_INTERVAL * 1000:.0f} ms) ...",
              flush=True)
        deadline = time.monotonic() + WAIT_SECONDS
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
            now = time.monotonic()
            if now >= next_report:
                print(f"  waiting ... {deadline - now:.0f}s left "
                      f"(pump calls so far: {pump_calls})", flush=True)
                next_report = now + 1.0
            # Short sleep: also gives a DLL callback thread room to run.
            log.init_end.wait(timeout=PUMP_INTERVAL)
        print(f"MyPumpMessages called {pump_calls} time(s)"
              + (f", {pump_errors} error(s), first: {first_pump_error}"
                 if pump_errors else ", no errors."))

        print("\nCallback result:")
        if log.events:
            for name, elapsed, pointer in log.events:
                address = f"0x{pointer:08X}" if pointer else "NULL"
                print(f"  {name} fired after {elapsed:.2f}s, pointer={address}")
                print("    (Pointer printed only. Struct layout not verified,")
                print("     so the contents were not read.)")
        else:
            print(f"  NO callback fired within {WAIT_SECONDS:.0f} seconds,")
            print("  even with MyPumpMessages pumping and the working")
            print("  directory set to the DLL folder.")
            print("  Possible reasons: Scorbase still open (only one")
            print("  connection allowed), usbc.ini/er4conf.ini missing")
            print("  or pointing at wrong paths (see the listing above),")
            print("  or controller off/unplugged (online mode).")
            print("  Do not retry with --online. Send this output to Muse.")

        if log.init_end.is_set():
            print("\nInitialization SUCCEEDED (fnInitEnd fired).")
        elif log.error.is_set():
            print("\nInitialization FAILED (fnErrMessage fired).")
        else:
            print("\nInitialization result UNKNOWN (timeout, no callback).")

        print("\nRead-only getters after Initialization:")
        call_getter(dll, "?GetVersion@@YAHPAK@Z", *GETTERS["?GetVersion@@YAHPAK@Z"],
                    out_value=ctypes.c_ulong(0))
        call_getter(dll, "?GetUSBDeviceNumber@@YAHPAH@Z",
                    *GETTERS["?GetUSBDeviceNumber@@YAHPAH@Z"],
                    out_value=ctypes.c_int(-1))
        call_getter(dll, "?IsOnLineOk@@YAHXZ", *GETTERS["?IsOnLineOk@@YAHXZ"])
        if not args.online:
            print("    (IsOnLineOk = 0/false in SIMULATION is expected by")
            print("     design -- no real controller is online. Not a failure.)")
        call_getter(dll, "?IsEmergency@@YAHXZ", *GETTERS["?IsEmergency@@YAHXZ"])
        call_getter(dll, "?GetMode@@YAFXZ", *GETTERS["?GetMode@@YAFXZ"])
        call_get_parameter_folder(dll)
        call_get_current_position(dll)
    finally:
        # Always release the single allowed connection, even after a
        # timeout or error, so Scorbase can connect again afterwards.
        print("\nCalling CloseUSBC() to release the connection ...", flush=True)
        try:
            close_usbc = getattr(dll, MANGLED_CLOSE_USBC)
            close_usbc.restype = None
            close_usbc.argtypes = []
            close_usbc()
            print("  CloseUSBC done.")
        except Exception as exc:  # noqa: BLE001 - report, never hide
            print(f"  CloseUSBC: EXCEPTION {type(exc).__name__}: {exc}")

    print("\nProbe finished. No Home, no Move, no gripper, no Control,")
    print("no Stop was called. The robot was not asked to move.")
    if not args.online:
        print("This was SIMULATION. Do NOT run --online yet.")
    print("Send this FULL output back to Muse. Motion stays locked")
    print("(ROBOT_MOTION_ENABLED=false) until it is reviewed.")
    return 0 if log.init_end.is_set() else 1


if __name__ == "__main__":
    raise SystemExit(main())

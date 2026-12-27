"""Initialization probe v6 for Intelitek USBC.dll (SCORBOT-ER 4u).

WHY v6 EXISTS
=============
Evidence 25 Dec 2026: v5 variants 3arg, auto (sSystemType=0) and
default (sMode=0, sSystemType=0), all online, fired fnErrMessage
INSTANTLY (0.00s). The 4-arg call with sSystemType=41 hangs with
no callback, in simulation and online. So callbacks DO work; the
DLL is rejecting something immediately and telling us why through
the ErrorInfo* pointer -- which v5 deliberately did not read.

v6 reads it. In BOTH callbacks it immediately copies the first
128 bytes from the pointer the DLL handed us (ctypes.string_at,
inside try/except, null-guarded) and stores the copy. This is
read-only memory the DLL itself passed to our callback for exactly
this purpose; nothing is written, and no other memory is touched.
After the wait it prints, for each callback: hex dump (16 bytes
per line with offsets), printable-ASCII rendering, first 16
int32 LE values, first 16 int16 LE values, and any printable
strings (ASCII and UTF-16LE runs) found in the copy. Struct layout
is still unverified -- raw values only, no guessing.

Note: if the real struct were smaller than 128 bytes and sat at
the very end of a page, the copy could fault; in practice these
structs are heap/stack objects with slack, and the copy happens
inside the callback while the DLL guarantees the pointer is valid.

Variants (one per process run):
    --variant 3arg     3-arg Initialization(sMode, fnInitEnd, fnErrMessage)
    --variant auto     4-arg, sSystemType=0 (auto-detect)
    --variant default  4-arg, sMode=0, sSystemType=0 (treat as real robot)
    --variant sys41    4-arg, sSystemType=41 (ER4USB; the hanging call)
    --system-type N    override sSystemType for any 4-arg variant

SIMULATION BY DEFAULT; --online explicit for the real robot.
Variant default always passes sMode=0: treat as a real-robot run.
No motion or energise call exists in this script. Scorbase must
be CLOSED, controller ON, area clear, hand near the red button.

RUNNER NOTE -- exact commands (online, one at a time)
=====================================================
    py -3.12-32 bridge\\init_probe_v6.py --variant 3arg --online
    py -3.12-32 bridge\\init_probe_v6.py --variant sys41 --online

Run 3arg first to capture the ErrorInfo contents, send the FULL
output to Muse, then sys41. Stop and report if fnInitEnd fires.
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

WAIT_SECONDS = 20.0
PUMP_INTERVAL = 0.05   # pump every ~50 ms while waiting

VARIANTS = ("3arg", "auto", "default", "sys41")
DUMP_BYTES = 128

# Mangled export names, demangled with llvm-undname from the actual
# export list; see docs/dll-exports-decoded.md. __cdecl => CDLL.
MANGLED_INIT_3ARG = "?Initialization@@YAHFP6AXPAX@Z1@Z"    # (short, cb, cb)
MANGLED_INIT_4ARG = "?Initialization@@YAHFFP6AXPAX@Z1@Z"   # (short, short, cb, cb)
MANGLED_CLOSE_USBC = "?CloseUSBC@@YAXXZ"
MANGLED_GET_CURRENT_POSITION = "?GetCurrentPosition@@YAHPAY07J00@Z"
MANGLED_MY_PUMP_MESSAGES = "?MyPumpMessages@@YAHXZ"
MANGLED_GET_PARAMETER_FOLDER = "?GetParameterFolder@@YAHPAD@Z"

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
    """Records callbacks and copies the struct bytes they point to.

    The copy happens IMMEDIATELY inside the callback, while the DLL
    guarantees the pointer is valid. Read-only: ctypes.string_at
    only reads memory the DLL handed us; nothing is written.
    """

    def __init__(self) -> None:
        self.started_at: float | None = None
        # (name, elapsed, pointer, copied bytes or None, copy error or None)
        self.events: list[tuple[str, float, int | None, bytes | None, str | None]] = []
        self.init_end = threading.Event()
        self.error = threading.Event()

    def _record(self, name: str, pointer: int | None) -> None:
        elapsed = time.monotonic() - self.started_at if self.started_at else 0.0
        data: bytes | None = None
        copy_error: str | None = None
        if pointer:
            try:
                data = ctypes.string_at(pointer, DUMP_BYTES)
            except Exception as exc:  # noqa: BLE001 - report, never hide
                copy_error = f"{type(exc).__name__}: {exc}"
        self.events.append((name, elapsed, pointer, data, copy_error))

    def on_init_end(self, pointer: int | None) -> None:
        self._record("fnInitEnd (SUCCESS, ConfigData*)", pointer)
        self.init_end.set()

    def on_error(self, pointer: int | None) -> None:
        self._record("fnErrMessage (ERROR, ErrorInfo*)", pointer)
        self.error.set()


def extract_strings(data: bytes) -> list[str]:
    """Printable ASCII and UTF-16LE runs of length >= 4."""
    found: list[str] = []
    run: list[str] = []
    for byte in data:
        if 32 <= byte < 127:
            run.append(chr(byte))
        else:
            if len(run) >= 4:
                found.append("".join(run))
            run = []
    if len(run) >= 4:
        found.append("".join(run))
    # UTF-16LE: printable byte followed by 0x00, either alignment.
    for offset in (0, 1):
        run = []
        i = offset
        while i + 1 < len(data):
            lo, hi = data[i], data[i + 1]
            if hi == 0 and 32 <= lo < 127:
                run.append(chr(lo))
            else:
                if len(run) >= 4:
                    found.append("".join(run) + "  [utf16le]")
                run = []
            i += 2
        if len(run) >= 4:
            found.append("".join(run) + "  [utf16le]")
    # De-duplicate, keep order.
    seen: set[str] = set()
    unique = []
    for s in found:
        if s not in seen:
            seen.add(s)
            unique.append(s)
    return unique


def dump_callback_bytes(name: str, data: bytes | None, copy_error: str | None) -> None:
    print(f"  --- {name}: first {DUMP_BYTES} bytes (read-only copy) ---")
    if copy_error:
        print(f"    COPY FAILED: {copy_error}")
        return
    if data is None:
        print("    pointer was NULL; nothing to copy.")
        return
    for off in range(0, len(data), 16):
        chunk = data[off:off + 16]
        hex_part = " ".join(f"{b:02x}" for b in chunk)
        ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        print(f"    {off:04x}: {hex_part:<47}  |{ascii_part}|")
    int32s = struct.unpack("<16i", data[:64])
    int16s = struct.unpack("<16h", data[:32])
    print(f"    first 16 int32 LE: {list(int32s)}")
    print(f"    first 16 int16 LE: {list(int16s)}")
    strings = extract_strings(data)
    if strings:
        print("    printable strings found:")
        for s in strings:
            print(f"      {s!r}")
    else:
        print("    no printable strings (>=4 chars) in the copy.")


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


def variant_plan(variant: str, online: bool,
                 system_type: int | None = None) -> tuple[int, int | None, str]:
    """Return (sMode, sSystemType or None for 3-arg, description)."""
    mode = MODE_ONLINE if online else MODE_SIMULATION
    if variant == "3arg":
        if system_type is not None:
            raise ValueError("--system-type does not apply to the 3-arg variant")
        return mode, None, f"3-arg Initialization(sMode={mode}, fnInitEnd, fnErrMessage)"
    defaults = {"auto": SYSTEM_AUTO, "default": SYSTEM_AUTO, "sys41": SYSTEM_ER4USB}
    s_system = defaults[variant] if system_type is None else system_type
    if variant == "default":
        return MODE_DEFAULT, s_system, (
            f"4-arg Initialization(sMode=0 default/last-used, "
            f"sSystemType={s_system}, fnInitEnd, fnErrMessage) "
            "-- sMode=0 regardless of --online"
        )
    return mode, s_system, (
        f"4-arg Initialization(sMode={mode}, sSystemType={s_system}, "
        "fnInitEnd, fnErrMessage)"
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="USBC.dll Initialization probe v6: one variant per run, "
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
        "--system-type", type=int, default=None,
        help="Override sSystemType for 4-arg variants (auto/default/sys41).",
    )
    parser.add_argument(
        "--wait", type=float, default=WAIT_SECONDS,
        help=f"Seconds to wait for a callback (default {WAIT_SECONDS:.0f}).",
    )
    args = parser.parse_args()

    try:
        s_mode, s_system, plan = variant_plan(
            args.variant, args.online, args.system_type)
    except ValueError as exc:
        parser.error(str(exc))
    real_robot = args.online or args.variant == "default"
    mode_name = (
        "ONLINE (real robot)" if s_mode == MODE_ONLINE
        else "DEFAULT sMode=0 (treat as real robot)"
        if s_mode == MODE_DEFAULT
        else "SIMULATION (no real robot)"
    )

    print("=" * 60)
    print("USBC.dll Initialization probe v6")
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
        print(f"    py -3.12-32 bridge\\init_probe_v6.py --variant {args.variant}"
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
            now = time.monotonic()
            if now >= next_report:
                print(f"  waiting ... {deadline - now:.0f}s left "
                      f"(MyPumpMessages calls so far: {pump_calls})",
                      flush=True)
                next_report = now + 1.0
            log.init_end.wait(timeout=PUMP_INTERVAL)
        print(f"MyPumpMessages called {pump_calls} time(s)"
              + (f", {pump_errors} error(s), first: {first_pump_error}"
                 if pump_errors else ", no errors."))

        print("\nCallback result:")
        if log.events:
            for name, elapsed, pointer, data, copy_error in log.events:
                address = f"0x{pointer:08X}" if pointer else "NULL"
                print(f"  {name} fired after {elapsed:.2f}s, pointer={address}")
                dump_callback_bytes(name, data, copy_error)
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

    print("\nProbe v6 finished. No motion or energise call was made.")
    print("The robot was not asked to do anything.")
    print("Send this FULL output back to Muse. Motion stays locked")
    print("(ROBOT_MOTION_ENABLED=false) until it is reviewed.")
    return 0 if log.init_end.is_set() else 1


if __name__ == "__main__":
    raise SystemExit(main())

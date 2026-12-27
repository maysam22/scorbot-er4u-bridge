r"""Initialization probe v11 for Intelitek USBC.dll (SCORBOT-ER 4u).

Evidence so far (25 Dec 2026): vendor USBC.h declares
    Initialization(short sMode, short sSystemType = DEFAULT_SYSTEM_TYPE /* 0 */,
                   CallBackFun fnInitEnd = NULL, CallBackFun fnErrMessage = NULL)
    Initialization(short sMode, CallBackFun fnInitEnd, CallBackFun fnErrMessage)
    SetParameterFolder(TCHAR *szFolderName) / GetParameterFolder(TCHAR *)
    typedef void (*CallBackFun)(void *)
ManualMove's Release folder has its own USBC.dll (471,040 bytes),
its own INI files and a Par folder; its Simulation connects but
On-Line stays Off-Line. Our probes against BOTH the BIN DLL and the
Release DLL (console and GUI, v4-v10) get 533 'Invalid parameter'
on 3-arg Initialization (any sMode) and hang with no callback on
4-arg with non-zero sSystemType. v10 already chdirs into the
Release folder before loading, so working directory alone was not
the missing piece.

v11 hypothesis: SetParameterFolder must be called BEFORE
Initialization so the DLL knows where the Par parameter folder is
(GetParameterFolder returned an empty string in every probe so
far). Each variant calls SetParameterFolder first, prints its
return value and GetParameterFolder right after it (before init),
then does ONE Initialization. One variant per process run (DLL
state poisons after the first Initialization, v7 evidence).

Variants (one per run, default spf-sim3):
    --variant spf-sim3       SetParameterFolder('Par'), then 3-arg sim
    --variant spf-sim3-abs   SetParameterFolder(<abs Release\Par>), 3-arg sim
    --variant spf-sim41      SetParameterFolder('Par'), then 4-arg sim sys=41
    --variant spf-online3    SetParameterFolder('Par'), then 3-arg ONLINE

SetParameterFolder is NOT listed in docs/dll-exports-decoded.md.
Its mangled name ?SetParameterFolder@@YAHPAD@Z is inferred by
analogy with the verified ?GetParameterFolder@@YAHPAD@Z
(int __cdecl (char *)). If that export is missing in this DLL the
probe says so clearly and still runs Initialization, so the run
stays comparable with v10.

Callback handling is unchanged from v6/v10: both callbacks copy
the first 128 bytes of the struct the DLL handed us (read-only).
No motion or energise call exists in this script. Scorbase and
ManualMove must be CLOSED, controller ON for the online variant,
area clear, hand near the red button.

RUNNER NOTE -- exact commands (one at a time)
=============================================
    cd $env:USERPROFILE\Desktop\scorbot-er4u-api
    py -3.12-32 bridge\init_probe_v11.py --variant spf-sim3 | Tee-Object v11-spf-sim3.txt

Run spf-sim3 first, send the FULL output to Muse. Stop and report
immediately if fnInitEnd fires; do not run other variants.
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

DEFAULT_DLL_DIR = Path(
    r"C:\Intelitek\SCORBASE\Programming Interface\Manual Movement"
    r"\Visual Studio 2008\Release"
)
# Expected size of the ManualMove Release USBC.dll (30/07/2009).
# BIN\USBC.dll is 548,568 bytes -- the one all earlier probes used.
EXPECTED_DLL_SIZE = 471040

# Mode / system-type values from the USBC function reference.
MODE_DEFAULT = 0
MODE_ONLINE = 1        # real robot -- only with explicit --online
MODE_SIMULATION = 2    # default in this probe: cannot touch the robot
SYSTEM_AUTO = 0
SYSTEM_ER4USB = 41     # SCORBOT-ER 4u USB controller

WAIT_SECONDS = 20.0
PUMP_INTERVAL = 0.05   # pump every ~50 ms while waiting

VARIANTS = ("spf-sim3", "spf-sim3-abs", "spf-sim41", "spf-online3")
# variant -> (sMode, sSystemType or None for 3-arg, par path kind)
# par path kind: "rel" = SetParameterFolder('Par'),
#                "abs" = SetParameterFolder(<dll-dir>\\Par absolute)
VARIANT_PLAN = {
    "spf-sim3": (2, None, "rel"),
    "spf-sim3-abs": (2, None, "abs"),
    "spf-sim41": (2, 41, "rel"),
    "spf-online3": (1, None, "rel"),
}
DUMP_BYTES = 128

# Mangled export names, demangled with llvm-undname from the actual
# export list; see docs/dll-exports-decoded.md. __cdecl => CDLL.
MANGLED_INIT_3ARG = "?Initialization@@YAHFP6AXPAX@Z1@Z"    # (short, cb, cb)
MANGLED_INIT_4ARG = "?Initialization@@YAHFFP6AXPAX@Z1@Z"   # (short, short, cb, cb)
MANGLED_CLOSE_USBC = "?CloseUSBC@@YAXXZ"
MANGLED_GET_CURRENT_POSITION = "?GetCurrentPosition@@YAHPAY07J00@Z"
MANGLED_MY_PUMP_MESSAGES = "?MyPumpMessages@@YAHXZ"
MANGLED_GET_PARAMETER_FOLDER = "?GetParameterFolder@@YAHPAD@Z"
# NOT in docs/dll-exports-decoded.md: inferred by analogy with
# GetParameterFolder above. The probe reports clearly if missing.
MANGLED_SET_PARAMETER_FOLDER = "?SetParameterFolder@@YAHPAD@Z"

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



def resolve_dll(dll_dir: str | None) -> Path:
    """USBC.dll inside --dll-dir (default: ManualMove Release folder)."""
    folder = Path(dll_dir) if dll_dir else DEFAULT_DLL_DIR
    return folder / "USBC.dll"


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
    par = present.get("par")
    print(f"  Par folder: {'FOUND as ' + par if par else 'NOT FOUND'}")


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


def call_set_parameter_folder(dll, par_path: str) -> None:
    """SetParameterFolder(par_path) BEFORE Initialization (v11 test).

    Export name is inferred (not in docs/dll-exports-decoded.md);
    if missing, say so clearly and let Initialization still run.
    """
    print(f"Calling SetParameterFolder({par_path!r}) before Initialization ...",
          flush=True)
    try:
        func = getattr(dll, MANGLED_SET_PARAMETER_FOLDER)
    except AttributeError:
        print("  SetParameterFolder: EXPORT NOT FOUND in this DLL "
              f"({MANGLED_SET_PARAMETER_FOLDER})")
        print("  The inferred mangled name is wrong or the function")
        print("  is not exported. Continuing to Initialization anyway")
        print("  so this run stays comparable with v10.")
        return
    func.restype = ctypes.c_int  # documented BOOL; print raw value
    func.argtypes = [ctypes.c_char_p]
    try:
        rc = func(par_path.encode("mbcs", errors="replace"))
        print(f"  SetParameterFolder: return={rc}")
    except Exception as exc:  # noqa: BLE001 - report, never hide
        print(f"  SetParameterFolder: EXCEPTION {type(exc).__name__}: {exc}")
    print("GetParameterFolder right after SetParameterFolder (before init):")
    call_get_parameter_folder(dll)


def variant_plan(variant: str) -> tuple[int, int | None, str, str]:
    """Return (sMode, sSystemType or None, par path kind, description)."""
    s_mode, s_system, par_kind = VARIANT_PLAN[variant]
    par_desc = ("SetParameterFolder('Par')" if par_kind == "rel"
                else "SetParameterFolder(<absolute Par path>)")
    if s_system is None:
        return s_mode, None, par_kind, (
            f"{par_desc}, then 3-arg Initialization(sMode={s_mode}, "
            "fnInitEnd, fnErrMessage)")
    return s_mode, s_system, par_kind, (
        f"{par_desc}, then 4-arg Initialization(sMode={s_mode}, "
        f"sSystemType={s_system}, fnInitEnd, fnErrMessage)")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="USBC.dll Initialization probe v11: calls "
        "SetParameterFolder before Initialization against the "
        "ManualMove Release folder's own USBC.dll. "
        "One variant per run; spf-sim3 first."
    )
    parser.add_argument(
        "--variant", choices=VARIANTS, default="spf-sim3",
        help="Which SetParameterFolder+Initialization variant to "
        "test in this process (default spf-sim3).",
    )
    parser.add_argument(
        "--dll-dir", default=None,
        help="Folder containing USBC.dll (default: ManualMove "
        "Visual Studio 2008 Release folder).",
    )
    parser.add_argument(
        "--wait", type=float, default=WAIT_SECONDS,
        help=f"Seconds to wait for a callback (default {WAIT_SECONDS:.0f}).",
    )
    args = parser.parse_args()

    s_mode, s_system, par_kind, plan = variant_plan(args.variant)
    real_robot = s_mode == MODE_ONLINE
    mode_name = (
        "ONLINE (real robot)" if s_mode == MODE_ONLINE
        else "DEFAULT sMode=0 (treat as real robot)"
        if s_mode == MODE_DEFAULT
        else "SIMULATION (no real robot)"
    )

    print("=" * 60)
    print("USBC.dll Initialization probe v11 (SetParameterFolder first)")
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
    print("IMPORTANT: Scorbase AND ManualMove must be CLOSED.")
    print("Only one connection to the robot is allowed.")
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
        print(f"    py -3.12-32 bridge\\init_probe_v11.py --variant {args.variant}")
        return 2

    dll_path = resolve_dll(args.dll_dir)
    print(f"USBC.dll         : {dll_path}")
    if not dll_path.exists():
        print("USBC.dll NOT FOUND in that folder.")
        print("Check the path, or pass --dll-dir with the folder")
        print("that contains ManualMove.exe and its USBC.dll.")
        return 2
    dll_size = dll_path.stat().st_size
    print(f"USBC.dll size    : {dll_size:,} bytes "
          f"(ManualMove Release DLL expected {EXPECTED_DLL_SIZE:,}; "
          "BIN DLL is 548,568)")
    if dll_size != EXPECTED_DLL_SIZE:
        print("WARNING: size differs from the ManualMove Release DLL.")
        print("This may be a different USBC.dll than intended.")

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

    mangled = MANGLED_INIT_3ARG if s_system is None else MANGLED_INIT_4ARG
    try:
        initialization = getattr(dll, mangled)
    except AttributeError:
        print(f"Initialization export NOT FOUND ({mangled})")
        print("Send this full output back to Muse.")
        return 1
    initialization.restype = ctypes.c_int  # documented bool; print raw value
    if s_system is None:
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


    par_path = "Par" if par_kind == "rel" else str(dll_path.parent / "Par")
    print(f"Parameter folder argument for this variant: {par_path!r}")
    print()
    try:
        call_set_parameter_folder(dll, par_path)
        print()
        print(f"Calling {plan} ...", flush=True)
        log.started_at = time.monotonic()
        try:
            if s_system is None:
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
            print("Send this FULL output to Muse before anything else.")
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

    print("\nProbe v11 finished. No motion or energise call was made.")
    print("The robot was not asked to do anything.")
    print("Send this FULL output back to Muse. Motion stays locked")
    print("(ROBOT_MOTION_ENABLED=false) until it is reviewed.")
    return 0 if log.init_end.is_set() else 1


if __name__ == "__main__":
    raise SystemExit(main())

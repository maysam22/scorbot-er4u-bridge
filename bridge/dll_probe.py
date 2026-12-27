"""SAFE read-only probe for Intelitek USBC.dll (SCORBOT-ER 4u).

READ-ONLY PROBE -- MOVES NOTHING.
=================================
This script loads USBC.dll and calls ONLY these five read-only
getter functions:

    int   GetVersion(unsigned long *out)
    int   GetUSBDeviceNumber(int *out)
    int   IsOnLineOk(void)
    int   IsEmergency(void)
    short GetMode(void)

It deliberately does NOT call Initialization, Home, MoveLinear,
MoveJoint, MoveCircularVect, OpenGripper, CloseGripper, Stop,
Speed, Control, SetHome, CloseUSBC, or anything else that could
move, energise, reconfigure or shut down the robot. There is no
flag or environment variable that changes that: the dangerous
functions are simply not referenced in this file.

Why: Maysam's diagnostic (25 Dec 2026) found USBC.dll at
C:\\Intelitek\\SCORBASE\\BIN\\USBC.dll -- x86 (32-bit), 548,568 bytes,
120 exports, MSVC C++ mangled names, __cdecl calling convention.
Before any motion call is even considered, we want to know whether
the DLL loads in 32-bit Python and what its read-only getters say
WITHOUT Initialization. Error return codes are expected and useful
data, not a failure of the probe.

Run it with 32-bit Python on the Windows laptop connected to the
robot, from the package folder:

    py -3.12-32 bridge\\dll_probe.py

Send the FULL output back to Muse. Motion stays locked
(ROBOT_MOTION_ENABLED=false) until the output is reviewed.

Notes:
- Standard library only. No pip installs needed.
- Each call is announced (and flushed) BEFORE it runs, so if the
  DLL crashes the process, the last printed line names the call
  that did it. A crash here cannot move the robot -- no motion
  function is ever called -- but note the last line and report it.
- The physical red stop on the controller is the only emergency
  stop. This probe does not replace it; it just never asks the
  robot to do anything.
"""
from __future__ import annotations

import ctypes
import os
import platform
import struct
import sys
from pathlib import Path

DEFAULT_DLL = Path(r"C:\Intelitek\SCORBASE\BIN\USBC.dll")

# Mangled export name -> (restype, argtypes). Decoded with
# llvm-undname from Maysam's actual export list; see
# docs/dll-exports-decoded.md. __cdecl => ctypes.CDLL (not WinDLL,
# which is __stdcall and would corrupt the stack with these).
GETTERS = {
    "?GetVersion@@YAHPAK@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_ulong)]),
    "?GetUSBDeviceNumber@@YAHPAH@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_int)]),
    "?IsOnLineOk@@YAHXZ": (ctypes.c_int, []),
    "?IsEmergency@@YAHXZ": (ctypes.c_int, []),
    "?GetMode@@YAFXZ": (ctypes.c_short, []),
}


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


def main() -> int:
    print("=" * 60)
    print("USBC.dll read-only probe (moves nothing, no Initialization)")
    print("=" * 60)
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
        print("    py -3.12-32 bridge\\dll_probe.py")
        return 2

    dll_path = find_dll()
    print(f"USBC.dll         : {dll_path if dll_path else 'NOT FOUND'}")
    if dll_path is None:
        print("Set SCORBASE_DIR to your Scorbase folder, e.g.:")
        print(r"    set SCORBASE_DIR=C:\Intelitek\SCORBASE")
        return 2

    # Let Windows find any sibling DLLs USBC.dll itself depends on.
    if hasattr(os, "add_dll_directory"):
        try:
            os.add_dll_directory(str(dll_path.parent))
        except OSError as exc:
            print(f"add_dll_directory note: {exc}")

    print("\nLoading DLL (load only -- this does not initialise the robot) ...", flush=True)
    try:
        dll = ctypes.CDLL(str(dll_path))  # __cdecl exports
    except OSError as exc:
        print(f"DLL LOAD FAILED: {exc}")
        print("Send this full output back to Muse.")
        return 1
    print("DLL loaded OK.\n")

    # The only five calls this probe ever makes. All read-only.
    call_getter(dll, "?GetVersion@@YAHPAK@Z", *GETTERS["?GetVersion@@YAHPAK@Z"],
                out_value=ctypes.c_ulong(0))
    call_getter(dll, "?GetUSBDeviceNumber@@YAHPAH@Z", *GETTERS["?GetUSBDeviceNumber@@YAHPAH@Z"],
                out_value=ctypes.c_int(-1))
    call_getter(dll, "?IsOnLineOk@@YAHXZ", *GETTERS["?IsOnLineOk@@YAHXZ"])
    call_getter(dll, "?IsEmergency@@YAHXZ", *GETTERS["?IsEmergency@@YAHXZ"])
    call_getter(dll, "?GetMode@@YAFXZ", *GETTERS["?GetMode@@YAFXZ"])

    print("\nProbe finished. No Initialization, no motion, no gripper,")
    print("no Stop, no CloseUSBC was called. Robot was not asked to do anything.")
    print("Send this FULL output back to Muse. Motion stays locked")
    print("(ROBOT_MOTION_ENABLED=false) until it is reviewed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

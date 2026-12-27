"""Read-only setup check for Maysam's SCORBOT-ER 4u laptop.

Run this FIRST on the Windows laptop connected to the robot:
    python check_setup.py

It moves nothing and loads no DLL. It reports Python/Windows bitness,
finds the Scorbase folder and USBC.dll, lists the DLL exports, and
checks whether a camera is visible. Send the full output back to
Muse before any first robot motion.
"""
from __future__ import annotations

import os
import platform
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pe_exports import inspect_pe  # noqa: E402


def find_scorbase() -> tuple[Path | None, Path | None]:
    candidates = []
    env_dir = os.getenv("SCORBASE_DIR", "").strip()
    if env_dir:
        candidates.append(Path(env_dir))
    candidates += [
        Path(r"C:\Intelitek\SCORBASE"),
        Path(r"C:\Program Files (x86)\Intelitek\SCORBASE"),
        Path(r"C:\Program Files\Intelitek\SCORBASE"),
        Path(r"C:\Intelitek"),
    ]
    env_dll = os.getenv("USBC_DLL_PATH", "").strip()
    if env_dll and Path(env_dll).exists():
        return Path(env_dll).parent, Path(env_dll)
    for folder in candidates:
        if folder.exists():
            for pattern in ("USBC.dll", "usbc.dll"):
                for match in folder.rglob(pattern):
                    return folder, match
            return folder, None
    return None, None


def check_camera() -> str:
    try:
        import cv2
    except ImportError:
        return "OpenCV not installed in this Python (pip install opencv-python-headless). Camera not checked."
    found = []
    for index in range(3):
        capture = cv2.VideoCapture(index)
        if capture.isOpened():
            ok, frame = capture.read()
            if ok and frame is not None:
                found.append(f"index {index}: {frame.shape[1]}x{frame.shape[0]}")
        capture.release()
    return "; ".join(found) if found else "no camera frame captured on indexes 0-2"


def main() -> int:
    print("=" * 60)
    print("SCORBOT-ER 4u setup check (read-only, moves nothing)")
    print("=" * 60)
    print(f"Operating system : {platform.system()} {platform.release()} ({platform.machine()})")
    print(f"Python           : {platform.python_version()}  executable: {sys.executable}")
    is_64 = struct.calcsize("P") * 8 == 64
    print(f"Python bitness   : {'64-bit' if is_64 else '32-bit'}")
    print("  -> Vision API wants 64-bit Python. Robot bridge wants 32-bit Python (USBC.dll is 32-bit).")

    folder, dll = find_scorbase()
    print(f"\nScorbase folder  : {folder if folder else 'NOT FOUND (set SCORBASE_DIR)'}")
    print(f"USBC.dll         : {dll if dll else 'NOT FOUND'}")
    if dll:
        info = inspect_pe(dll)
        print(f"DLL machine type : {info.get('machine')}")
        print(f"DLL size         : {info.get('size_bytes')} bytes")
        if info.get("error"):
            print(f"DLL inspect note : {info['error']}")
        exports = info.get("exports") or []
        print(f"DLL exports      : {len(exports)} functions")
        for name in exports[:200]:
            print(f"    {name}")
        if len(exports) > 200:
            print(f"    ... and {len(exports) - 200} more")

    print(f"\nCamera           : {check_camera()}")
    print("\nNext step: send this FULL output to Muse. Do not enable")
    print("ROBOT_MOTION_ENABLED until the DLL exports are reviewed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

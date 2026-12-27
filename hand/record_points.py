"""Record robot points while Maysam jogs with the teach pendant.

The Python program starts the native read-only bridge
(`probe.exe bridge-record`). The bridge only initialises USBC.dll
online and reads GetCurrentPosition. It does NOT call Control,
Home, Speed or any motion function. Maysam moves the robot himself
with the teach pendant, then types a point name here.

Run from the scorbot-er4u-api folder on the Desktop:
    py -3.11 hand\\record_points.py

At the prompt:
    pick        record the current position as "pick"
    place       record the current position as "place"
    list        show the points already saved
    quit        save and exit

Points are saved in points_library.json in the package root.
Using the same name again overwrites that point.
"""

import argparse
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

DEFAULT_PROBE = r"C:\Intelitek\SCORBASE\BIN\probe.exe"
PACKAGE_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LIBRARY = PACKAGE_ROOT / "points_library.json"
READY_TIMEOUT = 60          # seconds / ثانیه
POINT_TIMEOUT = 10          # seconds / ثانیه
NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")


class RecordBridge:
    """Run probe.exe bridge-record and collect its POINT lines."""

    def __init__(self, probe_path):
        self.ready = threading.Event()
        self.point_lines = queue.Queue()
        self.proc = subprocess.Popen(
            [str(probe_path), "bridge-record"],
            cwd=os.path.dirname(str(probe_path)) or None,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self.reader = threading.Thread(target=self._read_output,
                                       daemon=True)
        self.reader.start()

    def _read_output(self):
        for line in self.proc.stdout:
            line = line.rstrip("\r\n")
            print(f"[bridge] {line}", flush=True)
            if line.strip() == "READY":
                self.ready.set()
            elif line.startswith("POINT ") or "point NOT recorded" in line:
                self.point_lines.put(line)

    def wait_ready(self, timeout=READY_TIMEOUT):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.ready.wait(0.2):
                return True
            if self.proc.poll() is not None:
                return False
        return False

    def send(self, command):
        if self.proc.poll() is not None:
            print(f"ERROR: bridge already exited, cannot send {command}.")
            return False
        try:
            self.proc.stdin.write(command + "\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            print(f"ERROR: sending {command} failed: {exc}")
            return False
        print(f"SENT {command}", flush=True)
        return True

    def wait_point(self, name, timeout=POINT_TIMEOUT):
        """Wait for the POINT line for name; return (xyz, joints)."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.proc.poll() is not None and self.point_lines.empty():
                return None
            try:
                line = self.point_lines.get(timeout=0.2)
            except queue.Empty:
                continue
            if "point NOT recorded" in line:
                return None
            parts = line.split()
            # POINT <name> <array3 csv> <array2 csv> ...
            if len(parts) >= 4 and parts[0] == "POINT" and parts[1] == name:
                try:
                    xyz = [int(value) for value in parts[2].split(",")]
                    joints = [int(value) for value in parts[3].split(",")]
                except ValueError:
                    print(f"ERROR: could not parse bridge line: {line}")
                    return None
                return xyz, joints
            print(f"ERROR: unexpected bridge reply: {line}")
            return None
        return None

    def close(self):
        if self.proc.poll() is None:
            self.send("QUIT")
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print("Bridge did not exit on QUIT; terminating it.")
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
        print("Bridge closed.")


def load_library(path):
    """Load the point list. The file is a JSON list of point dicts."""
    if not path.is_file():
        return []
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"could not read {path}: {exc}") from exc
    if isinstance(data, dict) and isinstance(data.get("points"), list):
        data = data["points"]
    if not isinstance(data, list):
        raise ValueError(f"{path} does not contain a point list")
    for item in data:
        if not isinstance(item, dict) or "name" not in item:
            raise ValueError(f"{path} contains an invalid point entry")
    return data


def save_library(path, points):
    """Save atomically, so a crash does not corrupt the library."""
    temp_path = path.with_suffix(path.suffix + ".tmp")
    temp_path.write_text(
        json.dumps(points, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(temp_path, path)


def print_list(points):
    if not points:
        print("No points saved yet.")
        return
    print(f"{len(points)} point(s):")
    for point in points:
        print(f"  {point['name']}: xyz_um={point.get('xyz_um')} "
              f"joints_mdeg={point.get('joints_mdeg')}")


def main():
    parser = argparse.ArgumentParser(
        description="Record pendant-taught robot points (read-only).")
    parser.add_argument("--probe", default=DEFAULT_PROBE,
                        help="path to probe.exe "
                             f"(default {DEFAULT_PROBE})")
    parser.add_argument("--library", default=str(DEFAULT_LIBRARY),
                        help="points JSON file "
                             f"(default {DEFAULT_LIBRARY})")
    args = parser.parse_args()

    probe_path = Path(args.probe)
    library_path = Path(args.library)
    if not probe_path.is_file():
        print(f"ERROR: probe.exe not found: {probe_path}")
        print("Copy the new probe.exe to C:\\Intelitek\\SCORBASE\\BIN first.")
        return 1

    try:
        points = load_library(library_path)
    except ValueError as exc:
        print(f"ERROR: {exc}")
        print("Fix or rename that file first; nothing was changed.")
        return 1

    print("POINT RECORDER - this program does NOT move the robot.")
    print("Jog with the teach pendant in manual mode, low speed,")
    print("hand on the pendant emergency stop.")
    print("Scorbase must be CLOSED. Controller must be ON.")
    print(f"Library file: {library_path}")
    print(f"Points already saved: {len(points)}")
    print(f"Starting bridge: {probe_path} bridge-record")

    bridge = RecordBridge(probe_path)
    try:
        if not bridge.wait_ready():
            print(f"ERROR: bridge did not print READY within "
                  f"{READY_TIMEOUT}s.")
            print("Check: controller ON? Scorbase CLOSED? "
                  "See the [bridge] lines above.")
            return 1

        print("\nREADY. Jog the robot with the pendant, then type")
        print("a point name and press Enter. Examples: home2, pick, place")
        print("Commands: list = show saved points, quit = save + exit")

        while True:
            try:
                raw = input("\nPoint name (list / quit): ")
            except (EOFError, KeyboardInterrupt):
                print("\nStopping...")
                break
            name = raw.strip()
            if not name:
                continue
            command = name.lower()
            if command in ("quit", "q", "exit"):
                break
            if command == "list":
                print_list(points)
                continue
            if len(name) > 127 or not NAME_RE.match(name):
                print("ERROR: use one name with letters, numbers, "
                      "'-' or '_' only (no spaces).")
                continue

            if not bridge.send(f"MARK {name}"):
                break
            result = bridge.wait_point(name)
            if result is None:
                print(f"ERROR: point '{name}' was NOT saved.")
                continue
            xyz, joints = result
            record = {
                "name": name,
                "xyz_um": xyz,
                "joints_mdeg": joints,
                "time": datetime.now().astimezone().isoformat(
                    timespec="seconds"),
            }
            overwritten = False
            for index, old in enumerate(points):
                if old.get("name") == name:
                    points[index] = record
                    overwritten = True
                    break
            if not overwritten:
                points.append(record)
            save_library(library_path, points)
            note = " (overwrote the old point with this name)" \
                if overwritten else ""
            print(f"SAVED {name}: xyz_um={xyz} joints_mdeg={joints}{note}")
    finally:
        bridge.close()
        try:
            save_library(library_path, points)
        except OSError as exc:
            print(f"ERROR: final save failed: {exc}")
            return 1
        print(f"Saved {len(points)} point(s) to: {library_path}")

    print("Stopped.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Stub tests for v36 remote operation (no robot).

Covers:
  * --check prints versions/paths/library/calibration and
    exits WITHOUT ever constructing JogBridge;
  * load_script parsing (blank lines, # comments, case);
  * bridge_error_snapshot / script_failure_reason;
  * a full --script run through main() against a fake
    bridge (happy path), and script aborts on SETTLE FAIL,
    COLLISION and a bridge error line;
  * pipe safety: importing jog_record switches stdout to
    line buffering even when stdout is a pipe.
Run: python3 hand/test_v36.py
"""

import contextlib
import io
import json
import queue
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import jog_record  # noqa: E402

PASS = 0
FAIL = 0
FAILURES = []


def check(cond, label):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        FAILURES.append(label)


class FakeBridge:
    """Stand-in for JogBridge, driven through main().

    fail_mode: None, or "settle" / "collision" / "error" -
    the matching counter is bumped on the next MOVE, as if
    the bridge had printed that line mid-command.
    """

    instances = []

    def __init__(self, probe_path, speed, home_speed=100,
                 log_file=None):
        FakeBridge.instances.append(self)
        self.sent = []
        self.positions = queue.Queue()
        self.points = queue.Queue()
        self.failures = queue.Queue()
        self.settle_failures = queue.Queue()
        self.collisions = queue.Queue()
        self.bridge_errors = queue.Queue()
        self.path_results = queue.Queue()
        self.settle_fail_total = 0
        self.collision_total = 0
        self.bridge_error_total = 0
        self.fail_mode = None
        self._pos = [169030, 0, 504328, -63548, 0, 0, 0, 0]

    @staticmethod
    def _drain(q):
        while not q.empty():
            q.get()

    def wait_ready(self, timeout=None):
        return True

    def alive(self):
        return True

    def send(self, command):
        self.sent.append(command)
        if command.startswith("MOVE") and self.fail_mode:
            if self.fail_mode == "settle":
                self.settle_fail_total += 1
                self.settle_failures.put(
                    "SETTLE FAIL MOVE: fake")
            elif self.fail_mode == "collision":
                self.collision_total += 1
                self.collisions.put("COLLISION fake")
            elif self.fail_mode == "error":
                self.bridge_error_total += 1
                self.bridge_errors.put(
                    "  error code int32[0] = 201")
            self.fail_mode = None
            self.positions.put(list(self._pos))
        return True

    def wait_position(self, timeout=None):
        try:
            return self.positions.get_nowait()
        except queue.Empty:
            return list(self._pos)

    def current_position(self, timeout=None):
        return list(self._pos)

    def wait_point(self, timeout=None):
        return None

    def send_path(self, points5, speed_pct, pass_um,
                  timeout=300):
        return "done", list(self._pos)

    def close(self):
        pass


def run_main(argv):
    """Run jog_record.main() with patched argv; capture out."""
    old_argv = sys.argv
    sys.argv = ["jog_record.py"] + argv
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            rc = jog_record.main()
    finally:
        sys.argv = old_argv
    return rc, out.getvalue()


def make_setup(tmp, probe_exists=True):
    """Temp probe/library; patch session log + calib paths."""
    tmp = Path(tmp)
    probe = tmp / "probe.exe"
    if probe_exists:
        probe.write_bytes(b"MZ fake")
    lib = tmp / "points_library.json"
    lib.write_text(json.dumps([{
        "name": "near1",
        "xyz_um": [229143, 0, 64320, -103512, 0, 0, 0, 0],
        "joints_mdeg": [0, -19531, 99435, 23608, 0, 0, 0, 0],
    }]), encoding="utf-8")
    jog_record.SESSION_LOG = tmp / "session_log.txt"
    jog_record.CALIBRATION_FILE = tmp / "calibration.json"
    return probe, lib


def test_check():
    with tempfile.TemporaryDirectory() as tmp:
        probe, lib = make_setup(tmp)

        class ExplodingBridge:
            def __init__(self, *a, **k):
                raise AssertionError(
                    "bridge spawned during --check")

        real = jog_record.JogBridge
        jog_record.JogBridge = ExplodingBridge
        try:
            rc, out = run_main(["--check", "--probe",
                                str(probe), "--library",
                                str(lib)])
        finally:
            jog_record.JogBridge = real
        check(rc == 0, f"--check exit code 0 (got {rc})")
        check("NO robot connection" in out,
              "--check states no robot connection")
        check("near1" in out and "229143" in out,
              "--check lists library points")
        check("calibration" in out and "not present" in out,
              "--check reports missing calibration")
        check(jog_record.VERSION in out,
              "--check prints the version")

        # missing probe.exe -> still prints, exit code 1
        sub = Path(tmp) / "empty"
        sub.mkdir()
        probe2, lib2 = make_setup(sub, probe_exists=False)
        rc2, out2 = run_main(["--check", "--probe",
                              str(probe2), "--library",
                              str(lib2)])
        check(rc2 == 1, "--check exit 1 when probe missing")
        check("NOT FOUND" in out2,
              "--check reports the missing probe")


def test_load_script():
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "cmds.txt"
        path.write_text(
            "# a comment\n"
            "\n"
            "  POS  \n"
            "   # indented comment\n"
            "Z+ 5\n"
            "goto near1\n",
            encoding="utf-8")
        commands = jog_record.load_script(path)
        check(commands == ["pos", "z+ 5", "goto near1"],
              f"load_script parsing: {commands}")


def test_snapshot_reason():
    class Stub:
        pass

    stub = Stub()
    stub.settle_failures = queue.Queue()
    stub.collisions = queue.Queue()
    stub.bridge_errors = queue.Queue()
    before = jog_record.bridge_error_snapshot(stub)
    check(before == (0, 0, 0), "snapshot starts at zero")
    stub.settle_failures.put("SETTLE FAIL x")
    after = jog_record.bridge_error_snapshot(stub)
    check(jog_record.script_failure_reason(before, after)
          == "SETTLE FAIL", "settle reason detected")
    stub.collisions.put("COLLISION x")
    after2 = jog_record.bridge_error_snapshot(stub)
    check(jog_record.script_failure_reason(after, after2)
          == "COLLISION", "collision reason wins")
    check(jog_record.script_failure_reason(after2, after2)
          is None, "no change -> no reason")


def run_script(tmp, script_text):
    probe, lib = make_setup(tmp)
    script = Path(tmp) / "cmds.txt"
    script.write_text(script_text, encoding="utf-8")
    FakeBridge.instances = []
    real = jog_record.JogBridge
    jog_record.JogBridge = FakeBridge
    try:
        rc, out = run_main(["--probe", str(probe),
                            "--library", str(lib),
                            "--script", str(script)])
    finally:
        jog_record.JogBridge = real
    return rc, out, FakeBridge.instances[0]


def test_script_happy():
    with tempfile.TemporaryDirectory() as tmp:
        rc, out, bridge = run_script(
            tmp, "# go\npos\nz+ 5\npos\n")
        check(rc == 0, f"script exit code 0 (got {rc})")
        check("SCRIPT> pos" in out, "script echoes pos")
        check("SCRIPT> z+ 5" in out, "script echoes z+ 5")
        check("SCRIPT DONE" in out, "script completes")
        check("Final position:" in out,
              "script prints the final status")
        check("MOVE 0 0 5" in bridge.sent,
              f"script sent the MOVE: {bridge.sent}")


def test_script_aborts():
    for fail_mode, reason in (("settle", "SETTLE FAIL"),
                              ("collision", "COLLISION"),
                              ("error", "bridge error line")):
        with tempfile.TemporaryDirectory() as tmp:
            probe, lib = make_setup(tmp)
            script = Path(tmp) / "cmds.txt"
            script.write_text("z+ 5\npos\n",
                              encoding="utf-8")
            FakeBridge.instances = []
            real = jog_record.JogBridge
            jog_record.JogBridge = FakeBridge

            original_init = FakeBridge.__init__

            def patched_init(self, *a, **k):
                original_init(self, *a, **k)
                self.fail_mode = fail_mode

            FakeBridge.__init__ = patched_init
            try:
                rc, out = run_main(["--probe", str(probe),
                                    "--library", str(lib),
                                    "--script", str(script)])
            finally:
                FakeBridge.__init__ = original_init
                jog_record.JogBridge = real
            bridge = FakeBridge.instances[0]
            check("SCRIPT ABORTED" in out and reason in out,
                  f"script aborts on {fail_mode}: {reason}")
            check("SCRIPT> pos" not in out,
                  f"no further commands after {fail_mode}")
            moves = [s for s in bridge.sent
                     if s.startswith("MOVE")]
            check(len(moves) == 1,
                  f"exactly one MOVE before {fail_mode} abort")


def test_script_missing_file():
    with tempfile.TemporaryDirectory() as tmp:
        probe, lib = make_setup(tmp)
        FakeBridge.instances = []
        real = jog_record.JogBridge
        jog_record.JogBridge = FakeBridge
        try:
            rc, out = run_main(["--probe", str(probe),
                                "--library", str(lib),
                                "--script",
                                str(Path(tmp) / "nope.txt")])
        finally:
            jog_record.JogBridge = real
        check(rc == 1, "missing script file -> exit 1")
        check(FakeBridge.instances == [],
              "bridge never started for a missing script")


def test_pipe_line_buffering():
    hand = Path(__file__).resolve().parent
    result = subprocess.run(
        [sys.executable, "-c",
         "import sys; sys.path.insert(0, '.');"
         "import jog_record;"
         "print(sys.stdout.line_buffering)"],
        cwd=hand, capture_output=True, text=True, timeout=60)
    check(result.stdout.strip().endswith("True"),
          "stdout is line-buffered through a pipe: "
          f"{result.stdout.strip()} {result.stderr[:200]}")


def main():
    test_check()
    test_load_script()
    test_snapshot_reason()
    test_script_happy()
    test_script_aborts()
    test_script_missing_file()
    test_pipe_line_buffering()
    total = PASS + FAIL
    print(f"v36 tests: {PASS}/{total} passed, {FAIL} failed")
    for f in FAILURES[:20]:
        print(f"  FAIL: {f}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())

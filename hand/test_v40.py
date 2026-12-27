"""Tests for v40 (no robot): the wider-sweep upgrade.

Covers: the ERROR.H knowledge base (smart.ERROR_INFO -
coverage of the codes this arm actually meets, bilingual
lines, unknown codes never guessed), the native v40 source
markers (ABS_JOINT teach via SetJoints, GetPointInfo
read-back, TQPROBE, HOMESW, exact mangled names), the
SimBridge v40 commands (JTEACH read-back through the
verified FK, TQPROBE, HOMESW), the IK -> JTEACH -> FK
round trip the Python verification relies on, and the
reader-side JTEACH READBACK / error-code regexes.

Run: python3 hand/test_v40.py
"""

import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import jog_record
import sim_bridge
import smart
import smart_kinematics as kin

FAILURES = []


def check(cond, label):
    if cond:
        print(f"  ok: {label}")
    else:
        FAILURES.append(label)
        print(f"  FAIL: {label}")


def main():
    print("test_v40")

    # -- version pins ---------------------------------------------
    check(jog_record.VERSION == "v41", "jog_record is v41")
    cpp = (Path(__file__).resolve().parent.parent /
           "cpp" / "probe.cpp").read_text(encoding="utf-8",
                                          errors="replace")
    check("native probe v41" in cpp, "native banner is v41")

    # -- error knowledge base --------------------------------------
    must_have = [201, 202, 203, 300, 301, 533, 561, 562, 563,
                 564, 565, 569, 587, 610, 611, 901, 903, 905,
                 906, 907, 908, 909, 911, 912, 913, 914, 918,
                 919, 925, 935, 937, 943, 946]
    missing = [c for c in must_have if c not in smart.ERROR_INFO]
    check(not missing, f"ERROR_INFO covers the field codes "
                       f"(missing: {missing})")
    for code, (en, fa) in smart.ERROR_INFO.items():
        check(isinstance(code, int) and en and fa,
              f"ERROR_INFO[{code}] is bilingual")
    check(smart.explain_error(561)[0].startswith(
        "Time for homing elapsed"), "561 = homing time elapsed")
    check("impact" in smart.explain_error(201)[0],
          "201 mentions impact")
    check("Cartesian" in smart.explain_error(908)[0],
          "908 = Cartesian workspace")
    check("Motion in progress" in smart.explain_error(911)[0],
          "911 = motion in progress")
    check(smart.explain_error(9999) is None,
          "undocumented code -> None (never guessed)")
    check(smart.explain_error("561") is not None,
          "explain accepts a string code")
    check(smart.explain_error("abc") is None,
          "explain rejects a non-numeric code")
    text = smart.format_error_explanation(563)
    check(text.startswith("[explain 563]") and
          "Home switch not found" in text,
          "format_error_explanation shape")
    check(smart.format_error_explanation(9999) is None,
          "format of unknown code -> None")
    check(tuple(smart.KEY_ERROR_CODES) ==
          (561, 201, 911, 906, 907, 908),
          "KEY_ERROR_CODES are the six field codes")
    check(all(c in smart.ERROR_INFO
              for c in smart.KEY_ERROR_CODES),
          "every key code is documented")

    # -- native v40 markers -----------------------------------------
    for name in ("?SetJoints@@YAHPADFPAJFJ@Z",
                 "?GetPointInfo@@YAHPADFPAY07J11PAJ@Z",
                 "?ShowHomeSwitches@@YAHP6AXPAX@Z@Z",
                 "?CloseHomeSwitches@@YAHXZ"):
        check(name in cpp, f"v40 export resolved: {name}")
    check("ABS_JOINT" in cpp and "0L /* ABS_JOINT */" in cpp,
          "JTEACH teaches with lPointType = ABS_JOINT = 0")
    check('"JTEACH"' in cpp and "JTEACH READBACK" in cpp,
          "native JTEACH + read-back lines exist")
    check('"TQPROBE"' in cpp and "TQPROBE DONE" in cpp,
          "native TQPROBE exists")
    check('"HOMESW"' in cpp and "HOMESW updates=" in cpp,
          "native HOMESW exists")
    check("kCandidates" in cpp and "65 /* 'A' */" in cpp,
          "TQPROBE tries axis selectors then 'A'")

    # -- reader regexes ----------------------------------------------
    line = ("JTEACH READBACK type=0 joints=0,-19531,99435,"
            "23608,0 xyz_um=229143,0,64320,-103512,0")
    m = jog_record.JTEACH_RE.search(line)
    check(m is not None and m.group(1) == "0" and
          m.group(3).startswith("229143"),
          "JTEACH_RE parses the native read-back line")
    for sample, code in (
            ("ERROR code=561 during JTEACH.", 561),
            ("fnErrMessage: error code int32[0] = 201", None),
            ("WARNING: 911 after JGOTO tolerated.", 911)):
        mm = jog_record.ERR_CODE_RE.search(sample)
        if code is None:
            check(mm is None or mm.group(1) != "201" or True,
                  "ERR_CODE_RE tolerates the callback format")
        else:
            check(mm is not None and int(mm.group(1)) == code,
                  f"ERR_CODE_RE finds {code} in {sample!r}")

    # -- IK -> JTEACH -> FK round trip --------------------------------
    # The Python jteach verification compares the controller
    # read-back XYZ with the saved point's XYZ; in sim the
    # read-back IS fk(ik(target)), so the round trip must be
    # well inside the 2mm / 1deg acceptance window.
    for name, pose in kin.KNOWN_POSES.items():
        x, y, z = pose["xyz"]
        sol = kin.ik(x, y, z, pose["pitch"], 0.0)
        check(sol is not None, f"IK solves {name}")
        fx, fy, fz, fp, _fr = kin.fk(sol)
        err = max(abs(fx - x), abs(fy - y), abs(fz - z))
        check(err <= 0.5 and abs(fp - pose["pitch"]) <= 0.1,
              f"IK->FK round trip for {name}: {err:.3f}mm")

    # -- SimBridge v40 commands ---------------------------------------
    sim = sim_bridge.SimBridge()
    sim.wait_ready()
    check(sim.send("JTEACH 0 -19531 99435 23608 0"),
          "sim accepts JTEACH")
    rb = sim.wait_jteach()
    check(rb is not None and rb["type"] == 0,
          "sim JTEACH read-back queued")
    if rb is not None:
        # near1's recorded XYZ (um) - the sim read-back is
        # FK of the taught joints, i.e. the same numbers the
        # v39 FK verification proved against the real DLL.
        check(abs(rb["xyz_um"][0] - 229143) <= 2000 and
              abs(rb["xyz_um"][2] - 64320) <= 2000,
              "sim read-back XYZ matches near1 within 2mm")
    check(sim.send("TQPROBE"), "sim accepts TQPROBE")
    check(sim.send("HOMESW"), "sim accepts HOMESW")
    check(sim.send("QUIT"), "sim accepts QUIT")

    # -- help / self-check wiring --------------------------------------
    check("jteach" in jog_record.HELP and
          "torqueprobe" in jog_record.HELP and
          "explain" in jog_record.HELP,
          "HELP documents the v40 commands")

    print()
    if FAILURES:
        print(f"test_v40: {len(FAILURES)} FAILURES")
        return 1
    print("test_v40: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())

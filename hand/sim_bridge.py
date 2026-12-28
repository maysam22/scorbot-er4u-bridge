"""v42 simulation bridge (--sim): a pure-Python fake bridge.
(v42: SPEED sets the session speed at runtime, mirroring
the native v42 SPEED command. v41: TQPROBE / HOMESW also
fill the result queues the guided 'session' checklist
waits on, mirroring the real bridge's reader-thread
queues.)

Emulates the JogBridge protocol (MOVE / PITCH / GOTO /
JGOTO / JTEACH / TQPROBE / HOMESW / STATUS / MARK / OPEN /
CLOSE / JAW / GRIPMM / QUIT and send_path) with a
trapezoidal motion model at the commanded speed percent,
encoder noise ~0.2mm, and synthetic torque noise. The full
jog_record stack runs against it - calib (synthetic touches
provided by this module), draw2 with preview, verify, the
speed uniformity report and the Python-side collision
watch - with ZERO robot connection, so a whole session can
be rehearsed and its log inspected before touching
hardware. Motion is time-accelerated (samples are stamped
at the model's 10Hz clock but generated without real-time
waits beyond a few ms per sample).

Synthetic sheet: A4 210x297mm lying flat, origin corner at
robot (50, -220, 30)mm, U along +X, V along +Y, pitch
-113476 mdeg. v39: the origin moved in from (230, -105) -
at the drawing pitch the old placement's far points put
the wrist centre up to ~450mm from the shoulder axis,
beyond the 442mm two-link reach (the DLL would refuse
them with 908); the v39 IK pre-flight caught that in
rehearsal. Every sheet point is now reachable at the
synthetic pitch (worst wrist-centre distance ~425mm).
"""

import math
import queue
import random
import time

import smart
import smart_kinematics as kin

HOME5 = [169030, 0, 504328, -63548, 0]
SHEET_ORIGIN_MM = (50.0, -220.0, 30.0)
SHEET_PITCH_MDEG = -113476


def synthetic_corners_mm():
    ox, oy, oz = SHEET_ORIGIN_MM
    return [(ox, oy, oz), (ox + 210.0, oy, oz),
            (ox + 210.0, oy + 297.0, oz), (ox, oy + 297.0, oz)]


class SimBridge:
    """Drop-in replacement for JogBridge in --sim mode."""

    def __init__(self, speed=10, home_speed=100, log_file=None):
        self.is_sim = True   # v39: prompt logic checks this
        # v39: set by jog_record's main loop for --sim
        # --script runs only: draw2's preview confirmation
        # auto-confirms (unattended rehearsal). Interactive
        # sim keeps the prompt.
        self._sim_auto_confirm = False
        self.speed = speed
        self.home_speed = home_speed
        self.log_file = log_file
        self.positions = queue.Queue()
        self.points = queue.Queue()
        self.failures = queue.Queue()
        self.settle_failures = queue.Queue()
        self.collisions = queue.Queue()
        self.overshoots = queue.Queue()
        self.jteach_results = queue.Queue()   # v40
        self.tqprobe_results = queue.Queue()  # v41 (session)
        self.tqprobe_args = queue.Queue()     # v41 (session)
        self.homesw_results = queue.Queue()   # v41 (session)
        self._jteach_readback = None          # v40
        self.settle_fail_total = 0
        self.collision_total = 0
        self.bridge_error_total = 0
        self.overshoot_total = 0
        self.live_samples = []
        self._live_base = 0
        self._pos = list(HOME5) + [0, 0, 0]   # array3-style 8
        self._alive = True
        self._rng = random.Random(38)
        self._t = 0.0
        self.sent = []
        self.last_path_passes = None
        self.torque_available = False   # synthetic noise only
        self._watch = smart.CollisionWatch(baseline=None)
        self.jaw_mm = 0          # v39: synthetic gripper width

    # -- lifecycle ------------------------------------------------
    def wait_ready(self, timeout=None):
        print("[sim] READY (no robot connected)", flush=True)
        return True

    def alive(self):
        return self._alive

    def close(self):
        self._alive = False
        print("[sim] Bridge closed (simulation).", flush=True)

    @staticmethod
    def _drain(q):
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                return

    # -- motion model ---------------------------------------------
    def _animate(self, target5, speed_pct):
        """Trapezoidal move of the TCP to target5 (um/mdeg).

        Generates 10Hz [live]-style samples (XYZ mm) with
        ~0.2mm encoder noise, feeds the Python collision
        watch, and queues the final position reply.
        """
        start = [v / 1000.0 for v in self._pos[:3]]
        goal = [v / 1000.0 for v in target5[:3]]
        dist_mm = smart.dist(start, goal)
        vmax = smart.EFFECTIVE_FULL_SPEED_MM_S * \
            max(1, min(100, speed_pct)) / 100.0
        accel = 300.0     # mm/s^2, sim model only
        if dist_mm < 1e-9:
            duration = 0.3
            t_acc = 0.15
            d_acc = 0.0
        else:
            t_acc = vmax / accel
            d_acc = 0.5 * accel * t_acc * t_acc
            if 2 * d_acc >= dist_mm:      # triangular profile
                t_acc = math.sqrt(dist_mm / accel)
                duration = 2 * t_acc
                d_acc = 0.5 * dist_mm
            else:
                duration = 2 * t_acc + \
                    (dist_mm - 2 * d_acc) / vmax

        def travelled(t):
            if t <= 0:
                return 0.0
            if t >= duration:
                return dist_mm
            if t < t_acc:
                return 0.5 * accel * t * t
            if t <= duration - t_acc:
                return d_acc + vmax * (t - t_acc)
            td = duration - t
            return dist_mm - 0.5 * accel * td * td

        steps = max(1, int(duration / 0.1))
        for k in range(1, steps + 1):
            t = k * 0.1
            frac = travelled(t) / dist_mm if dist_mm > 1e-9 else 1.0
            pos = tuple(start[i] + (goal[i] - start[i]) * frac
                        for i in range(3))
            noisy = tuple(v + self._rng.gauss(0, 0.2)
                          for v in pos)
            self._t += 0.1
            self.live_samples.append((self._t, noisy))
            torque = 1000.0 + self._rng.gauss(0, 30.0)
            hit = self._watch.feed({
                "t": self._t, "pos": noisy,
                "target": tuple(goal), "torque": torque,
                "error201": False, "moving": True})
            if hit is not None:
                self.collision_total += 1
                self.collisions.put(
                    f"COLLISION (sim watch): {hit[0]} {hit[1]}")
                break
            time.sleep(0.002)     # accelerated, not real-time
        self._pos[:5] = list(target5[:5])
        self.positions.put(list(self._pos))

    def _zero_length(self, target5):
        """v43 guard mirror: True when the target is within
        0.3mm (XYZ, um inputs) of the sim's current pose."""
        d2 = sum((target5[i] - self._pos[i]) ** 2
                 for i in range(3))
        return d2 < 300 ** 2

    # -- JogBridge protocol ---------------------------------------
    def send(self, command):
        if not self._alive:
            return False
        self.sent.append(command)
        parts = command.split()
        if not parts:
            return True
        cmd = parts[0].upper()
        if cmd == "STATUS":
            self.positions.put(list(self._pos))
        elif cmd == "MOVE":
            dx, dy, dz = (int(parts[1]), int(parts[2]),
                          int(parts[3]))
            target = [self._pos[0] + dx * 1000,
                      self._pos[1] + dy * 1000,
                      self._pos[2] + dz * 1000,
                      self._pos[3], self._pos[4]]
            self._animate(target, self.speed)
        elif cmd == "GOTO":
            target = [int(v) for v in parts[1:6]]
            if self._zero_length(target):
                print("REJECTED GOTO (v43 guard): target "
                      "within 0.3mm of the current position "
                      "- zero-length move (sim).", flush=True)
                self.positions.put(list(self._pos))
            else:
                self._animate(target, self.speed)
        elif cmd == "JGOTO":
            # v39: joint-space travel - the sim model moves
            # the TCP the same way (no joint model), only
            # the arrival matters here.
            target = [int(v) for v in parts[1:6]]
            if self._zero_length(target):
                print("REJECTED JGOTO (v43 guard): target "
                      "within 0.3mm of the current position "
                      "- zero-length move (sim).", flush=True)
                self.positions.put(list(self._pos))
            else:
                self._animate(target, self.speed)
        elif cmd == "JTEACH":
            # v40: joint teach read-back - FK of the taught
            # joints (the verified DH model) is exactly what
            # the real controller's GetPointInfo would
            # report, so the Python verification path runs
            # unchanged.
            joints_mdeg = [int(v) for v in parts[1:6]]
            deg = [v / 1000.0 for v in joints_mdeg]
            x, y, z, pitch, _roll = kin.fk(deg)
            readback = {
                "type": 0,
                "joints": joints_mdeg + [0, 0, 0],
                "xyz_um": [int(round(x * 1000)),
                           int(round(y * 1000)),
                           int(round(z * 1000)),
                           int(round(pitch * 1000)),
                           joints_mdeg[4], 0, 0, 0],
            }
            self._jteach_readback = readback
            self.jteach_results.put(readback)
            print(f"JTEACH READBACK type=0 joints="
                  f"{','.join(str(v) for v in readback['joints'][:5])} "
                  f"xyz_um="
                  f"{','.join(str(v) for v in readback['xyz_um'][:5])}"
                  f" (sim)", flush=True)
            print("JTEACH done (teach only, no motion) "
                  "(sim).", flush=True)
        elif cmd == "TQPROBE":
            # v40 synthetic: axis 0 (robot) delivers, the
            # rest stay silent - mirrors the header's
            # "0 - Robot" convention as the expected
            # hardware outcome, without claiming it.
            for arg in (0, 1, 2, 3, 4, 5, 6, 65):
                n = 4 if arg == 0 else 0
                print(f"TQPROBE arg={arg} return=1 "
                      f"callbacks={n} raw=0,0,0,0,0,0,0,0 "
                      f"(sim synthetic)", flush=True)
                self.tqprobe_args.put(
                    {"arg": arg, "ret": 1, "callbacks": n})
            print("TQPROBE DONE best_arg=0 restored_arg=0 "
                  "monitor=ON (sim)", flush=True)
            self.tqprobe_results.put(
                {"best_arg": 0, "restored_arg": 0,
                 "monitor": "ON"})
        elif cmd == "HOMESW":
            print("HOMESW updates=3 last8=1,1,1,1,1,0,0,0 "
                  "(sim synthetic)", flush=True)
            self.homesw_results.put(
                {"updates": 3,
                 "last8": [1, 1, 1, 1, 1, 0, 0, 0]})
        elif cmd == "JAW":
            perc = int(round(self.jaw_mm / 70.0 * 100.0))
            print(f"JAW perc={perc} mm={self.jaw_mm} "
                  f"(sim synthetic)", flush=True)
        elif cmd == "GRIPMM":
            self.jaw_mm = max(0, min(70, int(parts[1])))
            print(f"GRIPMM {self.jaw_mm} done (sim).",
                  flush=True)
            perc = int(round(self.jaw_mm / 70.0 * 100.0))
            print(f"JAW perc={perc} mm={self.jaw_mm} "
                  f"(sim synthetic)", flush=True)
        elif cmd == "PITCH":
            target = list(self._pos[:5])
            target[3] += int(parts[1])
            self._animate(target, self.speed)
        elif cmd == "MARK":
            self.points.put((list(self._pos),
                             [0, -7500, 84000, 37000,
                              0, 0, 0, 0]))
        elif cmd in ("OPEN", "CLOSE"):
            self.jaw_mm = 70 if cmd == "OPEN" else 0
            perc = int(round(self.jaw_mm / 70.0 * 100.0))
            print(f"JAW perc={perc} mm={self.jaw_mm} "
                  f"(sim synthetic)", flush=True)
        elif cmd == "SPEED":
            # v42: runtime session speed (native v42 SPEED
            # calls Speed('A', n) itself; the sim just takes
            # the value so later moves animate at it).
            self.speed = max(1, min(100, int(parts[1])))
            print(f"SPEED set to {self.speed}% (sim).",
                  flush=True)
        elif cmd == "QUIT":
            self._alive = False
        return True

    def wait_position(self, timeout=None):
        try:
            return self.positions.get(timeout=1.0)
        except queue.Empty:
            return None

    def current_position(self, timeout=None):
        self._drain(self.positions)
        if not self.send("STATUS"):
            return None
        return self.wait_position(timeout)

    def wait_point(self, timeout=None):
        try:
            return self.points.get(timeout=1.0)
        except queue.Empty:
            return None

    def wait_jteach(self, timeout=None):
        # v40: the sim queues its synthetic read-back in
        # send() itself.
        try:
            return self.jteach_results.get(timeout=1.0)
        except queue.Empty:
            return None

    def send_path(self, points5, speed_pct, pass_um=3000,
                  timeout=300, passes_um=None):
        if passes_um is None:
            passes_um = [0] + [int(pass_um)] * \
                max(0, len(points5) - 2) + \
                ([0] if points5 else [])
        effective, notes = smart.capped_pass_values(
            points5, passes_um)
        for note in notes:
            print(f"PATH PASS CAP (sim): {note}", flush=True)
        self.last_path_passes = effective
        self.sent.append(
            ("PATH", len(points5), speed_pct, effective))
        for pt in points5:
            self._animate(list(pt[:5]), speed_pct)
            if not self.collisions.empty():
                self.collisions.get()
                return "collision", None
        return "done", list(self._pos)

    def live_mark(self):
        return self._live_base + len(self.live_samples)

    def live_since(self, mark):
        start = max(0, mark - self._live_base)
        return list(self.live_samples[start:])

    # -- synthetic calibration data --------------------------------
    def synthetic_touch_z_um(self):
        """v39: the synthetic sheet's touch height (um).
        guided_touch auto-confirms in sim mode once the
        descent reaches this Z - no stdin prompt, so a
        sim + script rehearsal can never block waiting for
        a touch answer that cannot come."""
        return int(round(SHEET_ORIGIN_MM[2] * 1000))

    def synthetic_touches(self):
        """Two touches per corner (+-0.2mm noise) + centre."""
        touches = {}
        names = ("corner1", "corner2", "corner3", "corner4")
        for name, corner in zip(names, synthetic_corners_mm()):
            pair = []
            for _ in range(2):
                xyz = [int(round((corner[i] +
                                   self._rng.gauss(0, 0.2)) * 1000))
                       for i in range(3)]
                xyz += [SHEET_PITCH_MDEG, 0, 0, 0, 0]
                joints = [0, -7500, 84000, 37000, 0, 0, 0, 0]
                pair.append((xyz, joints))
            touches[name] = pair
        return touches

    def synthetic_center_touch(self):
        corners = synthetic_corners_mm()
        centre = tuple(sum(c[i] for c in corners) / 4.0
                       for i in range(3))
        xyz = [int(round((centre[i] +
                           self._rng.gauss(0, 0.2)) * 1000))
               for i in range(3)]
        xyz += [SHEET_PITCH_MDEG, 0, 0, 0, 0]
        return (xyz, [0, -7500, 84000, 37000, 0, 0, 0, 0])

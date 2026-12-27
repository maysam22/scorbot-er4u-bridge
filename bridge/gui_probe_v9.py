"""GUI Initialization probe v9 for Intelitek USBC.dll (SCORBOT-ER 4u).

WHY v9 EXISTS
=============
Evidence 25 Dec 2026 night:
- Vendor ManualMove.exe (MFC GUI dialog): Simulation connects
  (status shows Simulation); On-Line stays Off-Line.
- Vendor USBTEST.exe: USB side stayed empty.
- Our console probes: 3-arg Initialization with any sMode fired
  fnErrMessage instantly, ErrorInfo code 533 'Invalid parameter';
  4-arg with any non-zero sSystemType hung with no callback
  (20s, MyPumpMessages pumping, Win32 PeekMessage pumping, and
  WaitUSBCCommunication variants all included).
- Vendor example source calls 3-arg
  Initialization(INIT_MODE_SIMULAT=2, &InitEnd, &ErrorMessage)
  from an MFC dialog with a 15s timer.

Hypothesis v9 tests: the DLL needs a real GUI window / Windows
message loop in the host process (it may post messages to the
main window), and/or SetParameterFolder before Initialization,
and/or the working directory set to the DLL folder (BIN) so the
ini chain resolves. v9 provides all three: a real tkinter window
with a normal mainloop, chdir to the DLL folder before loading,
and an optional (default OFF) SetParameterFolder call.

IMPORTANT, from the v7 evidence: after the first Initialization
in a process the DLL state is poisoned for that process and
CloseUSBC does not reset it. So v9 allows ONE Initialization per
run: after any init button is clicked the other init buttons are
disabled. Close the window and re-run the script for the next
variant. Click "Init Simulation" FIRST.

No Home/Move/gripper/Control/Stop/SetHome call exists in this
script. Scorbase must be CLOSED (one connection only), controller
ON for online variants, area clear, hand near the red button.

SetParameterFolder is NOT in docs/dll-exports-decoded.md. Its
mangled name below is inferred by analogy with the verified
GetParameterFolder (?GetParameterFolder@@YAHPAD@Z, int(char*))
and is only called if the export actually exists AND the
checkbox is ticked. The default PAR path is likewise a GUESS
from the USBC reference (PAR\\ER4u\\$Default under BIN); verify
before trusting it. Checkbox defaults OFF.

RUNNER NOTE -- exact command
============================
    py -3.12-32 bridge\\gui_probe_v9.py

Then click "Init Simulation (3-arg, sMode=2)" first and wait
20 seconds. Everything is logged to gui-probe.log beside this
script; send that file (or a screenshot) to Muse. For each other
variant: close the window, re-run the script, click that button.
"""
from __future__ import annotations

import ctypes
import os
import platform
import queue
import struct
import sys
import time
from pathlib import Path

DEFAULT_DLL = Path(r"C:\Intelitek\SCORBASE\BIN\USBC.dll")
LOG_PATH = Path(__file__).resolve().with_name("gui-probe.log")

MODE_ONLINE = 1        # real robot
MODE_SIMULATION = 2    # INIT_MODE_SIMULAT in vendor USBCDEF.h
SYSTEM_ER4USB = 41

WAIT_SECONDS = 20.0
PUMP_INTERVAL_MS = 50
DUMP_BYTES = 128

# Mangled export names demangled with llvm-undname; __cdecl => CDLL.
MANGLED_INIT_3ARG = "?Initialization@@YAHFP6AXPAX@Z1@Z"
MANGLED_INIT_4ARG = "?Initialization@@YAHFFP6AXPAX@Z1@Z"
MANGLED_CLOSE_USBC = "?CloseUSBC@@YAXXZ"
MANGLED_MY_PUMP_MESSAGES = "?MyPumpMessages@@YAHXZ"
MANGLED_GET_PARAMETER_FOLDER = "?GetParameterFolder@@YAHPAD@Z"
# NOT verified: inferred by analogy with GetParameterFolder above.
MANGLED_SET_PARAMETER_FOLDER_GUESS = "?SetParameterFolder@@YAHPAD@Z"

# GUESS from the USBC reference; checkbox defaults OFF.
DEFAULT_PAR_PATH_GUESS = r"C:\Intelitek\SCORBASE\BIN\PAR\ER4u\$Default"

INI_NAMES = ("usbc.ini", "er4conf.ini")

GETTERS = {
    "?GetVersion@@YAHPAK@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_ulong)]),
    "?GetUSBDeviceNumber@@YAHPAH@Z": (ctypes.c_int, [ctypes.POINTER(ctypes.c_int)]),
    "?IsOnLineOk@@YAHXZ": (ctypes.c_int, []),
    "?IsEmergency@@YAHXZ": (ctypes.c_int, []),
    "?GetMode@@YAFXZ": (ctypes.c_short, []),
}

CALLBACK_TYPE = ctypes.CFUNCTYPE(None, ctypes.c_void_p)

INIT_BUTTONS = (
    # (label, variant, sMode, sSystemType or None)
    ("Init Simulation (3-arg, sMode=2)", "3arg", MODE_SIMULATION, None),
    ("Init Online (3-arg, sMode=1)", "3arg", MODE_ONLINE, None),
    ("Init 4-arg Sim (sMode=2, sys=41)", "4arg", MODE_SIMULATION, SYSTEM_ER4USB),
    ("Init 4-arg Online (sMode=1, sys=41)", "4arg", MODE_ONLINE, SYSTEM_ER4USB),
)


def find_dll() -> Path | None:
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


def extract_strings(data: bytes) -> list[str]:
    """Printable ASCII and UTF-16LE runs of length >= 4 (as v6)."""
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
    seen: set[str] = set()
    unique = []
    for s in found:
        if s not in seen:
            seen.add(s)
            unique.append(s)
    return unique


def describe_callback_bytes(data: bytes | None, copy_error: str | None) -> list[str]:
    """Human-readable lines for a copied callback struct (as v6)."""
    lines: list[str] = []
    if copy_error:
        lines.append(f"  COPY FAILED: {copy_error}")
        return lines
    if data is None:
        lines.append("  pointer was NULL; nothing to copy.")
        return lines
    int32s = struct.unpack("<16i", data[:64])
    lines.append(f"  error/info code int32[0] = {int32s[0]}")
    lines.append(f"  first 16 int32 LE: {list(int32s)}")
    strings = extract_strings(data)
    if strings:
        lines.append("  printable strings found:")
        lines.extend(f"    {s!r}" for s in strings)
    else:
        lines.append("  no printable strings (>=4 chars) in the copy.")
    for off in range(0, len(data), 16):
        chunk = data[off:off + 16]
        hex_part = " ".join(f"{b:02x}" for b in chunk)
        ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        lines.append(f"  {off:04x}: {hex_part:<47}  |{ascii_part}|")
    return lines


class GuiProbe:
    """tkinter window + DLL session. One Initialization per run."""

    def __init__(self, tk, root) -> None:
        self.tk = tk
        self.root = root
        self.dll = None
        self.pump = None
        self.events: queue.Queue = queue.Queue()
        self.started_at: float | None = None
        self.waiting_until: float | None = None
        self.init_done = False
        self.pump_calls = 0
        self.pump_errors = 0
        self._keep_alive: list = []
        self._log_file = open(LOG_PATH, "a", encoding="utf-8", errors="replace")

        root.title("SCORBOT-ER 4u GUI probe v9 -- motion locked")
        root.geometry("760x560")
        self.status = tk.Label(
            root, text="Starting...", anchor="w", font=("Consolas", 11, "bold"))
        self.status.pack(fill="x", padx=8, pady=(8, 2))
        tk.Label(
            root,
            text="ONE Initialization per run (DLL state poisons after the first). "
                 "Click Init Simulation FIRST. Scorbase must be CLOSED.",
            anchor="w", wraplength=740, justify="left",
        ).pack(fill="x", padx=8, pady=(0, 6))

        self.init_buttons = []
        frame = tk.Frame(root)
        frame.pack(fill="x", padx=8)
        for label, variant, s_mode, s_system in INIT_BUTTONS:
            button = tk.Button(
                frame, text=label,
                command=lambda v=variant, m=s_mode, s=s_system:
                    self.on_init_clicked(v, m, s),
            )
            button.pack(side="left", padx=2, pady=2)
            self.init_buttons.append(button)

        opt = tk.Frame(root)
        opt.pack(fill="x", padx=8, pady=4)
        self.set_par_var = tk.BooleanVar(value=False)
        tk.Checkbutton(
            opt, text="SetParameterFolder first (export + path are GUESSES)",
            variable=self.set_par_var,
        ).pack(side="left")
        self.par_entry = tk.Entry(opt, width=52)
        self.par_entry.insert(0, DEFAULT_PAR_PATH_GUESS)
        self.par_entry.pack(side="left", padx=4)

        row = tk.Frame(root)
        row.pack(fill="x", padx=8, pady=2)
        tk.Button(row, text="Read getters + GetParameterFolder",
                  command=self.read_getters).pack(side="left", padx=2)
        tk.Button(row, text="CloseUSBC", command=self.close_usbc).pack(
            side="left", padx=2)

        self.log_widget = tk.Text(root, font=("Consolas", 9), wrap="word")
        self.log_widget.pack(fill="both", expand=True, padx=8, pady=8)

        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.setup_dll()
        self.root.after(PUMP_INTERVAL_MS, self.tick)

    # -- logging ------------------------------------------------------
    def log(self, message: str = "") -> None:
        stamp = time.strftime("%H:%M:%S")
        line = f"[{stamp}] {message}" if message else ""
        self.log_widget.insert("end", line + "\n")
        self.log_widget.see("end")
        print(line, flush=True)
        try:
            self._log_file.write(line + "\n")
            self._log_file.flush()
        except OSError:
            pass

    def set_status(self, text: str) -> None:
        self.status.config(text=text)

    # -- setup --------------------------------------------------------
    def setup_dll(self) -> None:
        self.log("=" * 60)
        self.log("GUI probe v9 started. No motion call exists in this script.")
        self.log(f"OS: {platform.system()} {platform.release()} ({platform.machine()})")
        self.log(f"Python: {platform.python_version()}  {sys.executable}")
        bitness = struct.calcsize("P") * 8
        self.log(f"Python bitness: {bitness}-bit")
        if platform.system() != "Windows" or bitness != 32:
            self.log("NEEDS 32-bit Python on Windows: py -3.12-32 bridge\\gui_probe_v9.py")
            self.set_status("Wrong Python/OS -- see log")
            self.disable_init_buttons()
            return
        dll_path = find_dll()
        self.log(f"USBC.dll: {dll_path if dll_path else 'NOT FOUND'}")
        if dll_path is None:
            self.set_status("USBC.dll NOT FOUND")
            self.disable_init_buttons()
            return
        self.log(f"Working directory before chdir: {Path.cwd()}")
        try:
            os.chdir(dll_path.parent)
        except OSError as exc:
            self.log(f"chdir to DLL folder FAILED: {exc}")
        self.log(f"Working directory now: {Path.cwd()}")
        try:
            present = {e.name.lower(): e.name for e in dll_path.parent.iterdir()}
            for name in INI_NAMES:
                found = present.get(name)
                self.log(f"  {name}: {'FOUND as ' + found if found else 'NOT FOUND'}")
        except OSError as exc:
            self.log(f"  could not list DLL folder: {exc}")
        if hasattr(os, "add_dll_directory"):
            try:
                os.add_dll_directory(str(dll_path.parent))
            except OSError as exc:
                self.log(f"add_dll_directory note: {exc}")
        self.log("Loading DLL ...")
        try:
            self.dll = ctypes.CDLL(str(dll_path))  # __cdecl exports
        except OSError as exc:
            self.log(f"DLL LOAD FAILED: {exc}")
            self.set_status("DLL load failed")
            self.disable_init_buttons()
            return
        self.log("DLL loaded OK (window already open, mainloop running).")
        try:
            self.pump = getattr(self.dll, MANGLED_MY_PUMP_MESSAGES)
            self.pump.restype = ctypes.c_int
            self.pump.argtypes = []
            self.log("MyPumpMessages export found; will pump while waiting.")
        except AttributeError:
            self.log("MyPumpMessages export NOT FOUND; mainloop only.")
        self.set_status("Ready -- click Init Simulation first")

    def disable_init_buttons(self) -> None:
        for button in self.init_buttons:
            button.config(state="disabled")

    # -- callbacks (may fire on any thread: queue only) ---------------
    def _callback(self, name: str, pointer: int | None) -> None:
        elapsed = time.monotonic() - self.started_at if self.started_at else 0.0
        data: bytes | None = None
        copy_error: str | None = None
        if pointer:
            try:
                data = ctypes.string_at(pointer, DUMP_BYTES)
            except Exception as exc:  # noqa: BLE001 - report, never hide
                copy_error = f"{type(exc).__name__}: {exc}"
        self.events.put((name, elapsed, pointer, data, copy_error))

    def on_init_end(self, pointer: int | None) -> None:
        self._callback("fnInitEnd (SUCCESS, ConfigData*)", pointer)

    def on_error(self, pointer: int | None) -> None:
        self._callback("fnErrMessage (ERROR, ErrorInfo*)", pointer)

    # -- actions ------------------------------------------------------
    def maybe_set_parameter_folder(self) -> None:
        if not self.set_par_var.get():
            return
        path = self.par_entry.get().strip()
        self.log(f"SetParameterFolder checkbox ON; path (GUESS): {path!r}")
        try:
            func = getattr(self.dll, MANGLED_SET_PARAMETER_FOLDER_GUESS)
        except AttributeError:
            self.log(f"  export NOT FOUND ({MANGLED_SET_PARAMETER_FOLDER_GUESS}); "
                     "skipping.")
            return
        func.restype = ctypes.c_int
        func.argtypes = [ctypes.c_char_p]
        try:
            rc = func(path.encode("mbcs", errors="replace"))
            self.log(f"  SetParameterFolder return={rc} (meaning unverified)")
        except Exception as exc:  # noqa: BLE001
            self.log(f"  SetParameterFolder EXCEPTION {type(exc).__name__}: {exc}")

    def on_init_clicked(self, variant: str, s_mode: int,
                        s_system: int | None) -> None:
        if self.dll is None or self.init_done:
            return
        self.init_done = True
        self.disable_init_buttons()
        mode_name = "SIMULATION" if s_mode == MODE_SIMULATION else "ONLINE (real robot)"
        plan = (f"{variant} Initialization(sMode={s_mode}"
                + (f", sSystemType={s_system}" if s_system is not None else "")
                + f", fnInitEnd, fnErrMessage) [{mode_name}]")
        self.log("-" * 60)
        self.log(f"Clicked: {plan}")
        if s_mode == MODE_ONLINE:
            self.log("WARNING: ONLINE = real controller. Area clear, "
                     "hand near red button. Still no motion command.")
        self.maybe_set_parameter_folder()
        mangled = MANGLED_INIT_3ARG if variant == "3arg" else MANGLED_INIT_4ARG
        try:
            initialization = getattr(self.dll, mangled)
        except AttributeError:
            self.log(f"Initialization export NOT FOUND ({mangled})")
            self.set_status("Initialization export not found")
            return
        initialization.restype = ctypes.c_int
        initialization.argtypes = (
            [ctypes.c_short, CALLBACK_TYPE, CALLBACK_TYPE] if variant == "3arg"
            else [ctypes.c_short, ctypes.c_short, CALLBACK_TYPE, CALLBACK_TYPE]
        )
        fn_init_end = CALLBACK_TYPE(self.on_init_end)
        fn_error = CALLBACK_TYPE(self.on_error)
        self._keep_alive.extend([fn_init_end, fn_error])
        self.log(f"Calling {plan} ...")
        self.set_status(f"Waiting for callback ({mode_name})...")
        self.started_at = time.monotonic()
        self.waiting_until = self.started_at + WAIT_SECONDS
        self.pump_calls = 0
        self.pump_errors = 0
        try:
            if variant == "3arg":
                init_return = initialization(s_mode, fn_init_end, fn_error)
            else:
                init_return = initialization(s_mode, s_system, fn_init_end, fn_error)
            self.log(f"  Initialization return value = {init_return} "
                     "(return alone does NOT prove success; fnInitEnd does)")
        except Exception as exc:  # noqa: BLE001
            self.log(f"  Initialization EXCEPTION {type(exc).__name__}: {exc}")
            self.waiting_until = None
            self.set_status("Initialization raised -- see log")

    def read_getters(self) -> None:
        if self.dll is None:
            self.log("DLL not loaded; getters unavailable.")
            return
        self.log("Read-only getters:")
        for mangled, (restype, argtypes) in GETTERS.items():
            label = mangled.split("@@")[0].lstrip("?")
            try:
                func = getattr(self.dll, mangled)
            except AttributeError:
                self.log(f"  {label}: EXPORT NOT FOUND")
                continue
            func.restype = restype
            func.argtypes = argtypes
            try:
                if argtypes:
                    out = (ctypes.c_ulong(0) if label == "GetVersion"
                           else ctypes.c_int(-1))
                    rc = func(ctypes.byref(out))
                    self.log(f"  {label}: return={rc}  out_value={out.value}")
                else:
                    self.log(f"  {label}: return={func()}")
            except Exception as exc:  # noqa: BLE001
                self.log(f"  {label}: EXCEPTION {type(exc).__name__}: {exc}")
        try:
            func = getattr(self.dll, MANGLED_GET_PARAMETER_FOLDER)
            func.restype = ctypes.c_int
            func.argtypes = [ctypes.c_char_p]
            buffer = ctypes.create_string_buffer(512)
            rc = func(buffer)
            self.log(f"  GetParameterFolder: return={rc}  folder={buffer.value!r}")
        except AttributeError:
            self.log("  GetParameterFolder: EXPORT NOT FOUND")
        except Exception as exc:  # noqa: BLE001
            self.log(f"  GetParameterFolder: EXCEPTION {type(exc).__name__}: {exc}")

    def close_usbc(self) -> None:
        if self.dll is None:
            self.log("DLL not loaded; nothing to close.")
            return
        self.log("Calling CloseUSBC() ...")
        try:
            func = getattr(self.dll, MANGLED_CLOSE_USBC)
            func.restype = None
            func.argtypes = []
            func()
            self.log("  CloseUSBC done.")
        except Exception as exc:  # noqa: BLE001
            self.log(f"  CloseUSBC: EXCEPTION {type(exc).__name__}: {exc}")
        self.waiting_until = None

    def on_close(self) -> None:
        if self.dll is not None and self.init_done:
            self.close_usbc()
        self.log("Window closing. Send gui-probe.log to Muse.")
        try:
            self._log_file.close()
        except OSError:
            pass
        self.root.destroy()

    # -- mainloop tick: drain callbacks, pump, timeout ----------------
    def tick(self) -> None:
        while True:
            try:
                name, elapsed, pointer, data, copy_error = self.events.get_nowait()
            except queue.Empty:
                break
            address = f"0x{pointer:08X}" if pointer else "NULL"
            self.log(f"CALLBACK: {name} fired after {elapsed:.2f}s, pointer={address}")
            for line in describe_callback_bytes(data, copy_error):
                self.log(line)
            self.waiting_until = None
            if name.startswith("fnInitEnd"):
                self.set_status("SUCCESS: fnInitEnd fired -- STOP, report to Muse")
                self.log("Initialization SUCCEEDED. STOP HERE: do not click "
                         "anything else except Read getters / CloseUSBC.")
            else:
                self.set_status("ERROR callback fired -- see log")
                self.log("Initialization FAILED (fnErrMessage). Close window "
                         "and re-run for the next variant.")
            self.read_getters()
        if self.waiting_until is not None:
            if self.pump is not None:
                try:
                    self.pump()
                    self.pump_calls += 1
                except Exception:  # noqa: BLE001 - count only
                    self.pump_errors += 1
            remaining = self.waiting_until - time.monotonic()
            if remaining <= 0:
                self.waiting_until = None
                self.log(f"NO callback within {WAIT_SECONDS:.0f}s "
                         f"(MyPumpMessages calls: {self.pump_calls}, "
                         f"errors: {self.pump_errors}; tkinter mainloop ran "
                         "the whole time).")
                self.set_status("TIMEOUT: no callback -- see log")
                self.read_getters()
                self.log("Close window and re-run for the next variant.")
            else:
                self.set_status(
                    f"Waiting for callback... {remaining:.0f}s left "
                    f"(pump calls: {self.pump_calls})")
        self.root.after(PUMP_INTERVAL_MS, self.tick)


def main() -> int:
    if platform.system() != "Windows":
        print("This probe only runs on the Windows laptop connected to the robot.")
        print("Run: py -3.12-32 bridge\\gui_probe_v9.py")
        print("Nothing was loaded and nothing was called.")
        return 2
    import tkinter as tk

    root = tk.Tk()
    GuiProbe(tk, root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

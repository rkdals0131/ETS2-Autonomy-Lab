"""Game keys through SendInput scan codes (DirectInput sees them like real keys).

Bindings are the ETS_SysID profile's (controls.sii): B engine brake, ; and ' retarder
up and down, U lift axle, left Shift and Ctrl gear up and down, ` console. The game window must have focus.

Unlike the driving axes (200 ms command window) and the lease (5 s), a key a script holds
down and a console setting it changed stay in the game when the script dies. Every key()
goes through UNDO, which mirrors the held keys and the changed settings (with the value to
type back) to bridge/recordings/state/game_keys.json: written before a key goes down or a
setting is typed, cleared once it is undone. Scripts undo on exit, on exceptions and on
Ctrl+C (cleanup(): a second Ctrl+C only cuts the waits short), and let the keys up when the
console closes. A hard kill runs nothing, so the next sysid script, or

  py -3 apps/sysid/game_keys.py --restore

lets the recorded keys up and types the recorded settings back once the truck stands still.
"""
import argparse, contextlib, ctypes, json, os, signal, sys, threading, time
from ctypes import wintypes
from pathlib import Path

STATE_FILE = Path(__file__).resolve().parents[2] / "bridge" / "recordings" / "state" / "game_keys.json"

SCAN = {}
for start, row in ((0x10, "qwertyuiop"), (0x1E, "asdfghjkl"), (0x2C, "zxcvbnm")):
    for i, c in enumerate(row):
        SCAN[c] = start + i
for i, c in enumerate("1234567890"):
    SCAN[c] = 0x02 + i
SCAN[" "], SCAN["-"] = 0x39, 0x0C
ENTER, GRAVE, SHIFT = 0x1C, 0x29, 0x2A
ENGINE_BRAKE, RETARDER_UP, RETARDER_DOWN, LIFT_AXLE = 0x30, 0x27, 0x28, 0x16
GEAR_UP, GEAR_DOWN = 0x2A, 0x1D  # left Shift, left Ctrl (sequential gearbox)


class KEYBDINPUT(ctypes.Structure):
    _fields_ = [("wVk", wintypes.WORD), ("wScan", wintypes.WORD), ("dwFlags", wintypes.DWORD),
                ("time", wintypes.DWORD), ("dwExtraInfo", ctypes.c_size_t)]


class INPUT(ctypes.Structure):
    class _U(ctypes.Union):
        _fields_ = [("ki", KEYBDINPUT), ("pad", ctypes.c_byte * 32)]
    _anonymous_ = ("u",)
    _fields_ = [("type", wintypes.DWORD), ("u", _U)]


_k32 = ctypes.WinDLL("kernel32", use_last_error=True)
_k32.OpenProcess.restype = wintypes.HANDLE
_k32.GetExitCodeProcess.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
_k32.GetProcessTimes.argtypes = [wintypes.HANDLE] + [ctypes.POINTER(ctypes.c_uint64)] * 4
_k32.CloseHandle.argtypes = [wintypes.HANDLE]
_k32.SetConsoleCtrlHandler.argtypes = [ctypes.c_void_p, wintypes.BOOL]


def started(pid):
    """Creation time (FILETIME ticks) of a running process, None when it is gone: with the
    pid it names one process, also after the pid is reused."""
    handle = _k32.OpenProcess(0x1000, False, pid)  # PROCESS_QUERY_LIMITED_INFORMATION
    if not handle:
        return None
    try:
        code, created, unused = wintypes.DWORD(), ctypes.c_uint64(), ctypes.c_uint64()
        if not _k32.GetExitCodeProcess(handle, ctypes.byref(code)) or code.value != 259:  # STILL_ACTIVE
            return None
        if not _k32.GetProcessTimes(handle, ctypes.byref(created), ctypes.byref(unused), ctypes.byref(unused), ctypes.byref(unused)):
            return None
        return created.value
    finally:
        _k32.CloseHandle(handle)


class Undo:
    """Held keys and changed console settings, mirrored to a state file (module doc)."""

    def __init__(self, path=STATE_FILE):
        self.path = Path(path)
        self.lock = threading.RLock()  # the console close handler runs on its own thread
        self.keys, self.settings = set(), {}  # scan codes down; console variable -> value to type back
        self.me = None

    def _save(self):
        if not self.keys and not self.settings:
            with contextlib.suppress(FileNotFoundError):
                self.path.unlink()
            return
        if self.me is None:
            self.me = (os.getpid(), started(os.getpid()))
        data = {"pid": self.me[0], "started": self.me[1], "script": Path(sys.argv[0]).name,
                "keys": sorted(self.keys), "settings": self.settings}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_bytes(json.dumps(data).encode())
        os.replace(tmp, self.path)

    def down(self, scan):
        """Before a key goes down."""
        with self.lock:
            if scan not in self.keys:
                self.keys.add(scan)
                self._save()

    def up(self, scan):
        """After a key is up."""
        with self.lock:
            if scan in self.keys:
                self.keys.discard(scan)
                self._save()

    def changing(self, name, original):
        """Before a console setting is typed: the value that puts it back (the first one wins)."""
        with self.lock:
            if name not in self.settings:
                self.settings[name] = str(original)
                self._save()

    def restored(self, name):
        with self.lock:
            if self.settings.pop(name, None) is not None:
                self._save()

    def let_go(self):
        """Every held key up (a repeated key-up is harmless)."""
        with self.lock:
            for scan in sorted(self.keys):
                _send(scan, False)
            if self.keys:
                self.keys.clear()
                self._save()

    def adopt(self):
        """Take over what an earlier run left in the state file (None without one). Raises
        RuntimeError while that run is still alive: it still owns its keys."""
        with self.lock:
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
            except FileNotFoundError:
                return None
            except ValueError:
                data = {}
            pid = data.get("pid")
            if pid and pid != os.getpid() and data.get("started") is not None and started(pid) == data["started"]:
                raise RuntimeError(f"{data.get('script', 'another script')} (pid {pid}) is running and holds game keys or "
                                   f"console settings ({self.path}); stop it first")
            self.keys |= {int(k) for k in data.get("keys", [])}
            for name, value in (data.get("settings") or {}).items():
                self.settings.setdefault(name, str(value))
            self._save()
            return data


UNDO = Undo()
INTERRUPTED = threading.Event()  # Ctrl+C inside cleanup(): waits give up, undo steps still run
_console_handler = None


def _send(scan, down):
    event = INPUT(type=1)  # INPUT_KEYBOARD
    event.ki = KEYBDINPUT(0, scan, 0x0008 | (0 if down else 0x0002), 0, 0)  # SCANCODE, KEYUP
    ctypes.windll.user32.SendInput(1, ctypes.byref(event), ctypes.sizeof(INPUT))


def key(scan, down):
    if down:
        UNDO.down(scan)
        _send(scan, True)
    else:
        _send(scan, False)
        UNDO.up(scan)


@contextlib.contextmanager
def cleanup():
    """Undo code that must run to the end: a Ctrl+C inside does not raise, it sets
    INTERRUPTED so waits (braking to a stop, a truck that has to stop before the console)
    give up while disarming and letting keys up still happen. Leaving it lets every key up."""
    def note(*_):
        if not INTERRUPTED.is_set():
            print("Ctrl+C during cleanup: not waiting any more; disarm and key release still run", flush=True)
        INTERRUPTED.set()
    INTERRUPTED.clear()
    try:
        previous = signal.signal(signal.SIGINT, note)
    except ValueError:  # not the main thread
        previous = None
    try:
        yield
    finally:
        try:
            UNDO.let_go()
        finally:
            if previous is not None:
                signal.signal(signal.SIGINT, previous)


def guard_console_close():
    """When the console window closes, or at logoff or shutdown, Windows ends the process a
    few seconds later without running Python handlers: let the held keys up then. Console
    settings need a stopped truck and stay in the state file for the next run."""
    global _console_handler
    if _console_handler:
        return

    @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.DWORD)
    def handler(event):
        if event in (2, 5, 6):  # CTRL_CLOSE_EVENT, CTRL_LOGOFF_EVENT, CTRL_SHUTDOWN_EVENT
            with contextlib.suppress(Exception):
                UNDO.let_go()
        return False  # the next handler (Python's Ctrl+C, then the default exit) runs as before
    _console_handler = handler
    _k32.SetConsoleCtrlHandler(handler, True)


def restore_settings(speed, focus=lambda: None, focused=lambda: True, tick=lambda: None, say=print, quiet_s=20.0,
                     type_console=None):
    """Type back every recorded console setting once the truck stands still (letters are
    driving keys). After quiet_s without a standstill say so and keep waiting; a Ctrl+C inside
    cleanup() gives up and leaves them recorded for --restore. speed() is m/s or None
    (unknown). True when no setting is left."""
    pending = dict(UNDO.settings)
    if not pending:
        return True
    commands = [f"{name} {value}" for name, value in pending.items()]
    start, told = time.monotonic(), False
    while True:
        v = speed()
        if v is not None and abs(v) < 0.5:
            break
        if INTERRUPTED.is_set():
            say("NOT restored: type", " and ".join(commands), "in the console, or run py -3 apps/sysid/game_keys.py --restore")
            return False
        if not told and time.monotonic() - start > quiet_s:
            say("truck still moving: typing", " and ".join(commands), "once it stands still (Ctrl+C leaves them for",
                "py -3 apps/sysid/game_keys.py --restore)")
            told = True
        tick()
        time.sleep(0.2)
    (type_console or console)(*commands, focus=focus, tick=tick, focused=focused)
    for name in pending:
        UNDO.restored(name)
    say("restored", ", ".join(commands))
    return True


def tap(scan, hold=0.05):
    key(scan, True); time.sleep(hold); key(scan, False); time.sleep(0.05)


def type_text(text, tick=lambda: None, ready=lambda: None):
    for c in text:
        ready()
        if c == "_":
            key(SHIFT, True); tap(SCAN["-"]); key(SHIFT, False)
        else:
            tap(SCAN[c])
        tick()


def console(*commands, focus=lambda: None, tick=lambda: None, focused=lambda: True, wait_s=600):
    """Open the game console, run the commands, close it. Letters are driving keys, so
    only type into a stopped truck that nobody drives. tick() runs between keys (a lease
    heartbeat: typing takes longer than its 5 s). Before every key, wait while focused()
    is false, so keys never go to another window."""
    def ready():
        until = time.monotonic() + wait_s
        while not focused():
            if time.monotonic() > until:
                raise TimeoutError(f"game window not in front for {wait_s} s while typing in the console")
            tick()
            time.sleep(0.05)
    focus()
    time.sleep(0.8)
    ready()
    tap(GRAVE)
    time.sleep(0.6)
    for command in commands:
        type_text(command, tick, ready)
        ready()
        tap(ENTER)
        time.sleep(0.3)
        tick()
    ready()
    tap(GRAVE)
    time.sleep(0.6)
    tick()


class Tapper:
    """Key taps inside a control loop without sleeping: press() puts a key down and
    update(), called every frame, lets it up after `hold` seconds."""

    def __init__(self, hold=0.06, gap=0.25):
        self.hold, self.gap = hold, gap
        self.down, self.since, self.last = None, 0.0, -1e9

    def ready(self):
        return self.down is None and time.monotonic() - self.last >= self.gap

    def press(self, scan):
        key(scan, True)
        self.down, self.since = scan, time.monotonic()

    def update(self):
        if self.down is not None and time.monotonic() - self.since >= self.hold:
            key(self.down, False)
            self.down, self.last = None, time.monotonic()

    def release(self):
        if self.down is not None:
            key(self.down, False)
            self.down = None


class Lever:
    """Steps a notched control (the retarder) toward a target position, one tap at a time,
    reading the position from a channel each frame."""

    def __init__(self, up, down, tapper=None):
        self.up, self.down = up, down
        self.tapper = tapper or Tapper()

    def update(self, position, target):
        self.tapper.update()
        if position is None or position == target or not self.tapper.ready():
            return
        self.tapper.press(self.up if position < target else self.down)


def main():
    p = argparse.ArgumentParser(description="Undo what a killed sysid script left in the game (state file "
                                            f"{STATE_FILE.relative_to(STATE_FILE.parents[3])}): held keys up, changed console "
                                            "settings typed back once the truck stands still")
    p.add_argument("--restore", action="store_true", help="do it (the only action)")
    if not p.parse_args().restore:
        p.print_help()
        return 2
    import sysid_drive  # the game window and the speed come from the ot pipe
    return 0 if sysid_drive.recover(quiet=False) else 1


if __name__ == "__main__":
    # One module object, whether run or imported (UNDO must be the one sysid_drive uses).
    import game_keys
    sys.exit(game_keys.main())

"""Global Windows keyboard and USB joystick/wheel hotkey listener."""

from __future__ import annotations

import ctypes
import logging
import sys
import threading
import time
from typing import Callable, Dict, Optional, Tuple, Union

from tracker.config import HotkeyConfig

logger = logging.getLogger(__name__)

_JOY_RETURNBUTTONS = 0x0080
_JOYERR_NOERROR = 0
_MAX_JOY_IDS = 16
_POLL_INTERVAL_S = 0.01
_DEBOUNCE_S = 0.25

# Skip mouse buttons (1, 2, 4, 5, 6), control/undefined low codes (0, 3, 7),
# generic modifier duplicates (16=Shift, 17=Ctrl, 18=Alt; prefer 160..165), and 255.
_SKIPPED_LEARN_VKS = frozenset({0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 255})
_LEARNABLE_VKS = tuple(vk for vk in range(8, 255) if vk not in _SKIPPED_LEARN_VKS)

_VK_LABELS: Dict[int, str] = {
    8: "Backspace",
    9: "Tab",
    13: "Enter",
    16: "Shift",
    17: "Ctrl",
    18: "Alt",
    19: "Pause",
    20: "Caps Lock",
    27: "Esc",
    32: "Space",
    33: "Page Up",
    34: "Page Down",
    35: "End",
    36: "Home",
    37: "Left",
    38: "Up",
    39: "Right",
    40: "Down",
    44: "Print Screen",
    45: "Insert",
    46: "Delete",
    91: "Left Win",
    92: "Right Win",
    93: "Menu",
    106: "Numpad *",
    107: "Numpad +",
    109: "Numpad -",
    110: "Numpad .",
    111: "Numpad /",
    144: "Num Lock",
    145: "Scroll Lock",
    160: "Left Shift",
    161: "Right Shift",
    162: "Left Ctrl",
    163: "Right Ctrl",
    164: "Left Alt",
    165: "Right Alt",
    186: ";",
    187: "=",
    188: ",",
    189: "-",
    190: ".",
    191: "/",
    192: "`",
    219: "[",
    220: "\\",
    221: "]",
    222: "'",
}
for _i in range(1, 25):
    _VK_LABELS[111 + _i] = f"F{_i}"
for _i in range(10):
    _VK_LABELS[96 + _i] = f"Numpad {_i}"

_TONE_SEQUENCES: Dict[str, Tuple[Tuple[int, int], ...]] = {
    "calibrated": ((660, 70), (880, 90)),
    "recenter": ((784, 75),),
    "pause": ((440, 90),),
}

ParsedBinding = Union[Tuple[str, int], Tuple[str, int, int]]


class JOYINFOEX(ctypes.Structure):
    """Windows multimedia JOYINFOEX structure (13 uint32 fields, 64-bit safe)."""

    _fields_ = [
        ("dwSize", ctypes.c_uint32),
        ("dwFlags", ctypes.c_uint32),
        ("dwXpos", ctypes.c_uint32),
        ("dwYpos", ctypes.c_uint32),
        ("dwZpos", ctypes.c_uint32),
        ("dwRpos", ctypes.c_uint32),
        ("dwUpos", ctypes.c_uint32),
        ("dwVpos", ctypes.c_uint32),
        ("dwButtons", ctypes.c_uint32),
        ("dwButtonNumber", ctypes.c_uint32),
        ("dwPOV", ctypes.c_uint32),
        ("dwReserved1", ctypes.c_uint32),
        ("dwReserved2", ctypes.c_uint32),
    ]


def _parse_binding(binding: str) -> Optional[ParsedBinding]:
    """Parse a binding string ('KEY:<vk>' or 'JOY:<id>:<btn>') into a tuple."""
    raw = (binding or "").strip()
    if not raw:
        return None

    parts = raw.split(":")
    kind = parts[0].upper()

    if kind == "KEY" and len(parts) == 2:
        try:
            vk = int(parts[1])
        except ValueError:
            return None
        if 0 <= vk <= 255:
            return ("KEY", vk)
        return None

    if kind == "JOY" and len(parts) == 3:
        try:
            joy_id = int(parts[1])
            btn_idx = int(parts[2])
        except ValueError:
            return None
        if 0 <= joy_id < _MAX_JOY_IDS and 0 <= btn_idx < 32:
            return ("JOY", joy_id, btn_idx)
        return None

    return None


def format_binding_label(binding: str) -> str:
    """Return a human-readable label for a keyboard or joystick binding string."""
    parsed = _parse_binding(binding)
    if parsed is None:
        cleaned = (binding or "").strip()
        return cleaned if cleaned else "Unbound"

    if parsed[0] == "KEY":
        vk = parsed[1]
        if vk in _VK_LABELS:
            return _VK_LABELS[vk]
        if 48 <= vk <= 57 or 65 <= vk <= 90:
            return chr(vk)
        return f"VK {vk}"

    _, joy_id, btn_idx = parsed
    return f"Wheel #{joy_id} Btn {btn_idx + 1}"


def play_feedback_tone(kind: str, enabled: bool = True) -> None:
    """Play a non-blocking audio feedback tone via winsound.Beep."""
    if not enabled:
        return
    notes = _TONE_SEQUENCES.get(kind)
    if notes is None:
        return

    def _run() -> None:
        try:
            import winsound

            for freq, duration_ms in notes:
                winsound.Beep(freq, duration_ms)
        except Exception:
            pass

    threading.Thread(target=_run, name=f"tone-{kind}", daemon=True).start()


def _configure_win32_apis() -> None:
    """Configure ctypes signatures for user32 and winmm on Windows if available."""
    if sys.platform != "win32" or not hasattr(ctypes, "windll"):
        return
    try:
        user32 = ctypes.windll.user32
        user32.GetAsyncKeyState.argtypes = [ctypes.c_int]
        user32.GetAsyncKeyState.restype = ctypes.c_short

        winmm = ctypes.windll.winmm
        winmm.joyGetNumDevs.argtypes = []
        winmm.joyGetNumDevs.restype = ctypes.c_uint
        winmm.joyGetPosEx.argtypes = [ctypes.c_uint, ctypes.POINTER(JOYINFOEX)]
        winmm.joyGetPosEx.restype = ctypes.c_uint
    except Exception:
        pass


_configure_win32_apis()


class HotkeyListener:
    """Background 100 Hz global hotkey and steering wheel button poller."""

    def __init__(
        self,
        config: HotkeyConfig,
        on_recenter: Callable[[], None],
        on_toggle_pause: Callable[[], None],
    ) -> None:
        self._callbacks: Dict[str, Callable[[], None]] = {
            "recenter": on_recenter,
            "pause": on_toggle_pause,
        }
        self._lock = threading.RLock()
        self._learn_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._learning = False

        self._bindings: Dict[str, Optional[ParsedBinding]] = {
            "recenter": None,
            "pause": None,
        }
        self._prev_down: Dict[str, bool] = {
            "recenter": False,
            "pause": False,
        }
        self._last_trigger_ts: Dict[str, float] = {
            "recenter": 0.0,
            "pause": 0.0,
        }

        self.apply_config(config)

    @staticmethod
    def _is_vk_pressed(vk: int) -> bool:
        windll = getattr(ctypes, "windll", None)
        if windll is None:
            return False
        try:
            state = windll.user32.GetAsyncKeyState(vk)
            return bool(int(state) & 0x8000)
        except Exception:
            return False

    @staticmethod
    def _get_joy_count() -> int:
        windll = getattr(ctypes, "windll", None)
        if windll is None:
            return 0
        try:
            return int(windll.winmm.joyGetNumDevs())
        except Exception:
            return 0

    @staticmethod
    def _read_joy_buttons(joy_id: int) -> Optional[int]:
        windll = getattr(ctypes, "windll", None)
        if windll is None:
            return None
        try:
            info = JOYINFOEX()
            info.dwSize = ctypes.sizeof(JOYINFOEX)
            info.dwFlags = _JOY_RETURNBUTTONS
            result = windll.winmm.joyGetPosEx(joy_id, ctypes.byref(info))
            if int(result) == _JOYERR_NOERROR:
                return int(info.dwButtons)
        except Exception:
            pass
        return None

    def _is_binding_pressed(
        self,
        parsed: Optional[ParsedBinding],
        joy_cache: Optional[Dict[int, Optional[int]]] = None,
    ) -> bool:
        if parsed is None:
            return False
        if parsed[0] == "KEY":
            return self._is_vk_pressed(parsed[1])

        _, joy_id, btn_idx = parsed
        if joy_cache is not None and joy_id in joy_cache:
            buttons = joy_cache[joy_id]
        else:
            buttons = self._read_joy_buttons(joy_id)
            if joy_cache is not None:
                joy_cache[joy_id] = buttons
        if buttons is None:
            return False
        return bool(buttons & (1 << btn_idx))

    def _sync_prev_state_locked(self) -> None:
        joy_cache: Dict[int, Optional[int]] = {}
        for action, parsed in self._bindings.items():
            self._prev_down[action] = self._is_binding_pressed(parsed, joy_cache)

    def apply_config(self, config: HotkeyConfig) -> None:
        """Apply updated hotkey bindings thread-safely."""
        new_bindings: Dict[str, Optional[ParsedBinding]] = {
            "recenter": _parse_binding(config.recenter_binding),
            "pause": _parse_binding(config.pause_binding),
        }
        joy_cache: Dict[int, Optional[int]] = {}
        with self._lock:
            for action, parsed in new_bindings.items():
                if parsed != self._bindings[action]:
                    self._bindings[action] = parsed
                    self._prev_down[action] = self._is_binding_pressed(parsed, joy_cache)

    def start(self) -> None:
        """Start the background daemon polling thread."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._sync_prev_state_locked()
            self._thread = threading.Thread(
                target=self._poll_loop,
                name="hotkey-listener",
                daemon=True,
            )
            self._thread.start()

    def stop(self) -> None:
        """Stop the background polling thread and wait briefly for exit."""
        self._stop_event.set()
        with self._lock:
            thread = self._thread
            self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def _poll_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                learning = self._learning
                bindings_snapshot = dict(self._bindings) if not learning else {}

            if not learning:
                joy_cache: Dict[int, Optional[int]] = {}
                pressed_states = {
                    action: self._is_binding_pressed(parsed, joy_cache)
                    for action, parsed in bindings_snapshot.items()
                }
                now = time.monotonic()
                to_invoke: list[Callable[[], None]] = []

                with self._lock:
                    if not self._learning:
                        for action, is_down in pressed_states.items():
                            # Verify binding wasn't swapped concurrently while polling.
                            if self._bindings.get(action) != bindings_snapshot.get(action):
                                continue
                            was_down = self._prev_down[action]
                            self._prev_down[action] = is_down
                            if (
                                is_down
                                and not was_down
                                and (now - self._last_trigger_ts[action]) >= _DEBOUNCE_S
                            ):
                                self._last_trigger_ts[action] = now
                                to_invoke.append(self._callbacks[action])

                for callback in to_invoke:
                    try:
                        callback()
                    except Exception:
                        logger.exception("Unhandled exception in hotkey callback")

            time.sleep(_POLL_INTERVAL_S)

    def learn_next_binding(self, timeout_s: float = 5.0) -> Optional[Dict[str, str]]:
        """Wait for the next keyboard or joystick rising edge and return its binding."""
        with self._learn_lock:
            with self._lock:
                self._learning = True
            try:
                baseline_keys = {vk: self._is_vk_pressed(vk) for vk in _LEARNABLE_VKS}
                joy_count = min(self._get_joy_count(), _MAX_JOY_IDS)
                baseline_joy: Dict[int, int] = {}
                for joy_id in range(joy_count):
                    buttons = self._read_joy_buttons(joy_id)
                    if buttons is not None:
                        baseline_joy[joy_id] = buttons

                deadline = time.monotonic() + max(0.0, float(timeout_s))
                while not self._stop_event.is_set():
                    for vk in _LEARNABLE_VKS:
                        down = self._is_vk_pressed(vk)
                        if down:
                            if not baseline_keys[vk]:
                                binding = f"KEY:{vk}"
                                return {
                                    "binding": binding,
                                    "label": format_binding_label(binding),
                                }
                        else:
                            baseline_keys[vk] = False

                    joy_count = min(self._get_joy_count(), _MAX_JOY_IDS)
                    for joy_id in range(joy_count):
                        buttons = self._read_joy_buttons(joy_id)
                        if buttons is None:
                            continue
                        prev_buttons = baseline_joy.get(joy_id, 0)
                        newly_pressed = buttons & ~prev_buttons
                        if newly_pressed:
                            btn_idx = (newly_pressed & -newly_pressed).bit_length() - 1
                            if 0 <= btn_idx < 32:
                                binding = f"JOY:{joy_id}:{btn_idx}"
                                return {
                                    "binding": binding,
                                    "label": format_binding_label(binding),
                                }
                        baseline_joy[joy_id] = prev_buttons & buttons

                    if time.monotonic() >= deadline:
                        return None

                    time.sleep(_POLL_INTERVAL_S)

                return None
            finally:
                with self._lock:
                    self._sync_prev_state_locked()
                    self._learning = False

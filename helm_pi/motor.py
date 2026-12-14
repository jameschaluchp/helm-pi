from abc import ABC, abstractmethod
from collections import deque
import glob
import os
import threading
import time
from typing import Optional

try:
    import serial
except ImportError:  # pragma: no cover - optional on hosts without pyserial
    serial = None


def diff_drive_mix(
    linear_mps: float,
    angular_rps: float,
    wheel_separation_m: float = 0.40,
    max_wheel_mps: float = 0.80,
) -> tuple[float, float]:
    left_v = linear_mps - (angular_rps * wheel_separation_m * 0.5)
    right_v = linear_mps + (angular_rps * wheel_separation_m * 0.5)
    scale = max(1.0, abs(left_v) / max_wheel_mps, abs(right_v) / max_wheel_mps)
    return (round(left_v / (max_wheel_mps * scale), 4), round(right_v / (max_wheel_mps * scale), 4))


def xor_checksum(prefix: str) -> str:
    chk = 0
    for ch in prefix.encode("ascii"):
        chk ^= ch
    return f"{chk:02X}"


def norm_to_pwm(norm: float) -> int:
    clamped = max(-1.0, min(1.0, float(norm)))
    return int(round(clamped * 255))


def encode_motor_cmd(left_norm: float, right_norm: float) -> tuple[bytes, int, int]:
    lp = norm_to_pwm(left_norm)
    rp = norm_to_pwm(right_norm)
    prefix = f"M {lp} {rp}"
    line = f"{prefix} {xor_checksum(prefix)}\n".encode("ascii")
    return line, lp, rp


def parse_uno_status(line: str) -> Optional[dict]:
    parts = line.strip().split()
    if len(parts) != 6 or parts[0] != "OK":
        return None
    try:
        return {
            "left_pwm": int(parts[1]),
            "right_pwm": int(parts[2]),
            "dir_l": parts[3],
            "dir_r": parts[4],
            "estop": parts[5] == "1",
        }
    except ValueError:
        return None


def format_motor_log_entry(entry: dict) -> str:
    t = entry.get("t", "")
    tx = entry.get("tx", "")
    rx = entry.get("rx", "")

    if rx.startswith("INFO "):
        return f"{t}  Connected  ({rx[5:]})"
    if rx in ("", "TIMEOUT", "(no reply)"):
        return f"{t}  No reply from Arduino"
    if rx.startswith("ERR"):
        return f"{t}  Error ({rx})"

    parsed = parse_uno_status(rx)
    if parsed is None:
        return f"{t}  {tx} -> {rx}"

    if parsed["estop"]:
        return f"{t}  E-STOP     Motors locked"

    lp = parsed["left_pwm"]
    rp = parsed["right_pwm"]
    dl = parsed["dir_l"]
    dr = parsed["dir_r"]
    lpct = round(abs(lp) * 100 / 255)
    rpct = round(abs(rp) * 100 / 255)

    def side(pct: int, d: str) -> str:
        if pct == 0 or d == "S":
            return "0%"
        return f"{pct}% {'Fwd' if d == 'F' else 'Rev'}"

    if lp == 0 and rp == 0:
        action = "Stopped"
    elif lp > 0 and rp > 0:
        if abs(lp - rp) <= 15:
            action = "Forward"
        elif lp < rp:
            action = "Fwd Left"
        else:
            action = "Fwd Right"
    elif lp < 0 and rp < 0:
        action = "Reverse"
    elif lp < rp:
        action = "Turn Left"
    else:
        action = "Turn Right"

    return f"{t}  {action:<10} L: {side(lpct, dl)} · R: {side(rpct, dr)}"


def find_arduino_port(configured: str) -> Optional[str]:
    if configured and configured.lower() != "auto":
        return configured if os.path.exists(configured) else None
    for pattern in ("/dev/serial/by-id/*Arduino*", "/dev/serial/by-id/*arduino*"):
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


class MotorDriver(ABC):
    @abstractmethod
    def set_wheels(self, left_norm: float, right_norm: float) -> None:
        pass

    @abstractmethod
    def stop_all(self) -> None:
        pass


class DryRunMotorDriver(MotorDriver):
    """Safe no-op driver used when no motor controller is connected."""

    def __init__(self):
        self.left = 0.0
        self.right = 0.0
        self.mode = "dry_run"
        self.port: Optional[str] = None
        self.left_pwm = 0
        self.right_pwm = 0
        self.dir_l = "S"
        self.dir_r = "S"
        self.estop = False

    def set_wheels(self, left_norm: float, right_norm: float) -> None:
        self.left = left_norm
        self.right = right_norm
        self.left_pwm = norm_to_pwm(left_norm)
        self.right_pwm = norm_to_pwm(right_norm)
        self.dir_l = "F" if self.left_pwm > 0 else ("R" if self.left_pwm < 0 else "S")
        self.dir_r = "F" if self.right_pwm > 0 else ("R" if self.right_pwm < 0 else "S")

    def stop_all(self) -> None:
        self.set_wheels(0.0, 0.0)


class ArduinoMotorDriver(MotorDriver):
    """USB-UART motor driver talking to helm-uno on Arduino Uno R3 (115200 baud)."""

    def __init__(self, port_spec: Optional[str] = None, baud: int = 115200) -> None:
        self._port_spec = port_spec if port_spec is not None else os.environ.get("HELM_MOTOR_PORT", "auto")
        self._baud = baud
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._target_left = 0.0
        self._target_right = 0.0
        self._active_port: Optional[str] = None
        self._connected = False
        self._echo_left_pwm = 0
        self._echo_right_pwm = 0
        self._echo_dir_l = "S"
        self._echo_dir_r = "S"
        self._echo_estop = False
        self._log: deque[dict] = deque(maxlen=60)
        self._last_logged_pair: Optional[tuple[str, str]] = None
        self._last_log_mono: float = 0.0

    @property
    def mode(self) -> str:
        with self._lock:
            return "arduino" if self._connected else "dry_run"

    @property
    def port(self) -> Optional[str]:
        with self._lock:
            return self._active_port

    @property
    def left(self) -> float:
        with self._lock:
            return self._target_left

    @property
    def right(self) -> float:
        with self._lock:
            return self._target_right

    @property
    def left_pwm(self) -> int:
        with self._lock:
            return self._echo_left_pwm if self._connected else norm_to_pwm(self._target_left)

    @property
    def right_pwm(self) -> int:
        with self._lock:
            return self._echo_right_pwm if self._connected else norm_to_pwm(self._target_right)

    @property
    def dir_l(self) -> str:
        with self._lock:
            if self._connected:
                return self._echo_dir_l
            p = norm_to_pwm(self._target_left)
            return "F" if p > 0 else ("R" if p < 0 else "S")

    @property
    def dir_r(self) -> str:
        with self._lock:
            if self._connected:
                return self._echo_dir_r
            p = norm_to_pwm(self._target_right)
            return "F" if p > 0 else ("R" if p < 0 else "S")

    @property
    def estop(self) -> bool:
        with self._lock:
            return self._echo_estop if self._connected else False

    def recent_logs(self, limit: int = 20) -> list[dict]:
        with self._lock:
            items = list(self._log)
        return items[-max(1, limit):]

    def _record_log(self, tx: str, rx: str, force: bool = False) -> None:
        now_m = time.monotonic()
        pair = (tx, rx)
        # Log every state change immediately; keep heartbeats quiet unless moving or >2s elapsed.
        moving = not tx.startswith("S")
        if not force and pair == self._last_logged_pair and (not moving or (now_m - self._last_log_mono) < 0.5):
            if (now_m - self._last_log_mono) < 3.0:
                return
        self._last_logged_pair = pair
        self._last_log_mono = now_m
        entry = {
            "ts_ms": int(time.time() * 1000),
            "t": time.strftime("%H:%M:%S"),
            "tx": tx,
            "rx": rx,
        }
        with self._lock:
            self._log.append(entry)

    def start(self) -> None:
        if serial is None:
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._io_loop, name="helm-uno-serial", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None

    def set_wheels(self, left_norm: float, right_norm: float) -> None:
        with self._lock:
            self._target_left = max(-1.0, min(1.0, float(left_norm)))
            self._target_right = max(-1.0, min(1.0, float(right_norm)))

    def stop_all(self) -> None:
        self.set_wheels(0.0, 0.0)

    def _io_loop(self) -> None:
        while not self._stop_event.is_set():
            port = find_arduino_port(self._port_spec)
            if not port:
                with self._lock:
                    self._connected = False
                    self._active_port = None
                self._stop_event.wait(3.0)
                continue
            try:
                with serial.Serial(port, self._baud, timeout=0.05) as ser:
                    # Wait for Uno auto-reset after USB serial open.
                    self._stop_event.wait(2.0)
                    if self._stop_event.is_set():
                        break
                    ser.reset_input_buffer()
                    ser.write(b"V\n")
                    ser.flush()
                    info_rx = ser.readline().decode("ascii", errors="ignore").strip()
                    if info_rx:
                        self._record_log("V", info_rx, force=True)
                    ser.write(b"S\n")
                    ser.flush()
                    init_rx = ser.readline().decode("ascii", errors="ignore").strip()
                    self._record_log("S", init_rx or "(no reply)", force=True)
                    with self._lock:
                        self._active_port = port
                        self._connected = True
                    while not self._stop_event.is_set():
                        with self._lock:
                            tl = self._target_left
                            tr = self._target_right
                        if tl == 0.0 and tr == 0.0:
                            payload = b"S\n"
                        else:
                            payload, _, _ = encode_motor_cmd(tl, tr)
                        tx_text = payload.decode("ascii").strip()
                        ser.write(payload)
                        ser.flush()
                        raw = ser.readline()
                        rx_text = raw.decode("ascii", errors="ignore").strip() if raw else ""
                        if rx_text:
                            parsed = parse_uno_status(rx_text)
                            if parsed is not None:
                                with self._lock:
                                    self._echo_left_pwm = parsed["left_pwm"]
                                    self._echo_right_pwm = parsed["right_pwm"]
                                    self._echo_dir_l = parsed["dir_l"]
                                    self._echo_dir_r = parsed["dir_r"]
                                    self._echo_estop = parsed["estop"]
                        self._record_log(tx_text, rx_text or "TIMEOUT")
                        self._stop_event.wait(0.05)
                    try:
                        ser.write(b"S\n")
                        ser.flush()
                    except Exception:
                        pass
            except Exception:
                pass
            finally:
                with self._lock:
                    self._connected = False
                    self._active_port = None
                    self._echo_left_pwm = 0
                    self._echo_right_pwm = 0
                    self._echo_dir_l = "S"
                    self._echo_dir_r = "S"
                    self._echo_estop = False
            self._stop_event.wait(2.0)

import asyncio
import base64
import glob
import os
import threading
import time
from dataclasses import dataclass
from typing import Optional

try:
    import serial
except ImportError:  # pragma: no cover - optional on dev hosts without pyserial
    serial = None


FIX_LABELS = {
    0: "No fix",
    1: "GPS",
    2: "DGPS",
    4: "RTK Fixed",
    5: "RTK Float",
}

KNOTS_TO_MPS = 0.514444


@dataclass(frozen=True)
class NtripConfig:
    host: str = ""
    port: int = 2101
    mountpoint: str = ""
    user: str = ""
    password: str = ""

    @property
    def enabled(self) -> bool:
        return bool(self.host.strip() and self.mountpoint.strip() and self.port > 0)

    @classmethod
    def from_env(cls) -> "NtripConfig":
        raw_port = os.environ.get("HELM_NTRIP_PORT", "2101").strip()
        try:
            port = int(raw_port) if raw_port else 2101
        except ValueError:
            port = 2101
        return cls(
            host=os.environ.get("HELM_NTRIP_HOST", "").strip(),
            port=port,
            mountpoint=os.environ.get("HELM_NTRIP_MOUNT", "").strip().lstrip("/"),
            user=os.environ.get("HELM_NTRIP_USER", "").strip(),
            password=os.environ.get("HELM_NTRIP_PASS", "").strip(),
        )


def build_ntrip_request(cfg: NtripConfig) -> bytes:
    mount = cfg.mountpoint.lstrip("/")
    lines = [
        f"GET /{mount} HTTP/1.0",
        f"Host: {cfg.host}:{cfg.port}",
        "User-Agent: NTRIP HelmPi/1.0",
        "Accept: */*",
        "Connection: close",
    ]
    if cfg.user:
        creds = base64.b64encode(f"{cfg.user}:{cfg.password}".encode("utf-8")).decode("ascii")
        lines.append(f"Authorization: Basic {creds}")
    return ("\r\n".join(lines) + "\r\n\r\n").encode("ascii")


def verify_nmea_checksum(sentence: str) -> bool:
    line = sentence.strip()
    if not line.startswith("$") or "*" not in line:
        return False
    body, _, expected = line[1:].partition("*")
    if len(expected) < 2:
        return False
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(expected[:2], 16)
    except ValueError:
        return False


def parse_nmea_coord(raw: str, hemi: str) -> Optional[float]:
    if not raw or not hemi or "." not in raw:
        return None
    dot = raw.index(".")
    deg_len = dot - 2
    if deg_len < 1:
        return None
    try:
        degrees = float(raw[:deg_len])
        minutes = float(raw[deg_len:])
    except ValueError:
        return None
    val = degrees + minutes / 60.0
    if hemi in ("S", "W"):
        val = -val
    elif hemi not in ("N", "E"):
        return None
    return round(val, 8)


def parse_gga(sentence: str) -> Optional[dict]:
    if not verify_nmea_checksum(sentence):
        return None
    body = sentence.strip()[1:].split("*", 1)[0]
    parts = body.split(",")
    if len(parts) < 10 or not parts[0].endswith("GGA"):
        return None
    try:
        quality = int(parts[6]) if parts[6] else 0
    except ValueError:
        quality = 0
    try:
        sats = int(parts[7]) if parts[7] else 0
    except ValueError:
        sats = 0
    try:
        hdop = float(parts[8]) if parts[8] else None
    except ValueError:
        hdop = None
    try:
        alt_m = float(parts[9]) if parts[9] else None
    except ValueError:
        alt_m = None

    lat = parse_nmea_coord(parts[2], parts[3]) if quality > 0 else None
    lon = parse_nmea_coord(parts[4], parts[5]) if quality > 0 else None
    return {
        "fix_quality": quality,
        "rtk_label": FIX_LABELS.get(quality, "GPS" if quality > 0 else "No fix"),
        "satellites": sats,
        "hdop": hdop,
        "alt_m": alt_m,
        "lat": lat,
        "lon": lon,
    }


def parse_rmc(sentence: str) -> Optional[dict]:
    if not verify_nmea_checksum(sentence):
        return None
    body = sentence.strip()[1:].split("*", 1)[0]
    parts = body.split(",")
    if len(parts) < 9 or not parts[0].endswith("RMC"):
        return None
    if parts[2] != "A":
        return None
    try:
        speed_mps = round(float(parts[7]) * KNOTS_TO_MPS, 2) if parts[7] else 0.0
    except ValueError:
        speed_mps = 0.0
    try:
        heading_deg = round(float(parts[8]), 1) if parts[8] else None
    except ValueError:
        heading_deg = None
    return {
        "speed_mps": speed_mps,
        "heading_deg": heading_deg,
    }


def parse_gsv(sentence: str) -> Optional[tuple[str, int]]:
    if not verify_nmea_checksum(sentence):
        return None
    body = sentence.strip()[1:].split("*", 1)[0]
    parts = body.split(",")
    if len(parts) < 4 or not parts[0].endswith("GSV"):
        return None
    talker = parts[0][:2]
    try:
        in_view = int(parts[3]) if parts[3] else 0
    except ValueError:
        return None
    return talker, max(0, in_view)


def find_gnss_port(configured: str) -> Optional[str]:
    if configured and configured.lower() != "auto":
        return configured if os.path.exists(configured) else None
    # Match u-blox USB serial IDs only so GNSS never claims an Arduino Uno on /dev/ttyACM0.
    for pattern in ("/dev/serial/by-id/*u-blox*", "/dev/serial/by-id/*ublox*"):
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


class GnssService:
    def __init__(
        self,
        port_spec: Optional[str] = None,
        baud: Optional[int] = None,
        ntrip: Optional[NtripConfig] = None,
        stale_s: float = 5.0,
    ) -> None:
        self._port_spec = port_spec if port_spec is not None else os.environ.get("HELM_GNSS_PORT", "auto")
        self._baud = baud if baud is not None else int(os.environ.get("HELM_GNSS_BAUD", "115200"))
        self._ntrip = ntrip if ntrip is not None else NtripConfig.from_env()
        self._stale_s = stale_s

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._ntrip_task: Optional[asyncio.Task] = None
        self._serial_handle = None

        self._active_port: Optional[str] = None
        self._last_source: Optional[str] = None
        self._last_gga_line: Optional[str] = None
        self._gsv_counts: dict[str, tuple[int, float]] = {}
        self._ntrip_state: str = "configured" if self._ntrip.enabled else "disabled"
        self._fix: dict = {
            "lat": None,
            "lon": None,
            "alt_m": None,
            "speed_mps": 0.0,
            "heading_deg": None,
            "fix_quality": 0,
            "rtk_label": "No fix",
            "satellites": 0,
            "hdop": None,
            "updated_mono": 0.0,
            "timestamp_ms": 0,
        }

    def start(self, loop: asyncio.AbstractEventLoop) -> None:
        self._stop_event.clear()
        if serial is not None:
            self._thread = threading.Thread(target=self._serial_loop, name="helm-gnss-serial", daemon=True)
            self._thread.start()
        if self._ntrip.enabled:
            self._ntrip_task = loop.create_task(self._ntrip_loop())

    async def stop(self) -> None:
        self._stop_event.set()
        if self._ntrip_task:
            self._ntrip_task.cancel()
            try:
                await self._ntrip_task
            except asyncio.CancelledError:
                pass
            self._ntrip_task = None
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None

    def ingest_nmea(
        self,
        sentence: str,
        now_mono: Optional[float] = None,
        now_ms: Optional[int] = None,
        source: str = "serial",
    ) -> None:
        mono = time.monotonic() if now_mono is None else now_mono
        ms = int(time.time() * 1000) if now_ms is None else now_ms
        gga = parse_gga(sentence)
        if gga is not None:
            with self._lock:
                self._fix.update(gga)
                self._fix["updated_mono"] = mono
                self._fix["timestamp_ms"] = ms
                self._last_gga_line = sentence.strip()
                self._last_source = source
            return
        rmc = parse_rmc(sentence)
        if rmc is not None:
            with self._lock:
                self._fix.update(rmc)
                self._fix["updated_mono"] = mono
                self._fix["timestamp_ms"] = ms
                self._last_source = source
            return
        gsv = parse_gsv(sentence)
        if gsv is not None:
            talker, count = gsv
            with self._lock:
                self._gsv_counts[talker] = (count, mono)
                self._fix["updated_mono"] = mono
                self._last_source = source

    def snapshot(self, now_mono: Optional[float] = None) -> dict:
        mono = time.monotonic() if now_mono is None else now_mono
        with self._lock:
            fix = dict(self._fix)
            port = self._active_port
            source = self._last_source
            ntrip_state = self._ntrip_state
            sats_in_view = sum(
                cnt for cnt, ts in self._gsv_counts.values() if (mono - ts) <= self._stale_s * 2
            )

        updated = fix["updated_mono"]
        age_s = (mono - updated) if updated > 0 else float("inf")
        fresh = age_s <= self._stale_s
        has_coords = fix["lat"] is not None and fix["lon"] is not None and fix["fix_quality"] > 0

        if fresh and has_coords:
            status = "fix"
            label = fix["rtk_label"]
        elif fresh:
            status = "no_fix"
            label = "Searching"
        elif port is None:
            status = "disconnected"
            label = "No GNSS"
        else:
            status = "no_fix"
            label = "No fix"

        return {
            "status": status,
            "lat": fix["lat"] if (fresh and has_coords) else None,
            "lon": fix["lon"] if (fresh and has_coords) else None,
            "alt_m": fix["alt_m"] if (fresh and has_coords) else None,
            "speed_mps": fix["speed_mps"] if (fresh and has_coords) else 0.0,
            "heading_deg": fix["heading_deg"] if (fresh and has_coords) else None,
            "fix_quality": fix["fix_quality"] if fresh else 0,
            "rtk_label": label,
            "satellites": fix["satellites"] if fresh else 0,
            "sats_in_view": sats_in_view if fresh else 0,
            "hdop": fix["hdop"] if fresh else None,
            "age_ms": int(age_s * 1000) if updated > 0 else None,
            "timestamp_ms": fix["timestamp_ms"] if fresh else None,
            "port": port or (source if fresh else None),
            "ntrip": ntrip_state,
        }

    def _write_rtcm(self, chunk: bytes) -> None:
        with self._lock:
            handle = self._serial_handle
        if handle is not None and chunk:
            try:
                handle.write(chunk)
            except Exception:
                pass

    def _serial_loop(self) -> None:
        while not self._stop_event.is_set():
            port = find_gnss_port(self._port_spec)
            if not port:
                with self._lock:
                    self._active_port = None
                self._stop_event.wait(5.0)
                continue
            try:
                with serial.Serial(port, self._baud, timeout=1.0) as ser:
                    with self._lock:
                        self._active_port = port
                        self._serial_handle = ser
                    while not self._stop_event.is_set():
                        raw = ser.readline()
                        if not raw:
                            continue
                        line = raw.decode("ascii", errors="ignore").strip()
                        if line.startswith("$"):
                            self.ingest_nmea(line)
            except Exception:
                pass
            finally:
                with self._lock:
                    self._serial_handle = None
                    self._active_port = None
            self._stop_event.wait(3.0)

    async def _ntrip_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                serial_ready = self._serial_handle is not None
            if not serial_ready:
                with self._lock:
                    self._ntrip_state = "waiting_gnss"
                await asyncio.sleep(3.0)
                continue
            writer = None
            try:
                with self._lock:
                    self._ntrip_state = "connecting"
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection(self._ntrip.host, self._ntrip.port),
                    timeout=8.0,
                )
                writer.write(build_ntrip_request(self._ntrip))
                await writer.drain()
                header = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=8.0)
                first_line = header.split(b"\r\n", 1)[0].decode("ascii", errors="ignore")
                if "200" not in first_line:
                    with self._lock:
                        self._ntrip_state = "rejected"
                    await asyncio.sleep(10.0)
                    continue

                with self._lock:
                    self._ntrip_state = "streaming"
                last_gga_sent = 0.0
                while not self._stop_event.is_set():
                    now = time.monotonic()
                    if now - last_gga_sent >= 10.0:
                        with self._lock:
                            gga = self._last_gga_line
                        if gga:
                            writer.write((gga + "\r\n").encode("ascii"))
                            await writer.drain()
                            last_gga_sent = now
                    chunk = await asyncio.wait_for(reader.read(1024), timeout=15.0)
                    if not chunk:
                        break
                    self._write_rtcm(chunk)
            except asyncio.CancelledError:
                raise
            except Exception:
                with self._lock:
                    self._ntrip_state = "retrying"
            finally:
                if writer is not None:
                    writer.close()
                    try:
                        await writer.wait_closed()
                    except Exception:
                        pass
            await asyncio.sleep(5.0)

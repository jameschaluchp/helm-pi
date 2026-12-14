import asyncio
import hmac
import json
import os
import ssl
import time
from pathlib import Path

from aiohttp import WSMsgType, web

from helm_pi.gnss import GnssService
from helm_pi.motor import ArduinoMotorDriver, MotorDriver, diff_drive_mix, format_motor_log_entry
from helm_pi.safety import SafetyConfig, SafetyGate


def read_pi_temperature_c() -> float | None:
    thermal = Path("/sys/class/thermal/thermal_zone0/temp")
    if not thermal.exists():
        return None
    try:
        return round(int(thermal.read_text().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


def read_pi_memory_mb() -> tuple[int | None, int | None]:
    meminfo = Path("/proc/meminfo")
    if not meminfo.exists():
        return None, None
    try:
        vals: dict[str, int] = {}
        for line in meminfo.read_text().splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0].rstrip(":") in ("MemTotal", "MemAvailable"):
                vals[parts[0].rstrip(":")] = int(parts[1])
        total_kb = vals.get("MemTotal")
        avail_kb = vals.get("MemAvailable")
        if total_kb and avail_kb is not None:
            return (total_kb - avail_kb) // 1024, total_kb // 1024
    except (OSError, ValueError):
        pass
    return None, None


class CpuSampler:
    def __init__(self):
        self._prev: tuple[int, int] | None = None
        self.percent: float | None = None

    def sample(self) -> float | None:
        stat = Path("/proc/stat")
        if not stat.exists():
            return None
        try:
            fields = [int(x) for x in stat.read_text().splitlines()[0].split()[1:8]]
            idle = fields[3] + fields[4]
            total = sum(fields)
            if self._prev is not None:
                dt = total - self._prev[0]
                di = idle - self._prev[1]
                if dt > 0:
                    self.percent = round(100.0 * (dt - di) / dt, 1)
            self._prev = (total, idle)
        except (OSError, ValueError, IndexError):
            pass
        return self.percent


def check_auth(request: web.Request, expected_token: str) -> bool:
    if not expected_token:
        return False
    provided = request.headers.get("Authorization", "")
    expected = f"Bearer {expected_token}"
    return hmac.compare_digest(provided.encode(), expected.encode())


def create_app(
    expected_token: str,
    gate: SafetyGate | None = None,
    gnss: GnssService | None = None,
    motor_driver: MotorDriver | None = None,
) -> web.Application:
    cors_origin = os.environ.get("HELM_CORS_ORIGIN", "").strip()

    @web.middleware
    async def cors_middleware(request: web.Request, handler):
        if cors_origin and request.method == "OPTIONS":
            return web.Response(
                status=204,
                headers={
                    "Access-Control-Allow-Origin": cors_origin,
                    "Access-Control-Allow-Headers": "Authorization, Content-Type",
                    "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
                },
            )
        resp = await handler(request)
        if cors_origin:
            resp.headers["Access-Control-Allow-Origin"] = cors_origin
        return resp

    app = web.Application(middlewares=[cors_middleware])
    safety = gate or SafetyGate(SafetyConfig())
    motor = motor_driver or ArduinoMotorDriver()
    gnss_svc = gnss or GnssService()
    cpu_sampler = CpuSampler()
    app["safety"] = safety
    app["motor"] = motor
    app["gnss"] = gnss_svc

    async def watchdog_loop(app_ref: web.Application) -> None:
        tick = 0
        try:
            while True:
                if getattr(motor, "estop", False):
                    safety.set_physical_estop(True)
                else:
                    safety.set_physical_estop(False)
                lin, ang, _ = safety.evaluate(time.monotonic())
                if lin == 0.0 and ang == 0.0:
                    motor.stop_all()
                else:
                    left, right = diff_drive_mix(lin, ang)
                    motor.set_wheels(left, right)
                tick = (tick + 1) % 20
                if tick == 0:
                    cpu_sampler.sample()
                await asyncio.sleep(0.05)
        except asyncio.CancelledError:
            motor.stop_all()

    async def on_startup(app_ref: web.Application) -> None:
        if hasattr(motor, "start"):
            motor.start()
        app_ref["watchdog_task"] = asyncio.create_task(watchdog_loop(app_ref))
        gnss_svc.start(asyncio.get_running_loop())

    async def on_cleanup(app_ref: web.Application) -> None:
        task = app_ref.get("watchdog_task")
        if task:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        await gnss_svc.stop()
        motor.stop_all()
        if hasattr(motor, "close"):
            motor.close()

    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)

    def current_status() -> dict:
        _, _, state = safety.evaluate(time.monotonic())
        mem_used_mb, mem_total_mb = read_pi_memory_mb()
        gnss_snap = gnss_svc.snapshot()
        state.update({
            "timestamp_ms": int(time.time() * 1000),
            "temperature_c": read_pi_temperature_c(),
            "cpu_pct": cpu_sampler.percent,
            "mem_used_mb": mem_used_mb,
            "mem_total_mb": mem_total_mb,
            "motor_mode": getattr(motor, "mode", "dry_run"),
            "left_norm": motor.left,
            "right_norm": motor.right,
            "motor_left_pwm": getattr(motor, "left_pwm", 0),
            "motor_right_pwm": getattr(motor, "right_pwm", 0),
            "motor_dir_l": getattr(motor, "dir_l", "S"),
            "motor_dir_r": getattr(motor, "dir_r", "S"),
            "motor_log": [
                format_motor_log_entry(e)
                for e in (motor.recent_logs(6) if hasattr(motor, "recent_logs") else [])
            ],
            "gnss_status": gnss_snap["status"],
            "gnss_label": gnss_snap["rtk_label"],
            "gnss_satellites": gnss_snap["satellites"],
            "gnss_sats_in_view": gnss_snap["sats_in_view"],
            "gnss_port": gnss_snap["port"],
            "ntrip": gnss_snap["ntrip"],
        })
        return state

    async def handle_info(request: web.Request) -> web.Response:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        cfg = safety.config
        return web.json_response(
            {
                "service": "helm-pi",
                "protocol_version": "1.0",
                "auth": "Bearer token (API/WSS) · Basic viewer:<token> (WHEP)",
                "endpoints": {
                    "info": "GET /api/info",
                    "status": "GET /api/status",
                    "location": "GET /api/location",
                    "location_ingest": "POST /api/location/nmea",
                    "motor_log": "GET /api/motor/log",
                    "teleop_ws": "WSS /api/teleop",
                    "teleop_http": "POST /api/teleop/cmd",
                },
                "video": {
                    "protocol": "WHEP (WebRTC)",
                    "port": 8889,
                    "paths": ["/front/whep", "/rear/whep"],
                },
                "safety": {
                    "max_linear_mps": cfg.max_linear_mps,
                    "max_angular_rps": cfg.max_angular_rps,
                    "deadman_timeout_ms": int(cfg.deadman_timeout_s * 1000),
                },
                "motor": {
                    "mode": getattr(motor, "mode", "dry_run"),
                    "protocol": "helm-uno-ascii-1.0",
                },
            },
            headers={"Cache-Control": "no-store"},
        )

    async def handle_motor_log(request: web.Request) -> web.Response:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        entries = motor.recent_logs(60) if hasattr(motor, "recent_logs") else []
        return web.json_response(
            {"motor_mode": getattr(motor, "mode", "dry_run"), "entries": entries},
            headers={"Cache-Control": "no-store"},
        )

    async def handle_teleop_cmd(request: web.Request) -> web.Response:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        try:
            data = await request.json()
        except Exception:
            return web.json_response({"error": "invalid_json"}, status=400)
        if data.get("stop"):
            safety.stop_now()
        else:
            safety.receive_cmd(
                linear_mps=float(data.get("linear_mps", 0.0)),
                angular_rps=float(data.get("angular_rps", 0.0)),
                hold=bool(data.get("hold", False)),
                brake=bool(data.get("brake", False)),
                now_s=time.monotonic(),
            )
        return web.json_response(current_status(), headers={"Cache-Control": "no-store"})

    async def handle_status(request: web.Request) -> web.Response:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        return web.json_response(current_status(), headers={"Cache-Control": "no-store"})

    async def handle_location(request: web.Request) -> web.Response:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        snap = gnss_svc.snapshot()
        code = 200 if snap["status"] == "fix" else 503
        return web.json_response(snap, status=code, headers={"Cache-Control": "no-store"})

    async def handle_location_nmea(request: web.Request) -> web.Response:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        body = await request.text()
        accepted = 0
        for raw in body.splitlines():
            line = raw.strip()
            if line.startswith("$"):
                gnss_svc.ingest_nmea(line, source="bridge")
                accepted += 1
        return web.json_response({"accepted": accepted, "gnss": gnss_svc.snapshot()}, headers={"Cache-Control": "no-store"})

    async def handle_teleop(request: web.Request) -> web.StreamResponse:
        if not check_auth(request, expected_token):
            return web.json_response({"error": "unauthorized"}, status=401)
        ws = web.WebSocketResponse(heartbeat=5.0)
        await ws.prepare(request)

        async def broadcaster():
            while not ws.closed:
                await ws.send_json(dict(current_status(), type="state"))
                await asyncio.sleep(0.10)

        task = asyncio.create_task(broadcaster())
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    data = json.loads(msg.data)
                except json.JSONDecodeError:
                    continue
                kind = data.get("type")
                if kind == "ping":
                    await ws.send_json({"type": "pong", "ts_ms": data.get("ts_ms")})
                elif kind == "stop":
                    safety.stop_now()
                elif kind == "cmd":
                    safety.receive_cmd(
                        linear_mps=float(data.get("linear_mps", 0.0)),
                        angular_rps=float(data.get("angular_rps", 0.0)),
                        hold=bool(data.get("hold", False)),
                        brake=bool(data.get("brake", False)),
                        now_s=time.monotonic(),
                    )
        finally:
            task.cancel()
            safety.stop_now()
            motor.stop_all()
        return ws

    app.router.add_get("/api/info", handle_info)
    app.router.add_get("/api/status", handle_status)
    app.router.add_get("/api/location", handle_location)
    app.router.add_post("/api/location/nmea", handle_location_nmea)
    app.router.add_get("/api/motor/log", handle_motor_log)
    app.router.add_post("/api/teleop/cmd", handle_teleop_cmd)
    app.router.add_get("/api/teleop", handle_teleop)
    return app


def main() -> None:
    host = os.environ.get("HELM_BIND_HOST", "0.0.0.0")
    port = int(os.environ.get("HELM_PORT", "8891"))
    token_file = Path(os.environ.get("HELM_TOKEN_FILE", "/etc/helm/viewer-token"))
    cert_file = Path(os.environ.get("HELM_TLS_CERT", "/etc/helm/server.crt"))
    key_file = Path(os.environ.get("HELM_TLS_KEY", "/etc/helm/server.key"))

    token = token_file.read_text().strip()
    ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ssl_ctx.load_cert_chain(cert_file, key_file)

    app = create_app(token)
    web.run_app(app, host=host, port=port, ssl_context=ssl_ctx)


if __name__ == "__main__":
    main()

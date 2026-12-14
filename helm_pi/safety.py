from dataclasses import dataclass


@dataclass(frozen=True)
class SafetyConfig:
    max_linear_mps: float = 0.8
    max_angular_rps: float = 1.2
    deadman_timeout_s: float = 0.30


class SafetyGate:
    """Dead-man watchdog, velocity clamping, and physical E-Stop gate."""

    def __init__(self, config: SafetyConfig | None = None):
        self.config = config or SafetyConfig()
        self.physical_estop: bool = False
        self.last_cmd_time: float | None = None
        self.raw_linear: float = 0.0
        self.raw_angular: float = 0.0
        self.hold: bool = False
        self.brake: bool = False
        self.fault: str = "none"

    def set_physical_estop(self, engaged: bool) -> None:
        self.physical_estop = bool(engaged)
        if self.physical_estop:
            self.stop_now("physical_estop")
        elif self.fault == "physical_estop":
            self.fault = "none"

    def stop_now(self, reason: str = "none") -> None:
        self.hold = False
        self.raw_linear = 0.0
        self.raw_angular = 0.0
        self.fault = reason

    def receive_cmd(self, linear_mps: float, angular_rps: float, hold: bool, brake: bool, now_s: float) -> None:
        self.last_cmd_time = now_s
        self.raw_linear = float(linear_mps)
        self.raw_angular = float(angular_rps)
        self.hold = bool(hold)
        self.brake = bool(brake)

    def evaluate(self, now_s: float) -> tuple[float, float, dict]:
        watchdog_ok = (
            self.last_cmd_time is not None
            and (now_s - self.last_cmd_time) <= self.config.deadman_timeout_s
        )
        can_move = not self.physical_estop and watchdog_ok and self.hold and not self.brake
        if not can_move:
            out_lin, out_ang = 0.0, 0.0
            if not self.physical_estop and not watchdog_ok and self.last_cmd_time is not None:
                self.fault = "watchdog_timeout"
            elif not self.physical_estop and self.fault == "watchdog_timeout" and watchdog_ok:
                self.fault = "none"
        else:
            self.fault = "none"
            out_lin = max(-self.config.max_linear_mps, min(self.config.max_linear_mps, self.raw_linear))
            out_ang = max(-self.config.max_angular_rps, min(self.config.max_angular_rps, self.raw_angular))

        return out_lin, out_ang, {
            "physical_estop": self.physical_estop,
            "watchdog_ok": watchdog_ok,
            "linear_mps": round(out_lin, 4),
            "angular_rps": round(out_ang, 4),
            "fault": self.fault,
        }

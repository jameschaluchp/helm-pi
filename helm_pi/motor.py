from abc import ABC, abstractmethod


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


class MotorDriver(ABC):
    @abstractmethod
    def set_wheels(self, left_norm: float, right_norm: float) -> None:
        pass

    @abstractmethod
    def stop_all(self) -> None:
        pass


class DryRunMotorDriver(MotorDriver):
    """Safe no-op driver used until power hardware and physical E-Stop are connected."""

    def __init__(self):
        self.left = 0.0
        self.right = 0.0

    def set_wheels(self, left_norm: float, right_norm: float) -> None:
        self.left = left_norm
        self.right = right_norm

    def stop_all(self) -> None:
        self.left = 0.0
        self.right = 0.0

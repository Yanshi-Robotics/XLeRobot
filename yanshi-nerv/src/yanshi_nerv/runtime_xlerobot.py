"""XLeRobot S0 hardware safety runtime: DDSM115 kinematics, P7 clamps, ST-3215 guard, <1ms E-STOP."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Mapping

from yanshi_nerv.config import YanshiNervConfig


@dataclass(frozen=True)
class EstopReceipt:
    """Atomic E-STOP execution telemetry returned immediately on trigger."""

    triggered: bool
    reason: str
    latency_ms: float
    timestamp_monotonic_ns: int
    wheel_currents_a: tuple[float, float]
    servo_torque_targets_nm: tuple[float, ...]


@dataclass(frozen=True)
class BaseCommandResult:
    """Clamped DDSM115 differential-drive actuation output."""

    linear_mps: float
    angular_radps: float
    left_wheel_radps: float
    right_wheel_radps: float
    left_wheel_rpm: float
    right_wheel_rpm: float
    left_current_a: float
    right_current_a: float
    accel_clamped: bool
    current_clamped: bool
    estop_active: bool


@dataclass(frozen=True)
class ServoHealthStatus:
    """Per-servo ST-3215-C018 load and thermal state."""

    servo_id: int
    torque_nm: float
    torque_target_nm: float
    temperature_c: float
    overload_accumulated_s: float
    tripped: bool


class XLeRobotRuntimeS0:
    """Low-level S0 safety kernel for S3 XLeRobot (100% zero-ROS, zero-LiDAR).

    Responsibilities:
    1. Differential-drive DDSM115 kinematics (`wheel_track=0.31272 m`, `wheel_radius=0.05035 m`)
       with Newsmy P7 soft linear acceleration (`0.8 m/s^2`) and current clamping (`2.5 A`).
    2. 14-servo ST-3215-C018 sustained overload guard (`2.0 s` > `80%` of `2.94 N*m` = `2.352 N*m`).
    3. Sub-millisecond atomic `trigger_estop()` latch zeroing all wheel and servo torque targets,
       requiring explicit `reset_estop(operator_confirmed=True)` to re-arm.
    """

    def __init__(
        self,
        config: YanshiNervConfig | None = None,
        *,
        on_estop: Callable[[EstopReceipt], None] | None = None,
    ) -> None:
        self.config = config or YanshiNervConfig()
        self._lock = threading.RLock()
        self._estop_event = threading.Event()
        self._estop_reason: str | None = None
        self._last_estop_receipt: EstopReceipt | None = None
        self._on_estop = on_estop

        # Base DDSM115 runtime state
        self._current_linear_mps: float = 0.0
        self._current_angular_radps: float = 0.0
        self._left_wheel_radps: float = 0.0
        self._right_wheel_radps: float = 0.0
        self._left_current_a: float = 0.0
        self._right_current_a: float = 0.0

        # 14x ST-3215-C018 servo telemetry and target arrays (1-indexed IDs 1..14)
        n = self.config.servo_overload.servo_count
        self._servo_count = n
        self._servo_torque_nm: list[float] = [0.0] * n
        self._servo_torque_targets_nm: list[float] = [0.0] * n
        self._servo_temperature_c: list[float] = [25.0] * n
        self._servo_overload_s: list[float] = [0.0] * n
        self._servo_tripped: list[bool] = [False] * n

        # Motion call counter for safety auditing
        self._base_command_count: int = 0
        self._servo_command_count: int = 0

    @property
    def is_estop_active(self) -> bool:
        return self._estop_event.is_set()

    @property
    def estop_reason(self) -> str | None:
        with self._lock:
            return self._estop_reason

    @property
    def last_estop_receipt(self) -> EstopReceipt | None:
        with self._lock:
            return self._last_estop_receipt

    @property
    def tripped_servos(self) -> tuple[int, ...]:
        with self._lock:
            return tuple(i + 1 for i, tripped in enumerate(self._servo_tripped) if tripped)

    @property
    def wheel_currents_a(self) -> tuple[float, float]:
        with self._lock:
            return (self._left_current_a, self._right_current_a)

    @property
    def wheel_velocities_radps(self) -> tuple[float, float]:
        with self._lock:
            return (self._left_wheel_radps, self._right_wheel_radps)

    @property
    def servo_torque_targets_nm(self) -> tuple[float, ...]:
        with self._lock:
            return tuple(self._servo_torque_targets_nm)

    @property
    def base_command_count(self) -> int:
        with self._lock:
            return self._base_command_count

    @property
    def servo_command_count(self) -> int:
        with self._lock:
            return self._servo_command_count

    def trigger_estop(self, reason: str = "manual_estop") -> EstopReceipt:
        """Atomically latch E-STOP and zero all wheel & servo torque targets in < 1 ms."""
        t0_ns = time.perf_counter_ns()
        with self._lock:
            self._estop_event.set()
            self._estop_reason = reason
            self._current_linear_mps = 0.0
            self._current_angular_radps = 0.0
            self._left_wheel_radps = 0.0
            self._right_wheel_radps = 0.0
            self._left_current_a = 0.0
            self._right_current_a = 0.0
            for idx in range(self._servo_count):
                self._servo_torque_targets_nm[idx] = 0.0
            zeroed_servos = tuple(self._servo_torque_targets_nm)
            t1_ns = time.perf_counter_ns()
            receipt = EstopReceipt(
                triggered=True,
                reason=reason,
                latency_ms=(t1_ns - t0_ns) / 1_000_000.0,
                timestamp_monotonic_ns=t1_ns,
                wheel_currents_a=(0.0, 0.0),
                servo_torque_targets_nm=zeroed_servos,
            )
            self._last_estop_receipt = receipt
            callback = self._on_estop

        if callback is not None:
            callback(receipt)
        return receipt

    def reset_estop(self, *, operator_confirmed: bool = False) -> bool:
        """Release the E-STOP latch; strictly requires explicit operator_confirmed=True."""
        if operator_confirmed is not True:
            raise ValueError(
                "E-STOP reset rejected: explicit operator_confirmed=True is mandatory"
            )
        with self._lock:
            self._estop_event.clear()
            self._estop_reason = None
            for idx in range(self._servo_count):
                self._servo_overload_s[idx] = 0.0
                self._servo_tripped[idx] = False
                self._servo_torque_targets_nm[idx] = 0.0
            return True

    def body_to_wheel_radps(self, linear_mps: float, angular_radps: float) -> tuple[float, float]:
        """Differential-drive inverse kinematics (v, omega) -> (omega_left, omega_right) [rad/s]."""
        half_track = 0.5 * self.config.kinematics.wheel_track_m
        r = self.config.kinematics.wheel_radius_m
        v_left = linear_mps - angular_radps * half_track
        v_right = linear_mps + angular_radps * half_track
        return (v_left / r, v_right / r)

    def wheel_to_body_twist(
        self, left_wheel_radps: float, right_wheel_radps: float
    ) -> tuple[float, float]:
        """Differential-drive forward kinematics (omega_L, omega_R) -> (v [m/s], omega [rad/s])."""
        r = self.config.kinematics.wheel_radius_m
        track = self.config.kinematics.wheel_track_m
        v_left = left_wheel_radps * r
        v_right = right_wheel_radps * r
        linear_mps = 0.5 * (v_left + v_right)
        angular_radps = (v_right - v_left) / track
        return (linear_mps, angular_radps)

    def command_base_velocity(
        self,
        linear_mps: float,
        angular_radps: float,
        dt_s: float,
        *,
        left_current_a: float | None = None,
        right_current_a: float | None = None,
    ) -> BaseCommandResult:
        """Apply Newsmy P7 soft acceleration & current limits to DDSM115 wheel commands."""
        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be strictly positive, got {dt_s}")

        limits = self.config.p7_limits
        kin = self.config.kinematics

        with self._lock:
            self._base_command_count += 1
            if self._estop_event.is_set():
                self._current_linear_mps = 0.0
                self._current_angular_radps = 0.0
                self._left_wheel_radps = 0.0
                self._right_wheel_radps = 0.0
                self._left_current_a = 0.0
                self._right_current_a = 0.0
                return BaseCommandResult(
                    linear_mps=0.0,
                    angular_radps=0.0,
                    left_wheel_radps=0.0,
                    right_wheel_radps=0.0,
                    left_wheel_rpm=0.0,
                    right_wheel_rpm=0.0,
                    left_current_a=0.0,
                    right_current_a=0.0,
                    accel_clamped=False,
                    current_clamped=False,
                    estop_active=True,
                )

            # Velocity magnitude saturation
            target_v = max(-limits.max_linear_vel_mps, min(limits.max_linear_vel_mps, linear_mps))
            target_w = max(
                -limits.max_angular_vel_radps, min(limits.max_angular_vel_radps, angular_radps)
            )

            # Soft linear and angular acceleration clamping for Newsmy P7 OCP safety
            max_dv = limits.max_linear_accel_mps2 * dt_s
            raw_dv = target_v - self._current_linear_mps
            accel_clamped = False
            if abs(raw_dv) > max_dv + 1e-12:
                dv = math.copysign(max_dv, raw_dv)
                accel_clamped = True
            else:
                dv = raw_dv

            max_dw = limits.max_angular_accel_radps2 * dt_s
            raw_dw = target_w - self._current_angular_radps
            if abs(raw_dw) > max_dw + 1e-12:
                dw = math.copysign(max_dw, raw_dw)
                accel_clamped = True
            else:
                dw = raw_dw

            new_v = self._current_linear_mps + dv
            new_w = self._current_angular_radps + dw

            left_radps, right_radps = self.body_to_wheel_radps(new_v, new_w)
            radps_to_rpm = 60.0 / (2.0 * math.pi)

            # Estimate per-wheel current demand if not explicitly specified by FOC controller
            if left_current_a is None or right_current_a is None:
                prev_left_v = self._left_wheel_radps * kin.wheel_radius_m
                prev_right_v = self._right_wheel_radps * kin.wheel_radius_m
                next_left_v = left_radps * kin.wheel_radius_m
                next_right_v = right_radps * kin.wheel_radius_m
                a_left = (next_left_v - prev_left_v) / dt_s
                a_right = (next_right_v - prev_right_v) / dt_s
                half_mass = 0.5 * limits.effective_base_mass_kg
                est_left_i = (half_mass * a_left * kin.wheel_radius_m) / (
                    limits.motor_torque_constant_nm_per_a
                ) + (
                    math.copysign(limits.rolling_resistance_a, next_left_v)
                    if abs(next_left_v) > 1e-6
                    else 0.0
                )
                est_right_i = (half_mass * a_right * kin.wheel_radius_m) / (
                    limits.motor_torque_constant_nm_per_a
                ) + (
                    math.copysign(limits.rolling_resistance_a, next_right_v)
                    if abs(next_right_v) > 1e-6
                    else 0.0
                )
                req_left_i = est_left_i if left_current_a is None else left_current_a
                req_right_i = est_right_i if right_current_a is None else right_current_a
            else:
                req_left_i = left_current_a
                req_right_i = right_current_a

            i_lim = limits.ddsm_current_limit_a
            clamped_left_i = max(-i_lim, min(i_lim, req_left_i))
            clamped_right_i = max(-i_lim, min(i_lim, req_right_i))
            current_clamped = (
                abs(clamped_left_i - req_left_i) > 1e-12
                or abs(clamped_right_i - req_right_i) > 1e-12
            )

            self._current_linear_mps = new_v
            self._current_angular_radps = new_w
            self._left_wheel_radps = left_radps
            self._right_wheel_radps = right_radps
            self._left_current_a = clamped_left_i
            self._right_current_a = clamped_right_i

            return BaseCommandResult(
                linear_mps=new_v,
                angular_radps=new_w,
                left_wheel_radps=left_radps,
                right_wheel_radps=right_radps,
                left_wheel_rpm=left_radps * radps_to_rpm,
                right_wheel_rpm=right_radps * radps_to_rpm,
                left_current_a=clamped_left_i,
                right_current_a=clamped_right_i,
                accel_clamped=accel_clamped,
                current_clamped=current_clamped,
                estop_active=False,
            )

    def command_servo_torques(self, targets_nm: Mapping[int, float]) -> tuple[float, ...]:
        """Set torque targets for any subset of the 14 ST-3215-C018 servos (IDs 1..14)."""
        rated = self.config.servo_overload.rated_stall_torque_nm
        with self._lock:
            self._servo_command_count += 1
            if self._estop_event.is_set():
                for idx in range(self._servo_count):
                    self._servo_torque_targets_nm[idx] = 0.0
                return tuple(self._servo_torque_targets_nm)

            for servo_id, torque_nm in targets_nm.items():
                idx = self._validate_servo_id(servo_id)
                clamped = max(-rated, min(rated, float(torque_nm)))
                self._servo_torque_targets_nm[idx] = clamped
            return tuple(self._servo_torque_targets_nm)

    def update_servo_telemetry(
        self,
        servo_id: int,
        measured_torque_nm: float,
        dt_s: float,
        *,
        temperature_c: float | None = None,
    ) -> ServoHealthStatus:
        """Update one ST-3215-C018 servo and enforce the 2.0 s > 80% overload window."""
        if dt_s < 0.0:
            raise ValueError(f"dt_s must be non-negative, got {dt_s}")
        cfg = self.config.servo_overload
        threshold = cfg.overload_threshold_nm
        idx = self._validate_servo_id(servo_id)

        trip_reason: str | None = None
        with self._lock:
            self._servo_torque_nm[idx] = float(measured_torque_nm)
            if temperature_c is not None:
                self._servo_temperature_c[idx] = float(temperature_c)

            if abs(measured_torque_nm) > threshold:
                self._servo_overload_s[idx] += dt_s
            else:
                self._servo_overload_s[idx] = 0.0

            if self._servo_overload_s[idx] >= cfg.overload_window_s - 1e-9:
                self._servo_tripped[idx] = True
                trip_reason = (
                    f"st3215_overload:servo_{servo_id}:"
                    f"{abs(measured_torque_nm):.3f}Nm_for_{self._servo_overload_s[idx]:.2f}s"
                )
            elif self._servo_temperature_c[idx] >= cfg.max_temperature_c:
                self._servo_tripped[idx] = True
                trip_reason = (
                    f"st3215_overtemp:servo_{servo_id}:{self._servo_temperature_c[idx]:.1f}C"
                )

        if trip_reason is not None:
            self.trigger_estop(reason=trip_reason)

        with self._lock:
            return ServoHealthStatus(
                servo_id=servo_id,
                torque_nm=self._servo_torque_nm[idx],
                torque_target_nm=self._servo_torque_targets_nm[idx],
                temperature_c=self._servo_temperature_c[idx],
                overload_accumulated_s=self._servo_overload_s[idx],
                tripped=self._servo_tripped[idx],
            )

    def get_servo_health(self) -> tuple[ServoHealthStatus, ...]:
        """Return health snapshots for all 14 ST-3215-C018 servos."""
        with self._lock:
            return tuple(
                ServoHealthStatus(
                    servo_id=idx + 1,
                    torque_nm=self._servo_torque_nm[idx],
                    torque_target_nm=self._servo_torque_targets_nm[idx],
                    temperature_c=self._servo_temperature_c[idx],
                    overload_accumulated_s=self._servo_overload_s[idx],
                    tripped=self._servo_tripped[idx],
                )
                for idx in range(self._servo_count)
            )

    def snapshot_state(self) -> dict[str, object]:
        """Return a JSON-serializable telemetry snapshot for status APIs."""
        rated = self.config.servo_overload.rated_stall_torque_nm
        with self._lock:
            max_ratio = (
                max(abs(t) for t in self._servo_torque_nm) / rated if self._servo_count else 0.0
            )
            return {
                "sku_tier": self.config.sku.value,
                "estop_active": self._estop_event.is_set(),
                "estop_reason": self._estop_reason,
                "base": {
                    "linear_mps": round(self._current_linear_mps, 4),
                    "angular_radps": round(self._current_angular_radps, 4),
                    "left_wheel_radps": round(self._left_wheel_radps, 4),
                    "right_wheel_radps": round(self._right_wheel_radps, 4),
                    "left_current_a": round(self._left_current_a, 4),
                    "right_current_a": round(self._right_current_a, 4),
                },
                "servos": {
                    "count": self._servo_count,
                    "max_torque_ratio": round(max_ratio, 4),
                    "overload_threshold_nm": round(
                        self.config.servo_overload.overload_threshold_nm, 4
                    ),
                    "tripped_ids": [i + 1 for i, flag in enumerate(self._servo_tripped) if flag],
                    "all_targets_zero": all(t == 0.0 for t in self._servo_torque_targets_nm),
                },
            }

    def _validate_servo_id(self, servo_id: int) -> int:
        if not isinstance(servo_id, int) or not (1 <= servo_id <= self._servo_count):
            raise ValueError(f"servo_id must be an integer in 1..{self._servo_count}, got {servo_id!r}")
        return servo_id - 1

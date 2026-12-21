"""Configuration dataclasses, SKU tiers, hardware soft limits, and LAN mTLS guards."""

from __future__ import annotations

import ipaddress
import ssl
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path


class SkuTier(str, Enum):
    """Supported S3 XLeRobot hardware SKU tiers."""

    LITE = "lite"
    MAX = "max"
    ULTRA = "ultra"


@dataclass(frozen=True)
class SkuSpec:
    """Hardware capability envelope for a given XLeRobot SKU tier."""

    tier: SkuTier
    compute_profile: str
    camera_count: int
    has_xvf3800_mic_array: bool
    has_sprite_display: bool
    recommended_vlm_mode: str
    servo_count: int = 14


_SKU_SPECS: dict[SkuTier, SkuSpec] = {
    SkuTier.LITE: SkuSpec(
        tier=SkuTier.LITE,
        compute_profile="edge-host-lite",
        camera_count=2,
        has_xvf3800_mic_array=False,
        has_sprite_display=False,
        recommended_vlm_mode="remote-or-lan-vlm",
        servo_count=14,
    ),
    SkuTier.MAX: SkuSpec(
        tier=SkuTier.MAX,
        compute_profile="edge-gpu-max",
        camera_count=3,
        has_xvf3800_mic_array=True,
        has_sprite_display=True,
        recommended_vlm_mode="hybrid-edge-vlm",
        servo_count=14,
    ),
    SkuTier.ULTRA: SkuSpec(
        tier=SkuTier.ULTRA,
        compute_profile="workstation-ultra",
        camera_count=3,
        has_xvf3800_mic_array=True,
        has_sprite_display=True,
        recommended_vlm_mode="local-vlm-wam",
        servo_count=14,
    ),
}


def get_sku_spec(tier: SkuTier | str) -> SkuSpec:
    """Return the immutable hardware specification for the requested SKU tier."""
    resolved = tier if isinstance(tier, SkuTier) else SkuTier(tier.lower())
    return _SKU_SPECS[resolved]


@dataclass(frozen=True)
class DiffDriveKinematicsConfig:
    """XLeRobot 0.4.0 differential-drive DDSM115 geometry."""

    wheel_track_m: float = 0.31272
    wheel_radius_m: float = 0.05035

    def __post_init__(self) -> None:
        if self.wheel_track_m <= 0.0:
            raise ValueError("wheel_track_m must be strictly positive")
        if self.wheel_radius_m <= 0.0:
            raise ValueError("wheel_radius_m must be strictly positive")


@dataclass(frozen=True)
class NewsmyP7Limits:
    """Soft acceleration and current limits tuned for Newsmy P7 power-pack OCP safety."""

    max_linear_accel_mps2: float = 0.8
    ddsm_current_limit_a: float = 2.5
    max_linear_vel_mps: float = 0.65
    max_angular_vel_radps: float = 1.8
    max_angular_accel_radps2: float = 2.5
    motor_torque_constant_nm_per_a: float = 0.32
    effective_base_mass_kg: float = 12.0
    rolling_resistance_a: float = 0.15

    def __post_init__(self) -> None:
        if self.max_linear_accel_mps2 <= 0.0:
            raise ValueError("max_linear_accel_mps2 must be strictly positive")
        if self.ddsm_current_limit_a <= 0.0:
            raise ValueError("ddsm_current_limit_a must be strictly positive")
        if self.max_linear_vel_mps <= 0.0:
            raise ValueError("max_linear_vel_mps must be strictly positive")
        if self.max_angular_vel_radps <= 0.0:
            raise ValueError("max_angular_vel_radps must be strictly positive")
        if self.max_angular_accel_radps2 <= 0.0:
            raise ValueError("max_angular_accel_radps2 must be strictly positive")


@dataclass(frozen=True)
class ServoOverloadConfig:
    """Thermal and sustained torque overload window for 14x ST-3215-C018 servos."""

    servo_count: int = 14
    rated_stall_torque_nm: float = 2.94
    overload_ratio: float = 0.80
    overload_window_s: float = 2.0
    max_temperature_c: float = 70.0

    def __post_init__(self) -> None:
        if self.servo_count != 14:
            raise ValueError("XLeRobot 0.4.0 requires exactly 14 ST-3215-C018 servos")
        if self.rated_stall_torque_nm <= 0.0:
            raise ValueError("rated_stall_torque_nm must be strictly positive")
        if not (0.0 < self.overload_ratio <= 1.0):
            raise ValueError("overload_ratio must be in (0.0, 1.0]")
        if self.overload_window_s <= 0.0:
            raise ValueError("overload_window_s must be strictly positive")

    @property
    def overload_threshold_nm(self) -> float:
        """Torque threshold (80% of 2.94 N*m = 2.352 N*m) above which overload timer runs."""
        return self.rated_stall_torque_nm * self.overload_ratio


class LanMtlsSecurityError(ValueError):
    """Raised when a non-loopback server bind lacks valid mutual TLS credentials."""


def is_loopback_host(host: str) -> bool:
    """Return True strictly for loopback addresses (localhost, 127.0.0.0/8, ::1)."""
    normalized = host.strip().lower()
    if normalized == "localhost":
        return True
    try:
        ip = ipaddress.ip_address(normalized)
    except ValueError:
        return False
    return ip.is_loopback


@dataclass(frozen=True)
class LanMtlsConfig:
    """Enforces mutual TLS whenever a service binds outside loopback."""

    bind_host: str = "127.0.0.1"
    port: int = 8170
    cert_path: Path | str | None = None
    key_path: Path | str | None = None
    ca_cert_path: Path | str | None = None
    require_client_cert: bool = True

    def __post_init__(self) -> None:
        self.validate()

    @property
    def is_loopback(self) -> bool:
        return is_loopback_host(self.bind_host)

    @property
    def tls_enabled(self) -> bool:
        return not self.is_loopback or all(
            p is not None and str(p).strip() != ""
            for p in (self.cert_path, self.key_path, self.ca_cert_path)
        )

    def validate(self) -> None:
        if not isinstance(self.bind_host, str) or not self.bind_host.strip():
            raise LanMtlsSecurityError("bind_host must be a non-empty string")
        if not (0 <= self.port <= 65535):
            raise ValueError(f"port out of valid TCP range: {self.port}")
        if self.is_loopback:
            # Loopback is safe without TLS; if partial certs are provided, validate completeness.
            provided = [self.cert_path, self.key_path, self.ca_cert_path]
            if any(p is not None for p in provided) and not all(p is not None for p in provided):
                raise LanMtlsSecurityError(
                    "Partial TLS configuration provided: cert_path, key_path, and ca_cert_path "
                    "must all be specified together"
                )
            if all(p is not None for p in provided):
                self._verify_cert_files()
            return

        # Non-loopback bind MUST enforce full mutual TLS with existing cert, key, and CA files.
        if not self.require_client_cert:
            raise LanMtlsSecurityError(
                f"Refusing non-loopback bind on '{self.bind_host}' without require_client_cert=True"
            )
        if not self.cert_path or not self.key_path or not self.ca_cert_path:
            raise LanMtlsSecurityError(
                f"Refusing non-loopback bind on '{self.bind_host}': valid cert_path, key_path, "
                "and ca_cert_path are mandatory for LAN mTLS"
            )
        self._verify_cert_files()

    def _verify_cert_files(self) -> None:
        for label, raw in (
            ("cert_path", self.cert_path),
            ("key_path", self.key_path),
            ("ca_cert_path", self.ca_cert_path),
        ):
            assert raw is not None
            path = Path(raw)
            if not path.is_file():
                raise LanMtlsSecurityError(
                    f"LAN mTLS {label} does not exist or is not a regular file: {path}"
                )

    def build_ssl_context(self) -> ssl.SSLContext | None:
        """Build a mutual-TLS server SSLContext, or None for plain loopback HTTP."""
        self.validate()
        if not self.tls_enabled:
            return None
        assert self.cert_path is not None
        assert self.key_path is not None
        assert self.ca_cert_path is not None
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.minimum_version = ssl.TLSVersion.TLSv1_2
        ctx.load_cert_chain(certfile=str(self.cert_path), keyfile=str(self.key_path))
        ctx.load_verify_locations(cafile=str(self.ca_cert_path))
        ctx.verify_mode = ssl.CERT_REQUIRED if self.require_client_cert else ssl.CERT_NONE
        return ctx


@dataclass(frozen=True)
class YanshiNervConfig:
    """Top-level configuration bundle for S3 XLeRobot NERV S0 runtime."""

    sku: SkuTier = SkuTier.MAX
    kinematics: DiffDriveKinematicsConfig = field(default_factory=DiffDriveKinematicsConfig)
    p7_limits: NewsmyP7Limits = field(default_factory=NewsmyP7Limits)
    servo_overload: ServoOverloadConfig = field(default_factory=ServoOverloadConfig)
    sprite_mtls: LanMtlsConfig = field(default_factory=lambda: LanMtlsConfig("127.0.0.1", 8170))

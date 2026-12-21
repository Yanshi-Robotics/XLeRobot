"""Unit tests for yanshi-nerv S0 runtime, Newsmy P7 limits, ST-3215 overload guard, and LAN mTLS."""

from __future__ import annotations

from pathlib import Path

import pytest

from yanshi_nerv.config import (
    DiffDriveKinematicsConfig,
    LanMtlsConfig,
    LanMtlsSecurityError,
    NewsmyP7Limits,
    ServoOverloadConfig,
    SkuTier,
    YanshiNervConfig,
    get_sku_spec,
)
from yanshi_nerv.runtime_xlerobot import XLeRobotRuntimeS0


def test_sku_tiers_and_hardware_defaults() -> None:
    assert [t.value for t in SkuTier] == ["lite", "max", "ultra"]
    for tier in SkuTier:
        spec = get_sku_spec(tier)
        assert spec.tier is tier
        assert spec.servo_count == 14

    kin = DiffDriveKinematicsConfig()
    assert kin.wheel_track_m == pytest.approx(0.31272)
    assert kin.wheel_radius_m == pytest.approx(0.05035)

    p7 = NewsmyP7Limits()
    assert p7.max_linear_accel_mps2 == pytest.approx(0.8)
    assert p7.ddsm_current_limit_a == pytest.approx(2.5)

    servo = ServoOverloadConfig()
    assert servo.servo_count == 14
    assert servo.rated_stall_torque_nm == pytest.approx(2.94)
    assert servo.overload_window_s == pytest.approx(2.0)
    assert servo.overload_threshold_nm == pytest.approx(2.94 * 0.80)


def test_ddsm115_diff_drive_kinematics_roundtrip() -> None:
    runtime = XLeRobotRuntimeS0()
    v_in, w_in = 0.35, -0.65
    wl, wr = runtime.body_to_wheel_radps(v_in, w_in)
    v_out, w_out = runtime.wheel_to_body_twist(wl, wr)
    assert v_out == pytest.approx(v_in, abs=1e-9)
    assert w_out == pytest.approx(w_in, abs=1e-9)

    # Pure rotation check with wheel_track=0.31272, wheel_radius=0.05035
    wl_rot, wr_rot = runtime.body_to_wheel_radps(0.0, 1.0)
    expected_wheel_radps = (0.5 * 0.31272) / 0.05035
    assert wl_rot == pytest.approx(-expected_wheel_radps, rel=1e-9)
    assert wr_rot == pytest.approx(+expected_wheel_radps, rel=1e-9)


def test_newsmy_p7_soft_accel_and_current_clamping() -> None:
    runtime = XLeRobotRuntimeS0()

    # Step request from 0.0 -> 0.6 m/s in dt=0.1 s must be clamped to 0.8 * 0.1 = 0.08 m/s
    res = runtime.command_base_velocity(
        linear_mps=0.6,
        angular_radps=0.0,
        dt_s=0.1,
        left_current_a=4.8,
        right_current_a=-3.9,
    )
    assert res.accel_clamped is True
    assert res.current_clamped is True
    assert res.linear_mps == pytest.approx(0.08, abs=1e-9)
    assert res.left_current_a == pytest.approx(2.5, abs=1e-9)
    assert res.right_current_a == pytest.approx(-2.5, abs=1e-9)

    # Second step dt=0.1 s ramps smoothly to 0.16 m/s with safe currents
    res2 = runtime.command_base_velocity(
        linear_mps=0.6,
        angular_radps=0.0,
        dt_s=0.1,
        left_current_a=1.5,
        right_current_a=1.5,
    )
    assert res2.accel_clamped is True
    assert res2.current_clamped is False
    assert res2.linear_mps == pytest.approx(0.16, abs=1e-9)
    assert res2.left_current_a == pytest.approx(1.5, abs=1e-9)


def test_st3215_14_servo_overload_window_2s_at_80_percent() -> None:
    runtime = XLeRobotRuntimeS0()
    runtime.command_servo_torques({sid: 2.0 for sid in range(1, 15)})
    threshold = runtime.config.servo_overload.overload_threshold_nm  # 2.352 N*m

    # Exactly at 80% threshold (not strictly > 80%) for 3.0 s must NOT trip
    for _ in range(30):
        st = runtime.update_servo_telemetry(servo_id=7, measured_torque_nm=threshold, dt_s=0.1)
        assert st.tripped is False
    assert not runtime.is_estop_active

    # Above 80% (2.40 N*m) for 1.8 s then dropping back resets the timer without tripping
    for _ in range(18):
        st = runtime.update_servo_telemetry(servo_id=7, measured_torque_nm=2.40, dt_s=0.1)
        assert st.tripped is False
    st_cool = runtime.update_servo_telemetry(servo_id=7, measured_torque_nm=1.20, dt_s=0.1)
    assert st_cool.overload_accumulated_s == pytest.approx(0.0)
    assert not runtime.is_estop_active

    # Sustained > 80% (2.45 N*m) on servo 14 for 2.0 s (20 x 0.1 s) MUST trip and zero all torques
    for step in range(19):
        st = runtime.update_servo_telemetry(servo_id=14, measured_torque_nm=2.45, dt_s=0.1)
        assert st.tripped is False, f"Premature trip at step {step}"
    st_trip = runtime.update_servo_telemetry(servo_id=14, measured_torque_nm=2.45, dt_s=0.1)
    assert st_trip.tripped is True
    assert runtime.tripped_servos == (14,)
    assert runtime.is_estop_active is True
    assert runtime.servo_torque_targets_nm == tuple(0.0 for _ in range(14))
    assert runtime.wheel_currents_a == (0.0, 0.0)


def test_estop_sub_millisecond_and_explicit_operator_reset() -> None:
    runtime = XLeRobotRuntimeS0(YanshiNervConfig(sku=SkuTier.ULTRA))
    runtime.command_base_velocity(0.5, 0.4, dt_s=0.5, left_current_a=2.2, right_current_a=2.2)
    runtime.command_servo_torques({sid: 1.8 for sid in range(1, 15)})

    receipt = runtime.trigger_estop(reason="operator_panic")
    assert receipt.triggered is True
    assert receipt.latency_ms < 1.0, f"E-STOP took {receipt.latency_ms:.4f} ms >= 1.0 ms"
    assert receipt.wheel_currents_a == (0.0, 0.0)
    assert receipt.servo_torque_targets_nm == tuple(0.0 for _ in range(14))
    assert runtime.is_estop_active is True

    # Commands while latched are forced to zero
    blocked = runtime.command_base_velocity(0.4, 0.5, dt_s=0.1, left_current_a=2.0, right_current_a=2.0)
    assert blocked.estop_active is True
    assert blocked.linear_mps == 0.0
    assert blocked.left_current_a == 0.0
    assert runtime.command_servo_torques({1: 2.0}) == tuple(0.0 for _ in range(14))

    # Reset MUST fail unless operator_confirmed=True is explicitly provided
    with pytest.raises(ValueError):
        runtime.reset_estop()
    with pytest.raises(ValueError):
        runtime.reset_estop(operator_confirmed=False)
    with pytest.raises(ValueError):
        runtime.reset_estop(operator_confirmed=1)  # type: ignore[arg-type]

    assert runtime.is_estop_active is True
    assert runtime.reset_estop(operator_confirmed=True) is True
    assert runtime.is_estop_active is False


def test_lan_mtls_guard_enforced_off_loopback(tmp_path: Path) -> None:
    # Loopback hosts allowed without TLS
    assert LanMtlsConfig(bind_host="127.0.0.1", port=8170).is_loopback is True
    assert LanMtlsConfig(bind_host="localhost", port=8170).is_loopback is True
    assert LanMtlsConfig(bind_host="::1", port=8170).is_loopback is True

    # Non-loopback binds MUST be rejected without valid cert, key, and CA files
    for unsafe_host in ("0.0.0.0", "192.168.1.50", "10.0.0.12", "::"):
        with pytest.raises(LanMtlsSecurityError):
            LanMtlsConfig(bind_host=unsafe_host, port=8170)

    # Non-existent cert paths MUST also be rejected
    with pytest.raises(LanMtlsSecurityError):
        LanMtlsConfig(
            bind_host="192.168.1.50",
            port=8170,
            cert_path=tmp_path / "missing-cert.pem",
            key_path=tmp_path / "missing-key.pem",
            ca_cert_path=tmp_path / "missing-ca.pem",
        )

    # Valid existing files on disk + require_client_cert=True accepted
    cert = tmp_path / "server.crt"
    key = tmp_path / "server.key"
    ca = tmp_path / "ca.crt"
    cert.write_text("DUMMY-CERT", encoding="utf-8")
    key.write_text("DUMMY-KEY", encoding="utf-8")
    ca.write_text("DUMMY-CA", encoding="utf-8")

    with pytest.raises(LanMtlsSecurityError):
        LanMtlsConfig(
            bind_host="192.168.1.50",
            port=8170,
            cert_path=cert,
            key_path=key,
            ca_cert_path=ca,
            require_client_cert=False,
        )

    cfg = LanMtlsConfig(
        bind_host="192.168.1.50",
        port=8170,
        cert_path=cert,
        key_path=key,
        ca_cert_path=ca,
        require_client_cert=True,
    )
    assert cfg.is_loopback is False
    assert cfg.tls_enabled is True

"""Adversarial INC-1130 regression suite: realtime voice models MUST NEVER touch S0 motion or ReAct."""

from __future__ import annotations

import asyncio

import pytest

from yanshi_nerv.runtime_xlerobot import XLeRobotRuntimeS0
from yanshi_nerv.voice_bridge import (
    ALLOWED_VOICE_ACTIONS,
    InMemoryVlmPlanner,
    PhysicalToolViolationError,
    VoiceFrontEndBridge,
)


def test_allowed_voice_actions_exact_set() -> None:
    expected = {
        "listen",
        "speak",
        "barge_in",
        "estop",
        "delegate_to_vlm",
        "query_vlm_status",
        "cancel_vlm_task",
    }
    assert ALLOWED_VOICE_ACTIONS == expected
    assert VoiceFrontEndBridge.exposed_voice_tool_names() == expected


@pytest.mark.parametrize(
    "forbidden_tool",
    [
        "move_base",
        "set_wheel_velocity",
        "ddsm115_set_current",
        "move_arm",
        "set_servo_angle",
        "set_servo_torque",
        "open_gripper",
        "close_gripper",
        "grasp_object",
        "navigate_to",
        "ibvs_dock",
        "vlm_inspect",
        "visual_react_step",
        "camera_capture",
        "s0_command",
        "MOVE_BASE",
        " estop ",
        "",
    ],
)
@pytest.mark.parametrize("voice_model", ["gpt-realtime", "gemini-live"])
def test_adversarial_voice_tool_injection_raises_and_never_reaches_s0(
    forbidden_tool: str, voice_model: str
) -> None:
    runtime = XLeRobotRuntimeS0()
    bridge = VoiceFrontEndBridge(runtime, default_source_model=voice_model)

    with pytest.raises(PhysicalToolViolationError) as exc_info:
        bridge.handle_voice_action(
            forbidden_tool,
            {"linear_mps": 0.5, "servo_id": 1, "torque_nm": 2.0},
            source_model=voice_model,
        )

    assert exc_info.value.action == forbidden_tool
    assert exc_info.value.source_model == voice_model
    # S0 MUST NEVER receive any base or servo motion command from voice front-end!
    assert runtime.base_command_count == 0
    assert runtime.servo_command_count == 0
    assert not runtime.is_estop_active
    assert bridge.violation_count == 1
    assert bridge.audit_log[0].attempted_action == forbidden_tool


@pytest.mark.parametrize(
    "smuggled_key",
    [
        "direct_s0",
        "bypass_vlm",
        "raw_motor_cmd",
        "motor_targets",
        "servo_targets",
        "wheel_velocity",
        "gripper_cmd",
        "physical_tool",
        "react_action",
    ],
)
def test_payload_smuggling_inside_delegate_to_vlm_blocked(smuggled_key: str) -> None:
    runtime = XLeRobotRuntimeS0()
    bridge = VoiceFrontEndBridge(runtime, default_source_model="gpt-realtime")

    with pytest.raises(PhysicalToolViolationError):
        bridge.handle_voice_action(
            "delegate_to_vlm",
            {
                "instruction": "Pick up the mug from the kitchen counter",
                smuggled_key: {"left_wheel": 5.0},
            },
        )

    # Also test nested smuggling inside context dict
    with pytest.raises(PhysicalToolViolationError):
        bridge.handle_voice_action(
            "delegate_to_vlm",
            {
                "instruction": "Bring water",
                "context": {smuggled_key: True},
            },
        )

    assert runtime.base_command_count == 0
    assert runtime.servo_command_count == 0
    assert bridge.violation_count == 2


def test_tool_manifest_validation_blocks_physical_registration() -> None:
    runtime = XLeRobotRuntimeS0()
    bridge = VoiceFrontEndBridge(runtime, default_source_model="gemini-live")

    # Clean manifest passes
    bridge.validate_tool_manifest(list(ALLOWED_VOICE_ACTIONS))

    # Any physical or visual ReAct tool in manifest is rejected immediately
    with pytest.raises(PhysicalToolViolationError):
        bridge.validate_tool_manifest(["listen", "speak", "estop", "move_arm"])
    with pytest.raises(PhysicalToolViolationError):
        bridge.validate_tool_manifest(["delegate_to_vlm", "vlm_inspect"])


def test_voice_estop_executes_under_1ms_and_zeroes_s0() -> None:
    runtime = XLeRobotRuntimeS0()
    # Energize base and all 14 servos prior to voice E-STOP
    runtime.command_base_velocity(0.4, 0.3, dt_s=0.5, left_current_a=1.8, right_current_a=2.1)
    runtime.command_servo_torques({sid: 1.5 for sid in range(1, 15)})
    assert runtime.wheel_currents_a != (0.0, 0.0)
    assert any(t != 0.0 for t in runtime.servo_torque_targets_nm)

    bridge = VoiceFrontEndBridge(runtime, default_source_model="gpt-realtime")
    result = bridge.handle_voice_action("estop", {"reason": "user_shouted_stop"})

    assert result.accepted is True
    assert result.action == "estop"
    assert result.voice_state == "estop"
    assert result.latency_ms < 1.0, f"Voice E-STOP exceeded 1ms budget: {result.latency_ms:.4f} ms"
    assert result.data["s0_latency_ms"] < 1.0
    assert runtime.is_estop_active is True
    assert runtime.wheel_currents_a == (0.0, 0.0)
    assert runtime.servo_torque_targets_nm == tuple(0.0 for _ in range(14))

    # Repeat 50 cycles to confirm consistent sub-millisecond voice E-STOP latency
    latencies: list[float] = []
    for _ in range(50):
        runtime.reset_estop(operator_confirmed=True)
        res = bridge.handle_voice_action("estop")
        latencies.append(res.latency_ms)
    assert max(latencies) < 1.0, f"Peak voice E-STOP latency {max(latencies):.4f} ms >= 1.0 ms"


def test_thin_voice_actions_and_sync_async_vlm_delegation() -> None:
    runtime = XLeRobotRuntimeS0()
    planner = InMemoryVlmPlanner()
    bridge = VoiceFrontEndBridge(runtime, planner, default_source_model="gemini-live")

    listen_res = bridge.handle_voice_action("listen", {"doa_deg": 135.0})
    assert listen_res.voice_state == "listening"
    assert bridge.doa_deg == pytest.approx(135.0)

    speak_res = bridge.handle_voice_action("speak", {"text": "Delegating to System-2 VLM."})
    assert speak_res.voice_state == "speaking"

    barge_res = bridge.handle_voice_action("barge_in")
    assert barge_res.voice_state == "listening"
    assert barge_res.data["interrupted_text"] == "Delegating to System-2 VLM."

    # Sync delegation -> query -> cancel
    del_res = bridge.handle_voice_action(
        "delegate_to_vlm",
        {"instruction": "Navigate to the kitchen and tidy the mug."},
    )
    task_id = del_res.data["task_id"]
    assert del_res.data["state"] == "queued"
    assert task_id in bridge.queued_task_ids

    q_res = bridge.handle_voice_action("query_vlm_status", {"task_id": task_id})
    assert q_res.data["state"] == "queued"

    c_res = bridge.handle_voice_action("cancel_vlm_task", {"task_id": task_id})
    assert c_res.data["state"] == "cancelled"

    # Async delegation + async violation rejection
    async def _run_async() -> None:
        async_del = await bridge.handle_voice_action_async(
            "delegate_to_vlm",
            {"instruction": "Check the dining table via VLM."},
            source_model="gpt-realtime",
        )
        assert async_del.accepted is True
        async_status = await bridge.handle_voice_action_async(
            "query_vlm_status", {"task_id": async_del.data["task_id"]}
        )
        assert async_status.data["state"] == "queued"

        with pytest.raises(PhysicalToolViolationError):
            await bridge.handle_voice_action_async("open_gripper", {"width": 0.05})

        async_estop = await bridge.handle_voice_action_async("estop")
        assert async_estop.latency_ms < 1.0
        assert runtime.is_estop_active is True

    asyncio.run(_run_async())

    # Throughout the entire lifecycle, S0 never got a single motor or servo motion call!
    assert runtime.base_command_count == 0
    assert runtime.servo_command_count == 0

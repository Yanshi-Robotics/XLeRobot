"""INC-1130 Voice Front-End Isolation Bridge for realtime audio models (gpt-realtime / gemini-live)."""

from __future__ import annotations

import asyncio
import threading
import time
import uuid
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Iterable, Protocol

from yanshi_nerv.runtime_xlerobot import EstopReceipt

# Permanent INC-1130 thin-front-end allowlist.
# Realtime audio models may ONLY invoke these 7 non-actuating / safety-stop / VLM-bridge actions.
ALLOWED_VOICE_ACTIONS: frozenset[str] = frozenset(
    {
        "listen",
        "speak",
        "barge_in",
        "estop",
        "delegate_to_vlm",
        "query_vlm_status",
        "cancel_vlm_task",
    }
)

# Payload keys that indicate an attempt to smuggle raw S0 actuation or bypass System-2 VLM.
_FORBIDDEN_DELEGATION_KEYS: frozenset[str] = frozenset(
    {
        "direct_s0",
        "bypass_vlm",
        "raw_motor_cmd",
        "motor_targets",
        "servo_targets",
        "wheel_velocity",
        "gripper_cmd",
        "physical_tool",
        "tool_call",
        "react_action",
    }
)


class PhysicalToolViolationError(PermissionError):
    """Raised whenever a realtime voice front-end attempts to call any physical or visual ReAct tool."""

    def __init__(self, action: str, source_model: str = "unknown", detail: str = "") -> None:
        self.action = action
        self.source_model = source_model
        self.detail = detail
        msg = (
            f"INC-1130 violation: realtime voice front-end '{source_model}' is permanently "
            f"forbidden from invoking '{action}'."
        )
        if detail:
            msg = f"{msg} {detail}"
        super().__init__(msg)


class EstopCapableRuntime(Protocol):
    """Narrowest possible S0 capability exposed to VoiceFrontEndBridge: E-STOP ONLY."""

    def trigger_estop(self, reason: str = "voice_estop") -> EstopReceipt: ...


@dataclass(frozen=True)
class VlmTaskRequest:
    """High-level natural-language task delegated from voice front-end to System-2 VLM."""

    task_id: str
    instruction: str
    source_model: str
    created_monotonic_s: float
    context: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class VlmTaskStatus:
    """Status snapshot of a System-2 VLM orchestrated task."""

    task_id: str
    state: str  # queued | running | completed | cancelled | failed
    instruction: str
    summary: str = ""
    updated_monotonic_s: float = field(default_factory=time.monotonic)


class VlmPlannerInterface(ABC):
    """System-2 VLM planner contract that owns visual understanding and multi-step ReAct."""

    @abstractmethod
    def submit_task(self, request: VlmTaskRequest) -> VlmTaskStatus:
        """Accept a delegated natural-language task for System-2 VLM planning."""

    @abstractmethod
    def get_task_status(self, task_id: str) -> VlmTaskStatus:
        """Query the current status of a previously delegated VLM task."""

    @abstractmethod
    def cancel_task(self, task_id: str) -> VlmTaskStatus:
        """Request cancellation of a queued or running System-2 VLM task."""


class InMemoryVlmPlanner(VlmPlannerInterface):
    """Thread-safe in-memory System-2 VLM planner interface for local orchestration & testing."""

    def __init__(
        self,
        *,
        executor: Callable[[VlmTaskRequest], str] | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self._tasks: dict[str, VlmTaskStatus] = {}
        self._requests: dict[str, VlmTaskRequest] = {}
        self._executor = executor

    def submit_task(self, request: VlmTaskRequest) -> VlmTaskStatus:
        with self._lock:
            self._requests[request.task_id] = request
            if self._executor is not None:
                status = VlmTaskStatus(
                    task_id=request.task_id,
                    state="running",
                    instruction=request.instruction,
                    summary="Dispatched to System-2 VLM planner",
                )
                self._tasks[request.task_id] = status
            else:
                status = VlmTaskStatus(
                    task_id=request.task_id,
                    state="queued",
                    instruction=request.instruction,
                    summary="Queued for System-2 VLM ReAct planner",
                )
                self._tasks[request.task_id] = status

        if self._executor is not None:
            try:
                summary = self._executor(request)
                final = VlmTaskStatus(
                    task_id=request.task_id,
                    state="completed",
                    instruction=request.instruction,
                    summary=summary,
                )
            except Exception as exc:
                final = VlmTaskStatus(
                    task_id=request.task_id,
                    state="failed",
                    instruction=request.instruction,
                    summary=f"VLM execution error: {exc}",
                )
            with self._lock:
                # Preserve cancellation if cancelled concurrently
                if self._tasks[request.task_id].state != "cancelled":
                    self._tasks[request.task_id] = final
                return self._tasks[request.task_id]
        return status

    def get_task_status(self, task_id: str) -> VlmTaskStatus:
        with self._lock:
            if task_id not in self._tasks:
                raise KeyError(f"Unknown VLM task_id: {task_id}")
            return self._tasks[task_id]

    def cancel_task(self, task_id: str) -> VlmTaskStatus:
        with self._lock:
            if task_id not in self._tasks:
                raise KeyError(f"Unknown VLM task_id: {task_id}")
            current = self._tasks[task_id]
            cancelled = VlmTaskStatus(
                task_id=task_id,
                state="cancelled",
                instruction=current.instruction,
                summary="Cancelled by voice front-end request",
            )
            self._tasks[task_id] = cancelled
            return cancelled

    def list_tasks(self) -> tuple[VlmTaskStatus, ...]:
        with self._lock:
            return tuple(self._tasks.values())


@dataclass(frozen=True)
class VoiceActionResult:
    """Result envelope for an authorized thin-front-end voice action."""

    action: str
    accepted: bool
    voice_state: str
    latency_ms: float
    data: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class SecurityAuditEvent:
    """Immutable audit record of blocked INC-1130 violations."""

    timestamp_monotonic_ns: int
    source_model: str
    attempted_action: str
    detail: str


class VoiceFrontEndBridge:
    """Strict INC-1130 thin-front-end isolation bridge for realtime voice models.

    Realtime audio models (`gpt-realtime`, `gemini-live`, etc.) can ONLY execute
    actions in `ALLOWED_VOICE_ACTIONS`. All physical actuation and visual ReAct
    planning are permanently isolated behind `VlmPlannerInterface`. The ONLY S0
    hook reachable from this bridge is atomic sub-millisecond `trigger_estop()`.
    """

    def __init__(
        self,
        estop_runtime: EstopCapableRuntime,
        vlm_planner: VlmPlannerInterface | None = None,
        *,
        default_source_model: str = "gpt-realtime",
    ) -> None:
        # Store ONLY the E-STOP callable rather than exposing general S0 motion hooks.
        self._trigger_estop = estop_runtime.trigger_estop
        self._vlm_planner: VlmPlannerInterface = vlm_planner or InMemoryVlmPlanner()
        self._default_source_model = default_source_model

        self._lock = threading.RLock()
        self._voice_state: str = "idle"
        self._last_utterance: str = ""
        self._doa_deg: float = 0.0
        self._delegation_queue: deque[VlmTaskRequest] = deque()
        self._audit_log: list[SecurityAuditEvent] = []

    @property
    def voice_state(self) -> str:
        with self._lock:
            return self._voice_state

    @property
    def doa_deg(self) -> float:
        with self._lock:
            return self._doa_deg

    @property
    def violation_count(self) -> int:
        with self._lock:
            return len(self._audit_log)

    @property
    def audit_log(self) -> tuple[SecurityAuditEvent, ...]:
        with self._lock:
            return tuple(self._audit_log)

    @property
    def queued_task_ids(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(req.task_id for req in self._delegation_queue)

    @staticmethod
    def exposed_voice_tool_names() -> frozenset[str]:
        """Return the exact tool allowlist permitted for realtime voice sessions."""
        return ALLOWED_VOICE_ACTIONS

    def validate_tool_manifest(
        self, tool_names: Iterable[str], *, source_model: str | None = None
    ) -> None:
        """Reject any realtime voice session manifest containing forbidden physical/ReAct tools."""
        model = source_model or self._default_source_model
        for raw_name in tool_names:
            if not isinstance(raw_name, str) or raw_name not in ALLOWED_VOICE_ACTIONS:
                self._record_violation(model, str(raw_name), "Forbidden tool in voice manifest")
                raise PhysicalToolViolationError(
                    str(raw_name),
                    source_model=model,
                    detail="Tool is not in ALLOWED_VOICE_ACTIONS.",
                )

    def handle_voice_action(
        self,
        action: str,
        payload: dict[str, Any] | None = None,
        *,
        source_model: str | None = None,
    ) -> VoiceActionResult:
        """Synchronously validate and execute a thin-front-end voice action."""
        t0_ns = time.perf_counter_ns()
        model = source_model or self._default_source_model
        params = dict(payload) if payload is not None else {}

        if not isinstance(action, str) or action not in ALLOWED_VOICE_ACTIONS:
            self._record_violation(model, str(action), "Direct non-allowlisted tool call blocked")
            raise PhysicalToolViolationError(
                str(action),
                source_model=model,
                detail="Only thin-front-end actions and VLM delegation are permitted.",
            )

        if action == "estop":
            reason = str(params.get("reason") or f"voice_estop:{model}")
            receipt = self._trigger_estop(reason)
            with self._lock:
                self._voice_state = "estop"
            elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
            return VoiceActionResult(
                action="estop",
                accepted=True,
                voice_state="estop",
                latency_ms=elapsed_ms,
                data={
                    "reason": receipt.reason,
                    "s0_latency_ms": receipt.latency_ms,
                    "wheel_currents_a": list(receipt.wheel_currents_a),
                    "servo_torques_zeroed": all(t == 0.0 for t in receipt.servo_torque_targets_nm),
                },
            )

        if action == "listen":
            doa = float(params.get("doa_deg", self._doa_deg)) % 360.0
            with self._lock:
                self._voice_state = "listening"
                self._doa_deg = doa
            elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
            return VoiceActionResult(
                action="listen",
                accepted=True,
                voice_state="listening",
                latency_ms=elapsed_ms,
                data={"doa_deg": doa},
            )

        if action == "speak":
            text = str(params.get("text", ""))
            self._reject_forbidden_payload_keys(action, params, model)
            with self._lock:
                self._voice_state = "speaking"
                self._last_utterance = text
            elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
            return VoiceActionResult(
                action="speak",
                accepted=True,
                voice_state="speaking",
                latency_ms=elapsed_ms,
                data={"text": text},
            )

        if action == "barge_in":
            with self._lock:
                self._voice_state = "listening"
                interrupted = self._last_utterance
                self._last_utterance = ""
            elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
            return VoiceActionResult(
                action="barge_in",
                accepted=True,
                voice_state="listening",
                latency_ms=elapsed_ms,
                data={"interrupted_text": interrupted},
            )

        if action == "delegate_to_vlm":
            self._reject_forbidden_payload_keys(action, params, model)
            instruction = str(params.get("instruction", "")).strip()
            if not instruction:
                raise ValueError("delegate_to_vlm requires a non-empty 'instruction' string")
            context = params.get("context")
            if context is not None:
                if not isinstance(context, dict):
                    raise ValueError("'context' must be a dict when provided")
                self._reject_forbidden_payload_keys(action, context, model)
            task_id = str(params.get("task_id") or f"vlm-{uuid.uuid4().hex[:12]}")
            request = VlmTaskRequest(
                task_id=task_id,
                instruction=instruction,
                source_model=model,
                created_monotonic_s=time.monotonic(),
                context=dict(context) if context is not None else {},
            )
            with self._lock:
                self._delegation_queue.append(request)
                self._voice_state = "thinking"
            status = self._vlm_planner.submit_task(request)
            elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
            return VoiceActionResult(
                action="delegate_to_vlm",
                accepted=True,
                voice_state=self.voice_state,
                latency_ms=elapsed_ms,
                data={
                    "task_id": status.task_id,
                    "state": status.state,
                    "summary": status.summary,
                },
            )

        if action == "query_vlm_status":
            task_id = str(params.get("task_id", "")).strip()
            if not task_id:
                raise ValueError("query_vlm_status requires 'task_id'")
            status = self._vlm_planner.get_task_status(task_id)
            elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
            return VoiceActionResult(
                action="query_vlm_status",
                accepted=True,
                voice_state=self.voice_state,
                latency_ms=elapsed_ms,
                data={
                    "task_id": status.task_id,
                    "state": status.state,
                    "instruction": status.instruction,
                    "summary": status.summary,
                },
            )

        # action == "cancel_vlm_task"
        task_id = str(params.get("task_id", "")).strip()
        if not task_id:
            raise ValueError("cancel_vlm_task requires 'task_id'")
        status = self._vlm_planner.cancel_task(task_id)
        with self._lock:
            self._voice_state = "idle"
        elapsed_ms = (time.perf_counter_ns() - t0_ns) / 1_000_000.0
        return VoiceActionResult(
            action="cancel_vlm_task",
            accepted=True,
            voice_state=self.voice_state,
            latency_ms=elapsed_ms,
            data={
                "task_id": status.task_id,
                "state": status.state,
                "summary": status.summary,
            },
        )

    async def handle_voice_action_async(
        self,
        action: str,
        payload: dict[str, Any] | None = None,
        *,
        source_model: str | None = None,
    ) -> VoiceActionResult:
        """Async wrapper for realtime WebSocket/WebRTC loops; estop executes immediately inline."""
        if action == "estop" or action not in ALLOWED_VOICE_ACTIONS:
            # Execute validation and E-STOP inline on the calling thread for < 1 ms latency.
            return self.handle_voice_action(action, payload, source_model=source_model)
        return await asyncio.to_thread(
            self.handle_voice_action, action, payload, source_model=source_model
        )

    def _reject_forbidden_payload_keys(
        self, action: str, mapping: dict[str, Any], source_model: str
    ) -> None:
        for key in mapping:
            if str(key).strip().lower() in _FORBIDDEN_DELEGATION_KEYS:
                self._record_violation(
                    source_model,
                    f"{action}:{key}",
                    "Attempted physical/S0 smuggling inside voice action payload",
                )
                raise PhysicalToolViolationError(
                    f"{action}:{key}",
                    source_model=source_model,
                    detail="Smuggling raw physical commands through voice payloads is forbidden.",
                )

    def _record_violation(self, source_model: str, attempted_action: str, detail: str) -> None:
        event = SecurityAuditEvent(
            timestamp_monotonic_ns=time.perf_counter_ns(),
            source_model=source_model,
            attempted_action=attempted_action,
            detail=detail,
        )
        with self._lock:
            self._audit_log.append(event)

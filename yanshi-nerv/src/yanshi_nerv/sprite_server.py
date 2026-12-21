"""Zero-CDN loopback HTTP server for S3 XLeRobot 720x720 Digital Sprite and E-STOP panel."""

from __future__ import annotations

import argparse
import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from yanshi_nerv.config import LanMtlsConfig
from yanshi_nerv.runtime_xlerobot import XLeRobotRuntimeS0

VALID_EXPRESSIONS: frozenset[str] = frozenset(
    {"idle", "listening", "thinking", "speaking", "estop", "overload"}
)

_STATIC_INDEX_PATH = Path(__file__).resolve().parent / "static" / "index.html"


class SpriteStateStore:
    """Thread-safe state store shared between HTTP handlers and S0 runtime."""

    def __init__(self, runtime: XLeRobotRuntimeS0) -> None:
        self.runtime = runtime
        self._lock = threading.RLock()
        self._expression: str = "idle"
        self._doa_deg: float = 0.0
        self._voice_state: str = "idle"
        self._subtitle: str = "NERV 2.0 S0 Ready"
        self._vlm_task: dict[str, Any] | None = None
        self._updated_at_ms: int = int(time.time() * 1000)

    def get_state(self) -> dict[str, Any]:
        s0 = self.runtime.snapshot_state()
        with self._lock:
            estop_active = bool(s0["estop_active"])
            expression = "estop" if estop_active else self._expression
            voice_state = "estop" if estop_active else self._voice_state
            return {
                "expression": expression,
                "doa_deg": round(self._doa_deg, 2),
                "voice_state": voice_state,
                "subtitle": self._subtitle,
                "vlm_task": dict(self._vlm_task) if self._vlm_task is not None else None,
                "sku_tier": s0["sku_tier"],
                "estop_active": estop_active,
                "estop_reason": s0["estop_reason"],
                "base": s0["base"],
                "servos": s0["servos"],
                "updated_at_ms": self._updated_at_ms,
            }

    def update_state(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise ValueError("State update payload must be a JSON object")

        with self._lock:
            if "expression" in payload:
                expr = str(payload["expression"]).strip().lower()
                if expr not in VALID_EXPRESSIONS:
                    raise ValueError(
                        f"Invalid expression '{expr}'. Must be one of {sorted(VALID_EXPRESSIONS)}"
                    )
                self._expression = expr

            if "doa_deg" in payload:
                raw_doa = payload["doa_deg"]
                if isinstance(raw_doa, bool) or not isinstance(raw_doa, (int, float)):
                    raise ValueError("doa_deg must be a numeric angle in degrees")
                self._doa_deg = float(raw_doa) % 360.0

            if "voice_state" in payload:
                self._voice_state = str(payload["voice_state"]).strip()

            if "subtitle" in payload:
                self._subtitle = str(payload["subtitle"])[:240]

            if "vlm_task" in payload:
                task = payload["vlm_task"]
                if task is not None and not isinstance(task, dict):
                    raise ValueError("vlm_task must be a JSON object or null")
                self._vlm_task = dict(task) if task is not None else None

            self._updated_at_ms = int(time.time() * 1000)
        return self.get_state()

    def trigger_estop(self, reason: str = "sprite_http_estop") -> dict[str, Any]:
        receipt = self.runtime.trigger_estop(reason=reason)
        with self._lock:
            self._expression = "estop"
            self._voice_state = "estop"
            self._subtitle = f"E-STOP LATCHED ({reason})"
            self._updated_at_ms = int(time.time() * 1000)
        return {
            "estop_active": True,
            "reason": receipt.reason,
            "latency_ms": receipt.latency_ms,
            "wheel_currents_a": list(receipt.wheel_currents_a),
            "servo_torques_zeroed": all(t == 0.0 for t in receipt.servo_torque_targets_nm),
            "updated_at_ms": self._updated_at_ms,
        }


class _SpriteHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        store: SpriteStateStore,
        html_bytes: bytes,
        *,
        quiet: bool = True,
    ) -> None:
        self.store = store
        self.html_bytes = html_bytes
        self.quiet = quiet
        super().__init__(server_address, _SpriteRequestHandler)


class _SpriteRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    @property
    def _sprite_server(self) -> _SpriteHTTPServer:
        return self.server  # type: ignore[return-value]

    def log_message(self, format: str, *args: object) -> None:  # noqa: A002
        if not self._sprite_server.quiet:
            super().log_message(format, *args)

    def _send_bytes(self, status: int, content_type: str, body: bytes) -> None:
        self.close_connection = True
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, status: int, payload: dict[str, Any]) -> None:
        encoded = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self._send_bytes(status, "application/json; charset=utf-8", encoded)

    def _read_json_body(self, *, allow_empty: bool = False) -> dict[str, Any]:
        raw_len = self.headers.get("Content-Length")
        if raw_len is None or int(raw_len) == 0:
            if allow_empty:
                return {}
            raise ValueError("Request body is empty")
        length = int(raw_len)
        if length > 1_048_576:
            raise ValueError("Request payload exceeds 1 MiB limit")
        raw = self.rfile.read(length)
        data = json.loads(raw.decode("utf-8"))
        if not isinstance(data, dict):
            raise ValueError("JSON body must be an object")
        return data

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path in ("/", "/sprite"):
            self._send_bytes(
                HTTPStatus.OK,
                "text/html; charset=utf-8",
                self._sprite_server.html_bytes,
            )
            return
        if path == "/api/state":
            self._send_json(HTTPStatus.OK, self._sprite_server.store.get_state())
            return
        if path == "/healthz":
            self._send_json(
                HTTPStatus.OK,
                {
                    "status": "ok",
                    "estop_active": self._sprite_server.store.runtime.is_estop_active,
                },
            )
            return
        self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found", "path": path})

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path == "/api/state":
            try:
                body = self._read_json_body(allow_empty=False)
                updated = self._sprite_server.store.update_state(body)
            except (ValueError, json.JSONDecodeError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return
            self._send_json(HTTPStatus.OK, updated)
            return

        if path == "/api/estop":
            try:
                body = self._read_json_body(allow_empty=True)
            except (ValueError, json.JSONDecodeError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return
            reason = str(body.get("reason") or "sprite_http_estop")
            result = self._sprite_server.store.trigger_estop(reason=reason)
            self._send_json(HTTPStatus.OK, result)
            return

        self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found", "path": path})


class SpriteServerHandle:
    """Lifecycle wrapper around the Digital Sprite HTTP/HTTPS server."""

    def __init__(
        self,
        httpd: _SpriteHTTPServer,
        runtime: XLeRobotRuntimeS0,
        mtls_config: LanMtlsConfig,
    ) -> None:
        self._httpd = httpd
        self.runtime = runtime
        self.mtls_config = mtls_config
        self._thread: threading.Thread | None = None

    @property
    def host(self) -> str:
        return str(self._httpd.server_address[0])

    @property
    def port(self) -> int:
        return int(self._httpd.server_address[1])

    @property
    def server_address(self) -> tuple[str, int]:
        return (self.host, self.port)

    @property
    def base_url(self) -> str:
        scheme = "https" if self.mtls_config.tls_enabled else "http"
        host_fmt = f"[{self.host}]" if ":" in self.host else self.host
        return f"{scheme}://{host_fmt}:{self.port}"

    def start(self) -> "SpriteServerHandle":
        if self._thread is not None and self._thread.is_alive():
            return self
        self._thread = threading.Thread(
            target=self._httpd.serve_forever,
            kwargs={"poll_interval": 0.02},
            name=f"yanshi-sprite-{self.port}",
            daemon=True,
        )
        self._thread.start()
        return self

    def serve_forever(self) -> None:
        self._httpd.serve_forever(poll_interval=0.1)

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def __enter__(self) -> "SpriteServerHandle":
        return self.start()

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.stop()


def create_sprite_server(
    host: str = "127.0.0.1",
    port: int = 0,
    *,
    runtime: XLeRobotRuntimeS0 | None = None,
    mtls_config: LanMtlsConfig | None = None,
    quiet: bool = True,
) -> SpriteServerHandle:
    """Create a zero-CDN Digital Sprite HTTP server enforcing LAN mTLS on non-loopback binds."""
    resolved_mtls = mtls_config or LanMtlsConfig(bind_host=host, port=port)
    resolved_mtls.validate()

    s0 = runtime or XLeRobotRuntimeS0()
    store = SpriteStateStore(s0)
    html_bytes = _STATIC_INDEX_PATH.read_bytes()

    httpd = _SpriteHTTPServer(
        (resolved_mtls.bind_host, resolved_mtls.port),
        store=store,
        html_bytes=html_bytes,
        quiet=quiet,
    )
    ssl_ctx = resolved_mtls.build_ssl_context()
    if ssl_ctx is not None:
        httpd.socket = ssl_ctx.wrap_socket(httpd.socket, server_side=True)

    return SpriteServerHandle(httpd=httpd, runtime=s0, mtls_config=resolved_mtls)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="S3 XLeRobot Zero-CDN 720x720 Digital Sprite local server"
    )
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8170, help="Bind port (default: 8170)")
    parser.add_argument("--cert", default=None, help="TLS server cert path (required off-loopback)")
    parser.add_argument("--key", default=None, help="TLS server key path (required off-loopback)")
    parser.add_argument("--ca", default=None, help="Client CA cert path (required off-loopback)")
    args = parser.parse_args(argv)

    mtls = LanMtlsConfig(
        bind_host=args.host,
        port=args.port,
        cert_path=args.cert,
        key_path=args.key,
        ca_cert_path=args.ca,
    )
    handle = create_sprite_server(mtls_config=mtls, quiet=False)
    print(f"yanshi-nerv Digital Sprite listening at {handle.base_url}/sprite")
    try:
        handle.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        handle.stop()


if __name__ == "__main__":
    main()

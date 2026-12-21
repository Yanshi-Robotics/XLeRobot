"""Integration tests for zero-CDN 720x720 Digital Sprite loopback HTTP server."""

from __future__ import annotations

import json
import urllib.error
import urllib.request

import pytest

from yanshi_nerv.config import LanMtlsSecurityError
from yanshi_nerv.runtime_xlerobot import XLeRobotRuntimeS0
from yanshi_nerv.sprite_server import create_sprite_server

# Direct loopback opener that bypasses any environment proxy variables.
_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _http_request(
    url: str, *, method: str = "GET", json_body: dict[str, object] | None = None
) -> tuple[int, str, bytes]:
    data = json.dumps(json_body).encode("utf-8") if json_body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with _NO_PROXY_OPENER.open(req, timeout=5.0) as resp:
        return resp.status, resp.headers.get("Content-Type", ""), resp.read()


def test_sprite_html_zero_cdn_and_720x720_svg() -> None:
    with create_sprite_server(host="127.0.0.1", port=0) as srv:
        status, ctype, raw = _http_request(f"{srv.base_url}/sprite")
        assert status == 200
        assert "text/html" in ctype
        html = raw.decode("utf-8")

        # 720x720 SVG sprite face, XVF3800 DOA ring, and big red E-STOP button
        assert 'viewBox="0 0 720 720"' in html
        assert "xvf3800-doa-ring" in html
        assert "estop-btn" in html
        assert "/api/estop" in html

        # Zero external CDN or remote asset references
        lower = html.lower()
        for forbidden_cdn in (
            "https://cdn",
            "http://cdn",
            "unpkg.com",
            "jsdelivr.net",
            "fonts.googleapis.com",
            "cdnjs.cloudflare.com",
        ):
            assert forbidden_cdn not in lower


def test_sprite_api_state_and_estop_roundtrip() -> None:
    runtime = XLeRobotRuntimeS0()
    runtime.command_base_velocity(0.3, 0.2, dt_s=0.4, left_current_a=1.6, right_current_a=1.8)
    runtime.command_servo_torques({sid: 1.4 for sid in range(1, 15)})

    with create_sprite_server(host="127.0.0.1", port=0, runtime=runtime) as srv:
        # GET /api/state
        status, _, raw = _http_request(f"{srv.base_url}/api/state")
        assert status == 200
        state = json.loads(raw)
        assert state["estop_active"] is False
        assert state["expression"] == "idle"
        assert state["servos"]["count"] == 14

        # POST /api/state updates expression, XVF3800 DOA angle, and subtitle
        status, _, raw = _http_request(
            f"{srv.base_url}/api/state",
            method="POST",
            json_body={
                "expression": "listening",
                "doa_deg": 247.5,
                "voice_state": "listening",
                "subtitle": "Heard user at 247.5 deg",
            },
        )
        assert status == 200
        updated = json.loads(raw)
        assert updated["expression"] == "listening"
        assert updated["doa_deg"] == pytest.approx(247.5)
        assert updated["subtitle"] == "Heard user at 247.5 deg"

        # Invalid expression returns 400
        req_bad = urllib.request.Request(
            f"{srv.base_url}/api/state",
            data=json.dumps({"expression": "unsupported_mood"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(urllib.error.HTTPError) as err:
            _NO_PROXY_OPENER.open(req_bad, timeout=5.0)
        assert err.value.code == 400

        # POST /api/estop triggers sub-ms S0 E-STOP and zeroes all actuators
        status, _, raw = _http_request(
            f"{srv.base_url}/api/estop",
            method="POST",
            json_body={"reason": "mobile_remote_estop"},
        )
        assert status == 200
        estop_resp = json.loads(raw)
        assert estop_resp["estop_active"] is True
        assert estop_resp["latency_ms"] < 1.0
        assert estop_resp["wheel_currents_a"] == [0.0, 0.0]
        assert estop_resp["servo_torques_zeroed"] is True
        assert runtime.is_estop_active is True

        # State endpoint cannot override estop_active/expression while S0 is latched
        status, _, raw = _http_request(
            f"{srv.base_url}/api/state",
            method="POST",
            json_body={"expression": "idle", "estop_active": False},
        )
        assert status == 200
        forced = json.loads(raw)
        assert forced["estop_active"] is True
        assert forced["expression"] == "estop"


def test_sprite_server_rejects_non_loopback_without_mtls() -> None:
    with pytest.raises(LanMtlsSecurityError):
        create_sprite_server(host="0.0.0.0", port=0)

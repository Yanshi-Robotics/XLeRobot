# yanshi-nerv

Zero-ROS, zero-2D-LiDAR NERV 2.0 runtime (`S0` safety kernel, `INC-1130` voice front-end isolation bridge, and zero-CDN `720x720` Digital Sprite local HTTP server) for **S3 · XLeRobot** (`Lite` / `Max` / `Ultra`).

## Architecture & Safety Invariants

- **XLeRobot 0.4.0 Kinematics**: Differential-drive `DDSM115` hub motors (`wheel_track = 0.31272 m`, `wheel_radius = 0.05035 m`).
- **Newsmy P7 Power Protection**: Linear soft-acceleration limit (`0.8 m/s^2`) and per-wheel current clamping (`2.5 A`) prevent battery pack over-current brownouts.
- **14-Servo `ST-3215-C018` Thermal & Torque Guard**: Monitors all 14 dual-arm + pan/tilt head servos; sustained load above `80%` of rated stall torque (`2.94 N*m`, threshold `2.352 N*m`) for `2.0 s` automatically trips protection and zeroes torque targets.
- **Sub-Millisecond Atomic E-STOP**: `trigger_estop()` latches in `< 1 ms`, zeroes all wheel and servo torque targets immediately, and requires explicit `reset_estop(operator_confirmed=True)`.
- **Strict Voice Isolation (`INC-1130`)**: Realtime voice front-ends (`gpt-realtime`, `gemini-live`) are restricted exclusively to thin-front-end actions (`listen`, `speak`, `barge_in`, `estop`, `delegate_to_vlm`, `query_vlm_status`, `cancel_vlm_task`). Any direct physical or visual ReAct tool call raises `PhysicalToolViolationError` and never reaches `S0`.
- **LAN mTLS Guard**: Loopback binds (`127.0.0.1`, `::1`, `localhost`) run locally; non-loopback binds are rejected unless valid TLS server certificate, private key, and client CA certificate paths exist on disk with mutual TLS enabled.
- **Zero-CDN Digital Sprite Server (`127.0.0.1:8170`)**: Serves `/sprite` (720×720 square SVG face, `XVF3800` DOA angle ring, responsive mobile remote panel, and red E-STOP button) plus `/api/state` and `/api/estop`.

## Quick Start

```bash
python3 -m pytest -v
python3 -m yanshi_nerv.sprite_server --host 127.0.0.1 --port 8170
```

## License & Governance

Part of `Yanshi-Robotics/XLeRobot`, distributed under upstream `Apache-2.0` together with repository `NOTICE.md` and `NO_CLAUDE.md`.

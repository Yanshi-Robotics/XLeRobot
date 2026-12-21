# NOTICE & Upstream Attribution

This repository (`Yanshi-Robotics/XLeRobot`) is a direct fork and hardware/software extension of the open-source **[XLeRobot](https://github.com/Vector-Wangel/XLeRobot)** project created by **Vector Wang** and the **XLeRobot open-source community**.

## Upstream License Preservation
- All upstream source code, CAD designs, documentation, and assets inherited from `Vector-Wangel/XLeRobot` (baseline `b017b5e6354bd9f61f4247a920c72622ca0aade0`, 0.4.0 kinematics) remain licensed under their original **Apache License, Version 2.0** (`LICENSE`).
- All original copyright notices, attribution headers, and license terms from Vector Wang and upstream contributors are preserved intact without alteration.

## Yanshi Robotics Extensions (Isolated Directories)
To keep upstream merges clean and maintain 100% compatibility with XLeRobot 0.4.0 kinematics and data pipelines, Yanshi Robotics additions live inside dedicated extension directories:
- `yanshi-hardware/`: Self-designed IKEA RÅSKOG suspension subframe (JLC Sheet-Metal v3 + Waveshare DDSM115 + UGV Suspension A), Orbbec Gemini 335 / D435i mounts, front +15° 4inch HDMI LCD (C) sprite screen symmetric neck collar, and 11 pure binary STL print plates.
- `yanshi-nerv/`: Zero-ROS NERV 2.0 runtime bridge (`S2 VLM/RUA × S1 VLA/WAM × S0`), `INC-1130` realtime voice front-end isolation, and local `:8170/sprite` digital sprite interface.

See `NO_CLAUDE.md` for additional TDM opt-out and non-endorsement terms applicable to Yanshi Robotics original additions to the maximum extent permitted by law.

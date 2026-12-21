# `yanshi-hardware` — XLeRobot Hardware Extensions

> **Upstream Attribution**: This repository is a direct fork of **[`Vector-Wangel/XLeRobot`](https://github.com/Vector-Wangel/XLeRobot)**, created by **Vector Wang and the XLeRobot open-source community**, licensed under **Apache-2.0**. All original 0.4.0 arm kinematics, SO-101 arm geometry, and upstream licenses remain intact. Everything inside `yanshi-hardware/` is an additive hardware extension that stays 100% compatible with XLeRobot 0.4.0 kinematics and data pipelines.

## What This Extension Adds

`yanshi-hardware/` packages the parametric metal CAD and pure binary `.stl` print plates used across **`XLeRobot Lite`**, **`XLeRobot Max`**, and **`XLeRobot Ultra`** on the IKEA RÅSKOG (`450 × 350 × 770 mm`, Ø19 mm bottom tube `Z_c = 71.5 mm`) platform:

- **JLC Sheet-Metal v3 Suspension Subframe** (`jlc-sheet-metal-v3/`): Replaces multi-setup CNC blocks with 3 laser-cut / single-bend sheet-metal parts (`4 mm + 6 mm` 5052 Al laminated slide plates with `±8 mm` M5 preload slots and `2× M3` tack screws + `3.0 mm` 304 single-bend 90° L-brackets for DIN 3015-1 Group 3 pipe clamps and 2040 rails), preserving `SUSP_DATUM_X = ±112.0 mm` and `312.72 mm` wheel track for dual `Waveshare DDSM115` + `UGV Suspension (A)` units.
- **Upper-Body & Electronics Printable Mounts** (`print-stl/`): Adds 8 parametric B-Rep mounts (30-min first-print tolerance coupon, Orbbec Gemini 335 & Intel RealSense D435i 0.4.0 tilt adapters, symmetric front `+15°` 4"C / rear 5"H neck collar, Seeed ReSpeaker XVF3800 tray & fallback upper-neck shelf, Ø22 mm 20A E-stop bracket, and ventilated RDK X5 8GB tray cradle) packed alongside verified upstream STLs into **11 pure binary `.stl` plates** for `256 × 256` printers (`≤ 242 × 242 × 242 mm` safe box, zero `.3mf` and zero `.gcode`).

## Directory Index

| Path | Contents |
| --- | --- |
| `jlc-sheet-metal-v3/build_jlc_v3.py` | CadQuery builder exporting `.step` and unfolded 2D `.dxf` files for all 3 JLC metal parts |
| `jlc-sheet-metal-v3/exports/` | Generated `.step`, 2D `.dxf`, and `jlc_v3_manifest.json` |
| `jlc-sheet-metal-v3/JLC-ORDER-GUIDE.md` | Step-by-step Chinese ordering guide for JLC laser cutting / bending, companion hardware, and 10 mm CNC fallback |
| `print-stl/build_upper_stl_pack.py` | CadQuery builder for all 8 custom parts + 11-plate pure binary `.stl` packer |
| `print-stl/00-first-print-30min-tolerance-coupon/` | 30-minute first-print calibration card (`78 × 48 × 8 mm`) |
| `print-stl/original/` & `print-stl/step/` | Individual binary `.stl` meshes and B-Rep `.step` sources for the 8 custom mounts |
| `print-stl/plate/` | 11 ready-to-slice pure binary `.stl` plates (`plate_01_calibration_and_gauges.stl` .. `plate_11_hri_screen_and_audio.stl`) |
| `print-stl/PRINT-GUIDE.md` | Complete 11-plate PETG + TPU 95A print matrix and tolerance verification instructions |
| `verify_cad.py` | Automated B-Rep & mesh verifier (watertightness, `Z = 0` bed contact, `242³` safe box, OpenCASCADE wall-thickness ray probes, zero `.3mf`/`.gcode`) |
| `cad_verification_report.json` | Machine-readable output produced by `verify_cad.py` |

## Rebuild & Verify

Requires Python with `cadquery`, `OCP`, and `numpy`:

```bash
python3 jlc-sheet-metal-v3/build_jlc_v3.py
python3 print-stl/build_upper_stl_pack.py
python3 verify_cad.py
```

`verify_cad.py` exits `0` only when every `.step`, `.dxf`, and `.stl` passes all manifold, bed-contact, bounding-box, and OpenCASCADE wall-thickness checks.

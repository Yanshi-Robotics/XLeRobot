#!/usr/bin/env python3
"""Parametric CadQuery builder for XLeRobot JLC Sheet-Metal v3 Subframe Parts.

Builds all 3 JLC laser-cut / single-bend sheet-metal parts aligned to the
IKEA RASKOG 205.867.88 (450x350x770 mm, OD 19 mm bottom tube Z_c=71.5 mm)
Inline H-Subframe (SUSP_DATUM_X = +/-112.0 mm, wheel track = 312.72 mm):

  1. jlc_v3_slide_plate_outer_4mm_5052.{step,dxf}
     - 4.0 mm 5052-H32 Al outer web (84x68 mm), +/-8 mm M5 preload slots,
       4x M5 mounting holes for UGV Suspension (A), 2x M3 90-deg countersunk
       tack holes, bottom R=10 mm motor-wire arch.
  2. jlc_v3_slide_plate_inner_6mm_5052.{step,dxf}
     - 6.0 mm 5052-H32 Al inner backing plate (84x68 mm), matching +/-8 mm M5
       preload slots, 4x anti-spin DIN 934 M5 hex-nut pockets, 2x M3 tap-pilot
       tack holes (stacks with outer 4 mm plate to exact 10.0 mm).
  3. jlc_v3_clamp_l_bracket_3mm_304.{step,dxf}
     - 3.0 mm 304 stainless steel single-bend 90-deg L-bracket (R_in=3.0 mm,
       R_out=6.0 mm), 2x M6 adjustment slots for DIN 3015-1 Group 3 pipe clamp
       (33.0 mm pitch) + 4x M5 adjustment slots for 2040 dual T-slots (20.0 mm
       pitch). DXF is the exact K=0.44 unfolded 2D flat pattern.

Exports identical .step, 2D .dxf, and jlc_v3_manifest.json into BOTH:
  - yanshi-hardware/jlc-sheet-metal-v3/exports/
  - <season-root>/01-硬件与打印件/DDSM115-connector/jlc-v3/ (when present or via
    XLEROBOT_JLC_MIRROR_DIR env override)
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import sys
from pathlib import Path

sys.dont_write_bytecode = True

import cadquery as cq


# ==============================================================================
# Paths (relative, zero hardcoded private user paths)
# ==============================================================================
SCRIPT_DIR = Path(__file__).resolve().parent
LOCAL_EXPORT_DIR = SCRIPT_DIR / "exports"

# Repo layout: <S3-XLeRobot>/02-开源代码/XLeRobot/yanshi-hardware/jlc-sheet-metal-v3/
SEASON_ROOT = SCRIPT_DIR.parents[3] if len(SCRIPT_DIR.parents) >= 4 else SCRIPT_DIR
DEFAULT_MIRROR_DIR = SEASON_ROOT / "01-硬件与打印件" / "DDSM115-connector" / "jlc-v3"
MIRROR_ENV = os.environ.get("XLEROBOT_JLC_MIRROR_DIR")
MIRROR_EXPORT_DIR = Path(MIRROR_ENV) if MIRROR_ENV else DEFAULT_MIRROR_DIR


# ==============================================================================
# SSOT Mechanical Parameters (mm)
# ==============================================================================
SSOT = {
    "cart_outer_xyz_mm": [450.0, 350.0, 770.0],
    "tube_od_mm": 19.0,
    "tube_center_z_mm": 71.5,
    "susp_datum_x_mm": 112.0,
    "rail_outer_x_mm": 102.0,
    "wheel_track_mm": 312.72,
    # Laminated slide plate (4 mm + 6 mm = 10 mm total -> rail 102 + 10 = 112 mm)
    "plate_w_mm": 84.0,
    "plate_h_mm": 68.0,
    "plate_outer_t_mm": 4.0,
    "plate_inner_t_mm": 6.0,
    "plate_corner_r_mm": 4.0,
    "wire_arch_r_mm": 10.0,
    "m5_slot_x_mm": 34.0,
    "m5_slot_w_mm": 5.5,
    "m5_slot_cc_mm": 36.0,       # 20 mm 2040 pitch + +/-8 mm vertical preload travel
    "m5_slot_total_mm": 41.5,    # 36.0 + 5.5
    "susp_m5_x_mm": 16.0,        # 32.0 mm horizontal pitch
    "susp_m5_y_mm": 10.0,        # 20.0 mm vertical pitch
    "susp_m5_clear_d_mm": 5.3,
    "susp_m5_hex_af_mm": 8.3,    # DIN 934 M5 nut (8.0 AF) anti-spin pocket
    "m3_tack_ys_mm": [0.0, 24.0],
    "m3_clear_d_mm": 3.4,
    "m3_csk_top_d_mm": 6.4,      # 90-deg flush countersink (DIN 7991 M3)
    "m3_tap_pilot_d_mm": 2.5,    # M3x0.5 tap drill
    # 3.0 mm 304 single-bend 90-deg L-bracket
    "bracket_t_mm": 3.0,
    "bracket_r_in_mm": 3.0,
    "bracket_r_out_mm": 6.0,
    "bracket_k_factor": 0.44,    # 304 SS air-bend R/t = 1.0
    "bracket_w_mm": 76.0,        # Width along bend line (Y axis)
    "bracket_leg_clamp_mm": 44.0,  # Horizontal flange for DIN 3015-1 Group 3
    "bracket_leg_rail_mm": 48.0,   # Vertical flange for 2040 dual T-slots
    "bracket_corner_r_mm": 3.0,
    "clamp_m6_x_mm": 24.0,
    "clamp_m6_pitch_y_mm": 33.0,   # DIN 3015-1 Group 3 standard M6 bolt spacing
    "clamp_m6_slot_w_mm": 6.6,
    "clamp_m6_slot_cc_mm": 12.0,   # +/-6.0 mm tube-span adjustment
    "rail_m5_zs_mm": [16.0, 36.0], # 20.0 mm 2040 dual T-slot vertical pitch
    "rail_m5_y_offset_mm": 18.0,
    "rail_m5_slot_w_mm": 5.5,
    "rail_m5_slot_cc_mm": 14.0,    # +/-7.0 mm longitudinal adjustment
}

DENSITY_5052_G_CM3 = 2.68
DENSITY_304_G_CM3 = 7.93


# ==============================================================================
# Helpers
# ==============================================================================
def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ensure_single_valid(shape, name: str) -> cq.Solid:
    solids = shape.val().Solids() if isinstance(shape, cq.Workplane) else shape.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"{name}: expected 1 solid, got {len(solids)}")
    solid = solids[0].clean()
    if not solid.isValid():
        raise RuntimeError(f"{name}: invalid B-Rep solid")
    if solid.Volume() <= 0.0:
        raise RuntimeError(f"{name}: non-positive volume {solid.Volume()}")
    return solid


def lay_flat_z0(solid: cq.Solid) -> cq.Solid:
    bb = solid.BoundingBox()
    return solid.translate((-bb.xmin, -bb.ymin, -bb.zmin))


def export_2d_dxf_from_bottom_face(flat_solid: cq.Solid, out_dxf: Path) -> None:
    """Export a clean 2D DXF profile from the Z=0 planar face of a flat solid."""
    grounded = lay_flat_z0(flat_solid)
    # Extract exact Z=0 planar face(s) and translate cleanly onto Z=0 plane
    z0_faces = []
    for f in grounded.Faces():
        if f.geomType() == "PLANE":
            n = f.normalAt()
            if abs(abs(n.z) - 1.0) < 1e-3 and abs(f.BoundingBox().zmin) < 0.05 and abs(f.BoundingBox().zmax) < 0.05:
                z0_faces.append(f)
    if not z0_faces:
        raise RuntimeError(f"No Z=0 planar face found for DXF projection: {out_dxf.name}")

    # Collect unique wires projected to Z=0 so laser cutters receive zero double paths
    wires = []
    for f in z0_faces:
        for w in f.Wires():
            wires.append(w)
    comp = cq.Compound.makeCompound(wires)
    out_dxf.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(comp, str(out_dxf), exportType="DXF")

    # Sanity-check generated DXF
    txt = out_dxf.read_text(encoding="utf-8", errors="ignore")
    if len(txt) < 200 or "ENTITIES" not in txt or "EOF" not in txt:
        raise RuntimeError(f"Generated DXF appears invalid or empty: {out_dxf}")


def make_corner_round_cutter(cx: float, cy: float, r: float, sx: float, sy: float, z0: float, height: float) -> cq.Solid:
    """Build a 3D prism that rounds an outer corner at (cx, cy) with radius r.
    (sx, sy) in {-1, +1}^2 points INWARD from the corner toward the fillet center.
    """
    arc_cx = cx + sx * r
    arc_cy = cy + sy * r
    # Corner square covering [cx, arc_cx] x [cy, arc_cy] expanded slightly outward
    x0 = min(cx, arc_cx) - (0.5 if sx > 0 else 0.0)
    x1 = max(cx, arc_cx) + (0.5 if sx < 0 else 0.0)
    y0 = min(cy, arc_cy) - (0.5 if sy > 0 else 0.0)
    y1 = max(cy, arc_cy) + (0.5 if sy < 0 else 0.0)
    sq = cq.Solid.makeBox(x1 - x0, y1 - y0, height, cq.Vector(x0, y0, z0))
    cyl = cq.Solid.makeCylinder(r, height + 2.0, cq.Vector(arc_cx, arc_cy, z0 - 1.0), cq.Vector(0, 0, 1))
    return sq.cut(cyl).Solids()[0]


# ==============================================================================
# Part 1: 4.0 mm 5052-H32 Al Outer Slide Plate (qty 2)
# ==============================================================================
def build_slide_plate_outer_4mm() -> cq.Solid:
    w = SSOT["plate_w_mm"]
    h = SSOT["plate_h_mm"]
    t = SSOT["plate_outer_t_mm"]
    r_c = SSOT["plate_corner_r_mm"]

    wp = (
        cq.Workplane("XY")
        .rect(w, h)
        .extrude(t)
        .edges("|Z")
        .fillet(r_c)
    )

    # Bottom-center motor-wire clearance arch (R = 10 mm at Y = -34)
    arch = cq.Solid.makeCylinder(
        SSOT["wire_arch_r_mm"], t + 2.0,
        cq.Vector(0.0, -h / 2.0, -1.0), cq.Vector(0, 0, 1),
    )
    wp = wp.cut(cq.Workplane(obj=arch))

    # 2x continuous vertical M5 preload slots (+/-8 mm vertical travel + 20 mm 2040 pitch)
    for sx in (-SSOT["m5_slot_x_mm"], SSOT["m5_slot_x_mm"]):
        slot_cut = (
            cq.Workplane("XY")
            .workplane(offset=-1.0)
            .center(sx, 0.0)
            .slot2D(SSOT["m5_slot_total_mm"], SSOT["m5_slot_w_mm"], 90.0)
            .extrude(t + 2.0)
        )
        wp = wp.cut(slot_cut)

    # 4x M5 through-holes for UGV Suspension (A) mounting block
    m5_r = SSOT["susp_m5_clear_d_mm"] / 2.0
    for sx in (-SSOT["susp_m5_x_mm"], SSOT["susp_m5_x_mm"]):
        for sy in (-SSOT["susp_m5_y_mm"], SSOT["susp_m5_y_mm"]):
            cyl = cq.Solid.makeCylinder(m5_r, t + 2.0, cq.Vector(sx, sy, -1.0), cq.Vector(0, 0, 1))
            wp = wp.cut(cq.Workplane(obj=cyl))

    # 2x M3 90-deg countersunk tack holes on +Z outer face (DIN 7991 M3x8 flathead)
    m3_r = SSOT["m3_clear_d_mm"] / 2.0
    csk_r = SSOT["m3_csk_top_d_mm"] / 2.0
    csk_depth = csk_r - m3_r  # 1.50 mm for 90-deg cone
    over = 0.2
    for ty in SSOT["m3_tack_ys_mm"]:
        thru = cq.Solid.makeCylinder(m3_r, t + 2.0, cq.Vector(0.0, ty, -1.0), cq.Vector(0, 0, 1))
        cone = cq.Solid.makeCone(
            m3_r,
            csk_r + over,
            csk_depth + over,
            cq.Vector(0.0, ty, t - csk_depth),
            cq.Vector(0, 0, 1),
        )
        wp = wp.cut(cq.Workplane(obj=thru)).cut(cq.Workplane(obj=cone))

    return lay_flat_z0(ensure_single_valid(wp, "jlc_v3_slide_plate_outer_4mm_5052"))


# ==============================================================================
# Part 2: 6.0 mm 5052-H32 Al Inner Backing Plate (qty 2)
# ==============================================================================
def build_slide_plate_inner_6mm() -> cq.Solid:
    w = SSOT["plate_w_mm"]
    h = SSOT["plate_h_mm"]
    t = SSOT["plate_inner_t_mm"]
    r_c = SSOT["plate_corner_r_mm"]

    wp = (
        cq.Workplane("XY")
        .rect(w, h)
        .extrude(t)
        .edges("|Z")
        .fillet(r_c)
    )

    # Matching bottom-center motor-wire clearance arch
    arch = cq.Solid.makeCylinder(
        SSOT["wire_arch_r_mm"], t + 2.0,
        cq.Vector(0.0, -h / 2.0, -1.0), cq.Vector(0, 0, 1),
    )
    wp = wp.cut(cq.Workplane(obj=arch))

    # Matching 2x continuous vertical M5 preload slots
    for sx in (-SSOT["m5_slot_x_mm"], SSOT["m5_slot_x_mm"]):
        slot_cut = (
            cq.Workplane("XY")
            .workplane(offset=-1.0)
            .center(sx, 0.0)
            .slot2D(SSOT["m5_slot_total_mm"], SSOT["m5_slot_w_mm"], 90.0)
            .extrude(t + 2.0)
        )
        wp = wp.cut(slot_cut)

    # 4x through anti-spin hex-nut pockets for DIN 934 M5 nuts (8.3 mm AF -> zero CNC blind milling!)
    hex_circ_d = SSOT["susp_m5_hex_af_mm"] / math.cos(math.radians(30.0))
    for sx in (-SSOT["susp_m5_x_mm"], SSOT["susp_m5_x_mm"]):
        for sy in (-SSOT["susp_m5_y_mm"], SSOT["susp_m5_y_mm"]):
            hx = (
                cq.Workplane("XY")
                .workplane(offset=-1.0)
                .center(sx, sy)
                .polygon(6, hex_circ_d)
                .extrude(t + 2.0)
            )
            wp = wp.cut(hx)

    # 2x M3x0.5 tap-pilot through-holes (OD 2.5 mm, tapped M3 by JLC)
    tap_r = SSOT["m3_tap_pilot_d_mm"] / 2.0
    for ty in SSOT["m3_tack_ys_mm"]:
        cyl = cq.Solid.makeCylinder(tap_r, t + 2.0, cq.Vector(0.0, ty, -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=cyl))

    return lay_flat_z0(ensure_single_valid(wp, "jlc_v3_slide_plate_inner_6mm_5052"))


# ==============================================================================
# Part 3: 3.0 mm 304 Stainless Single-Bend 90-deg L-Bracket (qty 4)
# ==============================================================================
def build_clamp_l_bracket_3mm() -> tuple[cq.Solid, cq.Solid]:
    """Return (bent_3d_solid, flat_pattern_2d_solid) for the 3.0 mm 304 L-bracket."""
    t = SSOT["bracket_t_mm"]
    r_in = SSOT["bracket_r_in_mm"]
    r_out = SSOT["bracket_r_out_mm"]
    w = SSOT["bracket_w_mm"]
    leg_c = SSOT["bracket_leg_clamp_mm"]
    leg_r = SSOT["bracket_leg_rail_mm"]
    rc = SSOT["bracket_corner_r_mm"]

    # 1) Exact constant-thickness L cross-section in XY (u=X_clamp, v=Z_rail), extruded +Z by w
    s45 = math.sqrt(0.5)
    in_mid = (r_out - r_in * s45, r_out - r_in * s45)
    out_mid = (r_out - r_out * s45, r_out - r_out * s45)

    prof = (
        cq.Workplane("XY")
        .moveTo(r_out, 0.0)
        .lineTo(leg_c, 0.0)
        .lineTo(leg_c, t)
        .lineTo(r_out, t)
        .threePointArc(in_mid, (t, r_out))
        .lineTo(t, leg_r)
        .lineTo(0.0, leg_r)
        .lineTo(0.0, r_out)
        .threePointArc(out_mid, (r_out, 0.0))
        .close()
        .extrude(w)
    )
    # Rotate +90 deg around X -> (u, v, z_ext) becomes (u, -z_ext, v); shift to [0, leg_c] x [0, w] x [0, leg_r]
    bent = lay_flat_z0(ensure_single_valid(prof, "l_bracket_raw").rotate((0, 0, 0), (1, 0, 0), 90.0))
    wp = cq.Workplane(obj=bent)

    # Round the 2 free outer corners on horizontal clamp flange (X=leg_c, Y=0 & Y=w)
    for cy, sy in ((0.0, 1.0), (w, -1.0)):
        c = make_corner_round_cutter(leg_c, cy, rc, -1.0, sy, -1.0, t + 2.0)
        wp = wp.cut(cq.Workplane(obj=c))

    # Round the 2 free outer corners on vertical 2040 flange (Z=leg_r, Y=0 & Y=w)
    for cy, sy in ((0.0, 1.0), (w, -1.0)):
        # Build corner cutter in YZ then extrude along X in [-1, t+1]
        arc_y = cy + sy * rc
        arc_z = leg_r - rc
        y0 = min(cy, arc_y) - (0.5 if sy > 0 else 0.0)
        y1 = max(cy, arc_y) + (0.5 if sy < 0 else 0.0)
        z0 = arc_z
        z1 = leg_r + 0.5
        sq = cq.Solid.makeBox(t + 2.0, y1 - y0, z1 - z0, cq.Vector(-1.0, y0, z0))
        cyl = cq.Solid.makeCylinder(rc, t + 4.0, cq.Vector(-2.0, arc_y, arc_z), cq.Vector(1, 0, 0))
        wp = wp.cut(cq.Workplane(obj=sq.cut(cyl).Solids()[0]))

    # 2x M6 adjustment slots on horizontal flange (Z in [0, 3]) for DIN 3015-1 Group 3 clamp (33 mm pitch)
    m6_len = SSOT["clamp_m6_slot_cc_mm"] + SSOT["clamp_m6_slot_w_mm"]
    y_mid = w / 2.0
    for dy in (-SSOT["clamp_m6_pitch_y_mm"] / 2.0, SSOT["clamp_m6_pitch_y_mm"] / 2.0):
        m6_cut = (
            cq.Workplane("XY")
            .workplane(offset=-1.0)
            .center(SSOT["clamp_m6_x_mm"], y_mid + dy)
            .slot2D(m6_len, SSOT["clamp_m6_slot_w_mm"], 90.0)
            .extrude(t + 2.0)
        )
        wp = wp.cut(m6_cut)

    # 4x M5 adjustment slots on vertical flange (X in [0, 3]) for 2040 dual T-slots (20 mm pitch)
    m5_len = SSOT["rail_m5_slot_cc_mm"] + SSOT["rail_m5_slot_w_mm"]
    for sz in SSOT["rail_m5_zs_mm"]:
        for dy in (-SSOT["rail_m5_y_offset_mm"], SSOT["rail_m5_y_offset_mm"]):
            m5_cut = (
                cq.Workplane("YZ")
                .workplane(offset=-1.0)
                .center(y_mid + dy, sz)
                .slot2D(m5_len, SSOT["rail_m5_slot_w_mm"], 0.0)
                .extrude(t + 2.0)
            )
            wp = wp.cut(m5_cut)

    bent_solid = lay_flat_z0(ensure_single_valid(wp, "jlc_v3_clamp_l_bracket_3mm_304"))

    # 2) Exact unfolded 2D flat pattern using K = 0.44 for 304 SS air bending (R/t = 1.0)
    k = SSOT["bracket_k_factor"]
    ba = (math.pi / 2.0) * (r_in + k * t)  # 6.78584 mm
    flat_c = leg_c - r_out                 # 38.0 mm
    flat_r = leg_r - r_out                 # 42.0 mm
    flat_total_x = flat_c + ba + flat_r    # 86.78584 mm

    fp = (
        cq.Workplane("XY")
        .rect(flat_total_x, w, centered=False)
        .extrude(t)
        .edges("|Z")
        .fillet(rc)
    )
    # Unfolded M6 slots on Flange 1: distance from Flange 1 tip (u=0) = leg_c - clamp_m6_x = 20.0 mm
    u_m6 = leg_c - SSOT["clamp_m6_x_mm"]
    for dy in (-SSOT["clamp_m6_pitch_y_mm"] / 2.0, SSOT["clamp_m6_pitch_y_mm"] / 2.0):
        slot = (
            cq.Workplane("XY")
            .workplane(offset=-1.0)
            .center(u_m6, y_mid + dy)
            .slot2D(m6_len, SSOT["clamp_m6_slot_w_mm"], 90.0)
            .extrude(t + 2.0)
        )
        fp = fp.cut(slot)

    # Unfolded M5 slots on Flange 2: distance past bend tangent (u = flat_c + ba) = sz - r_out
    for sz in SSOT["rail_m5_zs_mm"]:
        u_m5 = flat_c + ba + (sz - r_out)
        for dy in (-SSOT["rail_m5_y_offset_mm"], SSOT["rail_m5_y_offset_mm"]):
            slot = (
                cq.Workplane("XY")
                .workplane(offset=-1.0)
                .center(u_m5, y_mid + dy)
                .slot2D(m5_len, SSOT["rail_m5_slot_w_mm"], 90.0)
                .extrude(t + 2.0)
            )
            fp = fp.cut(slot)

    flat_solid = lay_flat_z0(ensure_single_valid(fp, "jlc_v3_clamp_l_bracket_3mm_304_flat"))
    return bent_solid, flat_solid


# ==============================================================================
# Build & Dual-Export
# ==============================================================================
def main() -> None:
    print("Building XLeRobot JLC Sheet-Metal v3 parts...")
    outer_4mm = build_slide_plate_outer_4mm()
    inner_6mm = build_slide_plate_inner_6mm()
    bracket_3d, bracket_flat = build_clamp_l_bracket_3mm()

    # Check laminated stack thickness invariant (4.0 + 6.0 = 10.0 mm -> SUSP_DATUM_X = 102 + 10 = 112.0 mm)
    t_sum = outer_4mm.BoundingBox().zlen + inner_6mm.BoundingBox().zlen
    assert abs(t_sum - 10.0) < 1e-4, f"Laminated slide-plate stack thickness {t_sum} != 10.0 mm"
    assert abs(SSOT["rail_outer_x_mm"] + t_sum - SSOT["susp_datum_x_mm"]) < 1e-4

    parts = [
        {
            "name": "jlc_v3_slide_plate_outer_4mm_5052",
            "solid_3d": outer_4mm,
            "solid_2d": outer_4mm,
            "material": "5052-H32 Aluminum",
            "thickness_mm": 4.0,
            "qty_per_robot": 2,
            "density_g_cm3": DENSITY_5052_G_CM3,
            "process": "Laser cut + 2x M3 90-deg countersink (outer face)",
        },
        {
            "name": "jlc_v3_slide_plate_inner_6mm_5052",
            "solid_3d": inner_6mm,
            "solid_2d": inner_6mm,
            "material": "5052-H32 Aluminum",
            "thickness_mm": 6.0,
            "qty_per_robot": 2,
            "density_g_cm3": DENSITY_5052_G_CM3,
            "process": "Laser cut + 2x M3x0.5 through-tapping",
        },
        {
            "name": "jlc_v3_clamp_l_bracket_3mm_304",
            "solid_3d": bracket_3d,
            "solid_2d": bracket_flat,
            "material": "304 Stainless Steel",
            "thickness_mm": 3.0,
            "qty_per_robot": 4,
            "density_g_cm3": DENSITY_304_G_CM3,
            "process": "Laser cut + single 90-deg air bend (R_in=3.0 mm, K=0.44)",
        },
    ]

    target_dirs = [LOCAL_EXPORT_DIR]
    if MIRROR_EXPORT_DIR.parent.exists() or MIRROR_ENV:
        target_dirs.append(MIRROR_EXPORT_DIR)

    manifest_parts = []
    for d in target_dirs:
        d.mkdir(parents=True, exist_ok=True)

    for p in parts:
        name = p["name"]
        sol_3d = p["solid_3d"]
        sol_2d = p["solid_2d"]
        bb = sol_3d.BoundingBox()
        vol_cm3 = sol_3d.Volume() / 1000.0
        mass_g = vol_cm3 * p["density_g_cm3"]

        # Export ONCE into LOCAL_EXPORT_DIR so STEP timestamps and DXF GUIDs are
        # deterministic, then mirror exact byte-identical copies to MIRROR_EXPORT_DIR.
        primary_step = LOCAL_EXPORT_DIR / f"{name}.step"
        primary_dxf = LOCAL_EXPORT_DIR / f"{name}.dxf"
        cq.exporters.export(sol_3d, str(primary_step))
        export_2d_dxf_from_bottom_face(sol_2d, primary_dxf)
        # Re-import STEP to confirm round-trip validity
        reimp = cq.importers.importStep(str(primary_step)).val().Solids()
        assert len(reimp) == 1 and reimp[0].isValid(), f"STEP round-trip failed: {primary_step}"

        step_hash = sha256(primary_step)
        dxf_hash = sha256(primary_dxf)
        for out_dir in target_dirs[1:]:
            dst_step = out_dir / f"{name}.step"
            dst_dxf = out_dir / f"{name}.dxf"
            shutil.copy2(primary_step, dst_step)
            shutil.copy2(primary_dxf, dst_dxf)
            assert sha256(dst_step) == step_hash, f"Mirror STEP SHA-256 mismatch: {dst_step}"
            assert sha256(dst_dxf) == dxf_hash, f"Mirror DXF SHA-256 mismatch: {dst_dxf}"

        bb_flat = sol_2d.BoundingBox()
        rec = {
            "name": name,
            "step_file": f"{name}.step",
            "dxf_file": f"{name}.dxf",
            "material": p["material"],
            "thickness_mm": p["thickness_mm"],
            "qty_per_robot": p["qty_per_robot"],
            "process": p["process"],
            "bbox_3d_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
            "flat_pattern_xy_mm": [round(bb_flat.xlen, 2), round(bb_flat.ylen, 2)],
            "volume_cm3": round(vol_cm3, 2),
            "unit_mass_g": round(mass_g, 1),
            "total_mass_g": round(mass_g * p["qty_per_robot"], 1),
            "step_sha256": step_hash,
            "dxf_sha256": dxf_hash,
        }
        manifest_parts.append(rec)
        print(
            f"  [OK] {name}: 3D={rec['bbox_3d_mm']} mm | flat={rec['flat_pattern_xy_mm']} mm | "
            f"{rec['unit_mass_g']} g x{p['qty_per_robot']}"
        )

    total_metal_g = round(sum(r["total_mass_g"] for r in manifest_parts), 1)
    manifest = {
        "schema_version": "1.0.0",
        "system": "XLeRobot JLC Sheet-Metal v3 Subframe",
        "ssot_mm": SSOT,
        "total_custom_metal_mass_g": total_metal_g,
        "parts": manifest_parts,
    }
    manifest_text = json.dumps(manifest, indent=2, ensure_ascii=False) + "\n"
    for out_dir in target_dirs:
        (out_dir / "jlc_v3_manifest.json").write_text(manifest_text, encoding="utf-8")

    print(f"\nExported all 3 JLC Sheet-Metal v3 parts (.step + 2D .dxf) to {len(target_dirs)} directory(s).")
    print(f"Total custom sheet-metal mass per robot: {total_metal_g} g")


if __name__ == "__main__":
    main()

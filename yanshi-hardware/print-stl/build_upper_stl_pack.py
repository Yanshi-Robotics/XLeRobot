#!/usr/bin/env python3
"""Parametric CadQuery builder & 11-plate pure binary STL packer for XLeRobot.

Uses only Python stdlib + CadQuery/OCP + NumPy (zero trimesh dependency).

Builds all 8 original upper-body & electronics mounts via CadQuery B-Rep
(all seated flat at Z=0, >= 1.8 mm walls, <= 242x242x242 mm Bambu safe box,
watertight single solids), exports their authoritative B-Rep .step files
(under print-stl/step/) and pure binary .stl files:

  1. 00-first-print-30min-tolerance-coupon/xlerobot_tolerance_coupon.stl
  2. original/gemini335_head_mount.stl
  3. original/d435i_head_mount.stl
  4. original/neck_collar_symmetric_front15_4c_rear_5h.stl
  5. original/xvf3800_tray_mount.stl
  6. original/xvf3800_neck_fallback_mount.stl
  7. original/estop_20a_bracket.stl
  8. original/rdk_x5_tray_cradle.stl

Then packs 11 slicer-agnostic pure binary .stl plates for Bambu 256x256 beds
(strictly inside [0, 242] x [0, 242] x [0, 242] mm, Z=0 bed grounded, ZERO
.3mf and ZERO .gcode) under print-stl/plate/:
  plate_01_calibration_and_gauges.stl .. plate_11_hri_screen_and_audio.stl
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import struct
import sys
import tempfile
from collections import defaultdict
from pathlib import Path

sys.dont_write_bytecode = True

import cadquery as cq
import numpy as np


# ==============================================================================
# Paths (relative + env override, zero hardcoded private user paths)
# ==============================================================================
PRINT_DIR = Path(__file__).resolve().parent
COUPON_DIR = PRINT_DIR / "00-first-print-30min-tolerance-coupon"
ORIG_DIR = PRINT_DIR / "original"
STEP_DIR = PRINT_DIR / "step"
PLATE_DIR = PRINT_DIR / "plate"

for _d in (COUPON_DIR, ORIG_DIR, STEP_DIR, PLATE_DIR):
    _d.mkdir(parents=True, exist_ok=True)

# Season hardware root: <S3-XLeRobot>/01-硬件与打印件 (read-only upstream source)
SEASON_ROOT = PRINT_DIR.parents[3] if len(PRINT_DIR.parents) >= 4 else PRINT_DIR
HW_ROOT = Path(os.environ.get("XLEROBOT_HW_DIR", str(SEASON_ROOT / "01-硬件与打印件")))
UPSTREAM_PLATE_ROOT = HW_ROOT / "print-plate"
DERIVED_PARTS_ROOT = HW_ROOT / "派生文件" / "打印拆件"

SAFE_BOX_MM = 242.0


# ==============================================================================
# Pure-NumPy Binary STL & Watertight Manifold Helpers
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


def read_stl_tris(path: Path) -> np.ndarray:
    """Read binary or ASCII STL into float64 triangle array of shape (N, 3, 3)."""
    raw = path.read_bytes()
    if len(raw) >= 84:
        n = struct.unpack("<I", raw[80:84])[0]
        if len(raw) == 84 + n * 50:
            dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            return np.frombuffer(raw[84:], dtype=dt)["v"].astype(np.float64).copy()
    text = raw.decode("utf-8", errors="ignore")
    nums = re.findall(
        r"vertex\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s+"
        r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s+"
        r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)",
        text,
    )
    arr = np.array(nums, dtype=np.float64)
    if len(arr) == 0 or len(arr) % 3 != 0:
        raise ValueError(f"Invalid STL file: {path}")
    return arr.reshape(-1, 3, 3)


def write_binary_stl(path: Path, tris: np.ndarray, header_txt: str = "XLeRobot-Yanshi-Hardware-STL") -> None:
    """Write strictly pure binary STL (84 + 50*N bytes) with outward unit normals."""
    path.parent.mkdir(parents=True, exist_ok=True)
    n = len(tris)
    if n == 0:
        raise RuntimeError(f"Refusing to write empty STL: {path}")
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    cr = np.cross(v1 - v0, v2 - v0)
    lens = np.linalg.norm(cr, axis=1, keepdims=True)
    norms = np.divide(cr, np.maximum(lens, 1e-12))
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    buf = np.zeros(n, dtype=dt)
    buf["n"] = norms.astype(np.float32)
    buf["v"] = tris.astype(np.float32)
    hdr = header_txt.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", n))
        f.write(buf.tobytes())


def tris_bounds(tris: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    pts = tris.reshape(-1, 3)
    return pts.min(axis=0), pts.max(axis=0)


def tris_extents(tris: np.ndarray) -> np.ndarray:
    mn, mx = tris_bounds(tris)
    return mx - mn


def tris_signed_volume(tris: np.ndarray) -> float:
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    return float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)


def shift_tris_origin_z0(tris: np.ndarray) -> np.ndarray:
    mn, _ = tris_bounds(tris)
    return tris - mn[None, None, :]


def translate_tris(tris: np.ndarray, offset_xyz: tuple[float, float, float]) -> np.ndarray:
    return tris + np.array(offset_xyz, dtype=np.float64)[None, None, :]


def rotate_tris_z(tris: np.ndarray, deg: float) -> np.ndarray:
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    rot = (tris.reshape(-1, 3) @ R.T).reshape(-1, 3, 3)
    return shift_tris_origin_z0(rot)


def manifold_stats_f32(tris: np.ndarray) -> dict:
    """Exact float32-quantized watertight manifold check (equivalent to trimesh.is_watertight)."""
    if len(tris) == 0:
        return {"watertight": False, "volume": 0.0, "open_edges": 0, "nonmanifold_edges": 0, "faces": 0}
    v32 = tris.astype(np.float32).reshape(-1, 3)
    _, inv = np.unique(v32, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    valid = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])
    faces = faces[valid]
    if len(faces) == 0:
        return {"watertight": False, "volume": 0.0, "open_edges": 0, "nonmanifold_edges": 0, "faces": 0}
    edges = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    edges_sorted = np.sort(edges, axis=1)
    _, counts = np.unique(edges_sorted, axis=0, return_counts=True)
    open_edges = int(np.sum(counts == 1))
    nonmanifold_edges = int(np.sum(counts > 2))
    vol = tris_signed_volume(tris[valid].astype(np.float32).astype(np.float64))
    return {
        "watertight": (open_edges == 0) and (nonmanifold_edges == 0) and (vol > 0.0),
        "volume": vol,
        "open_edges": open_edges,
        "nonmanifold_edges": nonmanifold_edges,
        "faces": int(len(faces)),
    }


def _clean_weld_tris(tris: np.ndarray, snap_digits: int | None = None) -> np.ndarray:
    """Weld vertices, strip degenerate & duplicate faces, and ensure positive volume."""
    pts = tris.reshape(-1, 3)
    if snap_digits is not None:
        pts = np.round(pts, snap_digits)
    pts32 = pts.astype(np.float32)
    uniq_v, inv = np.unique(pts32, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)

    # Drop degenerate index triangles
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])
    faces = faces[keep]
    if len(faces) == 0:
        return np.zeros((0, 3, 3), dtype=np.float64)

    # Drop exact duplicate faces (regardless of vertex permutation)
    f_sorted = np.sort(faces, axis=1)
    _, uniq_f_idx = np.unique(f_sorted, axis=0, return_index=True)
    faces = faces[np.sort(uniq_f_idx)]

    out = uniq_v[faces].astype(np.float64)
    # Drop near-zero area sliver triangles only if they don't break manifoldness
    v0, v1, v2 = out[:, 0], out[:, 1], out[:, 2]
    areas = 0.5 * np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
    if np.any(areas < 1e-11):
        cand = out[areas >= 1e-11]
        if len(cand) > 0 and manifold_stats_f32(cand)["open_edges"] <= manifold_stats_f32(out)["open_edges"]:
            out = cand

    if tris_signed_volume(out) < 0.0:
        out = out[:, [0, 2, 1], :].copy()
    return out


def _cap_open_loops(tris: np.ndarray) -> np.ndarray:
    """Close small open boundary loops in a triangle mesh using centroid fan caps."""
    pts32 = tris.astype(np.float32).reshape(-1, 3)
    uniq_v, inv = np.unique(pts32, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    edges = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    edges_sorted = np.sort(edges, axis=1)
    uniq_e, counts = np.unique(edges_sorted, axis=0, return_counts=True)
    open_set = set(map(tuple, uniq_e[counts == 1]))
    if not open_set:
        return tris

    adj: dict[int, list[int]] = defaultdict(list)
    for f in faces:
        for a, b in ((int(f[0]), int(f[1])), (int(f[1]), int(f[2])), (int(f[2]), int(f[0]))):
            key = (a, b) if a < b else (b, a)
            if key in open_set:
                adj[b].append(a)

    verts = uniq_v.astype(np.float64).tolist()
    cap_faces = []
    used = set()
    for start, nbrs in list(adj.items()):
        for nxt in nbrs:
            if (start, nxt) in used:
                continue
            loop = [start]
            cur_u, cur_v = start, nxt
            used.add((cur_u, cur_v))
            guard = 0
            while cur_v != start and guard < 10000:
                loop.append(cur_v)
                guard += 1
                cand = [w for w in adj.get(cur_v, []) if (cur_v, w) not in used]
                if not cand:
                    break
                cur_u, cur_v = cur_v, cand[0]
                used.add((cur_u, cur_v))
            if cur_v == start and len(loop) >= 3:
                c_idx = len(verts)
                centroid = np.mean([verts[i] for i in loop], axis=0)
                verts.append(centroid.tolist())
                for i in range(len(loop)):
                    cap_faces.append([loop[i], loop[(i + 1) % len(loop)], c_idx])

    if not cap_faces:
        return tris
    all_faces = np.vstack([faces, np.array(cap_faces, dtype=np.int64)])
    v_arr = np.array(verts, dtype=np.float64)
    return _clean_weld_tris(v_arr[all_faces])


def ensure_watertight_tris(tris: np.ndarray, label: str) -> np.ndarray:
    """Guarantee a triangle mesh is strictly float32-watertight with positive volume."""
    st = manifold_stats_f32(tris)
    if st["watertight"]:
        return tris
    if st["open_edges"] == 0 and st["nonmanifold_edges"] == 0 and st["volume"] < 0.0:
        flipped = tris[:, [0, 2, 1], :].copy()
        if manifold_stats_f32(flipped)["watertight"]:
            return flipped

    for digits in (None, 5, 4, 3):
        cand = _clean_weld_tris(tris, snap_digits=digits)
        if manifold_stats_f32(cand)["watertight"]:
            return cand
        capped = _cap_open_loops(cand)
        if manifold_stats_f32(capped)["watertight"]:
            return capped

    st_final = manifold_stats_f32(_clean_weld_tris(tris))
    raise RuntimeError(
        f"Mesh '{label}' failed float32 watertightness check: {st_final}"
    )


def solid_to_clean_tris(solid: cq.Solid, label: str, tol: float = 0.04, ang_tol: float = 0.15) -> np.ndarray:
    """Tessellate a CadQuery B-Rep solid cleanly to a grounded watertight triangle array."""
    grounded = lay_flat_z0(solid)
    with tempfile.TemporaryDirectory(prefix="xle_cq_stl_") as td:
        tmp_stl = Path(td) / f"{label}.stl"
        cq.exporters.export(grounded, str(tmp_stl), tolerance=tol, angularTolerance=ang_tol)
        tris = read_stl_tris(tmp_stl)
    tris = ensure_watertight_tris(tris, label)
    return shift_tris_origin_z0(tris)


# ==============================================================================
# PART 1: 30-Minute First-Print Tolerance Coupon (78 x 48 x 8 mm)
#         M3/M4/M5/M6 clearance holes, Ø19.0/19.2/19.4 mm tube C-gauges,
#         0.15/0.20/0.25 mm peg tolerance bores + 6.00 mm reference post.
# ==============================================================================
def build_tolerance_coupon() -> cq.Solid:
    w, h, t = 78.0, 48.0, 8.0
    wp = (
        cq.Workplane("XY")
        .rect(w, h, centered=False)
        .extrude(t)
        .edges("|Z")
        .fillet(2.5)
    )

    # Bottom edge: 3x IKEA RASKOG Ø19.0 / 19.2 / 19.4 mm tube C-gauges
    cy_tube = 11.5
    for cx, dia in ((13.5, 19.0), (38.5, 19.2), (64.0, 19.4)):
        r = dia / 2.0
        cyl = cq.Solid.makeCylinder(r, t + 2.0, cq.Vector(cx, cy_tube, -1.0), cq.Vector(0, 0, 1))
        mouth = cq.Solid.makeBox(2.0 * r, cy_tube + 1.0, t + 2.0, cq.Vector(cx - r, -1.0, -1.0))
        wp = wp.cut(cq.Workplane(obj=cyl)).cut(cq.Workplane(obj=mouth))

    # Middle row (Y = 29.0): M3 / M4 / M5 / M6 slip-fit clearance holes
    for cx, dia in ((12.0, 3.2), (26.0, 4.2), (42.0, 5.3), (60.0, 6.4)):
        cyl = cq.Solid.makeCylinder(dia / 2.0, t + 2.0, cq.Vector(cx, 29.0, -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=cyl))

    # Top row (Y = 40.5): 0.15 / 0.20 / 0.25 mm per-side peg clearance holes around Ø6.00 mm
    for cx, dia in ((14.0, 6.30), (30.0, 6.40), (46.0, 6.50)):
        cyl = cq.Solid.makeCylinder(dia / 2.0, t + 2.0, cq.Vector(cx, 40.5, -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=cyl))

    # Top-right: recessed pocket (3.0 mm floor) with integral 6.00 x 6.00 x 8.0 mm caliper reference post
    pocket = cq.Solid.makeBox(12.0, 10.0, t, cq.Vector(58.0, 35.5, 3.0))
    post = cq.Solid.makeBox(6.0, 6.0, t - 1.5, cq.Vector(61.0, 37.5, 1.5))
    wp = wp.cut(cq.Workplane(obj=pocket)).union(cq.Workplane(obj=post))

    return lay_flat_z0(ensure_single_valid(wp, "xlerobot_tolerance_coupon"))


# ==============================================================================
# PARTS 2 & 3: RGB-D Head Tilt Adapters (Orbbec Gemini 335 & Intel D435i)
#              Mounts flat on Z=0 backplate; bridges to 0.4.0 ST-3215 tilt fork.
#              Gemini 335: rear M3x2 @ 30.0 mm + center 1/4"-20 (Ø6.6 mm)
#              D435i:      rear M3x2 @ 45.0 mm + center 1/4"-20 (Ø6.6 mm)
# ==============================================================================
def build_rgbd_head_mount(m3_pitch_mm: float, plate_w_mm: float, name: str) -> cq.Solid:
    plate_h = 49.0
    plate_t = 5.0
    fork_inner_half_x = 17.5   # 35.0 mm clear inner span for 0.4.0 ST-3215 pitch servo
    fork_ear_t = 5.5
    fork_outer_half_x = fork_inner_half_x + fork_ear_t  # 23.0 mm
    fork_y_len = 24.0
    pivot_y = 12.0
    pivot_z = 27.0
    fork_r = 12.0              # Reaches Z = 39.0 mm

    # Flat rear mounting plate seated on Z = 0..5.0
    wp = (
        cq.Workplane("XY")
        .rect(plate_w_mm, plate_h, centered=False)
        .extrude(plate_t)
        .edges("|Z")
        .fillet(3.0)
        .translate((-plate_w_mm / 2.0, 0.0, 0.0))
    )

    # Cross-bridge stiffening rib tying both fork ears rigidly into the upper camera plate
    rib = cq.Solid.makeBox(
        2.0 * fork_outer_half_x, 4.5, 11.0,
        cq.Vector(-fork_outer_half_x, 20.0, plate_t - 1.0),
    )
    wp = wp.union(cq.Workplane(obj=rib))

    # Left & right 0.4.0 tilt fork ears
    for x0 in (-fork_outer_half_x, fork_inner_half_x):
        ear_rect = cq.Solid.makeBox(
            fork_ear_t, fork_y_len, pivot_z - (plate_t - 1.0),
            cq.Vector(x0, 0.0, plate_t - 1.0),
        )
        ear_top = cq.Solid.makeCylinder(
            fork_r, fork_ear_t,
            cq.Vector(x0, pivot_y, pivot_z), cq.Vector(1, 0, 0),
        )
        wp = wp.union(cq.Workplane(obj=ear_rect)).union(cq.Workplane(obj=ear_top))

    # Coaxial pivot bore (Ø6.2 mm) through both fork ears
    pivot_bore = cq.Solid.makeCylinder(
        3.1, 2.0 * fork_outer_half_x + 4.0,
        cq.Vector(-fork_outer_half_x - 2.0, pivot_y, pivot_z), cq.Vector(1, 0, 0),
    )
    wp = wp.cut(cq.Workplane(obj=pivot_bore))

    # Right ear: 4x ST-3215 horn mounting holes (Ø2.5 mm on Ø16.0 mm bolt circle at 45-deg diagonals)
    d_diag = 8.0 * math.sqrt(0.5)  # 5.6569 mm -> wall >= 3.65 mm everywhere
    for sy in (-d_diag, d_diag):
        for sz in (-d_diag, d_diag):
            h_horn = cq.Solid.makeCylinder(
                1.25, fork_ear_t + 2.0,
                cq.Vector(fork_inner_half_x - 1.0, pivot_y + sy, pivot_z + sz),
                cq.Vector(1, 0, 0),
            )
            wp = wp.cut(cq.Workplane(obj=h_horn))

    # Upper camera interface (Y = 36.5, centered in upper 25 mm band, completely clear of fork)
    cam_y = 36.5
    tripod = cq.Solid.makeCylinder(3.3, plate_t + 2.0, cq.Vector(0.0, cam_y, -1.0), cq.Vector(0, 0, 1))
    wp = wp.cut(cq.Workplane(obj=tripod))

    for sx in (-m3_pitch_mm / 2.0, m3_pitch_mm / 2.0):
        m3 = cq.Solid.makeCylinder(1.7, plate_t + 2.0, cq.Vector(sx, cam_y, -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=m3))

    return lay_flat_z0(ensure_single_valid(wp, name))


# ==============================================================================
# PART 4: Symmetric 4x M3 Neck Collar (Front +15-deg 4"C / Rear 5"H 60s Flip)
#         Fits 0.4.0 neck truss (X in [-30,+30], Y_front=-79, Y_rear=-133.4 -> depth 54.4 mm).
# ==============================================================================
def build_neck_collar_symmetric() -> cq.Solid:
    h = 40.0
    in_w, in_d = 61.0, 55.0   # +0.6..1.0 mm slip fit around 60.0 x 54.4 mm neck truss
    wall = 5.5
    out_w = in_w + 2.0 * wall  # 72.0 mm
    out_d = in_d + 2.0 * wall  # 66.0 mm

    outer = (
        cq.Workplane("XY")
        .rect(out_w, out_d)
        .extrude(h)
        .edges("|Z")
        .fillet(4.0)
    )

    # Front +15-deg upward-tilted screen wedge on +Y face (self-supporting 15-deg slope!)
    tilt_rad = math.radians(15.0)
    y_bot_front = out_d / 2.0 + 15.0                        # +48.0 mm
    y_top_front = y_bot_front - h * math.tan(tilt_rad)      # +37.282 mm (4.28 mm + 5.5 mm wall = 9.78 mm)
    boss_w = 68.0
    front_pts = [
        (out_d / 2.0 - 3.0, 0.0),
        (y_bot_front, 0.0),
        (y_top_front, h),
        (out_d / 2.0 - 3.0, h),
    ]
    front_wedge = (
        cq.Workplane("YZ")
        .workplane(offset=-boss_w / 2.0)
        .polyline(front_pts)
        .close()
        .extrude(boss_w)
    )

    # Symmetric rear mounting boss on -Y face (8.0 mm proud, matches 4x M3 pattern for 5"H)
    rear_boss = cq.Solid.makeBox(
        boss_w, 11.0, h,
        cq.Vector(-boss_w / 2.0, -(out_d / 2.0 + 8.0), 0.0),
    )

    wp = outer.union(front_wedge).union(cq.Workplane(obj=rear_boss))

    # Cut inner neck truss channel cleanly AFTER fusing bosses
    inner_cut = (
        cq.Workplane("XY")
        .workplane(offset=-1.0)
        .rect(in_w, in_d)
        .extrude(h + 2.0)
        .edges("|Z")
        .fillet(3.0)
    )
    wp = wp.cut(inner_cut)

    # 4x M3 mounting holes perpendicular to front +15-deg face (54 x 22 mm tilted pitch)
    z_mid = h / 2.0
    y_mid_front = y_bot_front - z_mid * math.tan(tilt_rad)
    n_in = cq.Vector(0.0, -math.cos(tilt_rad), -math.sin(tilt_rad))
    t_up = cq.Vector(0.0, -math.sin(tilt_rad), math.cos(tilt_rad))
    for sx in (-27.0, 27.0):
        for s_off in (-11.0, 11.0):
            p0 = cq.Vector(
                sx,
                y_mid_front + s_off * t_up.y - 3.0 * n_in.y,
                z_mid + s_off * t_up.z - 3.0 * n_in.z,
            )
            hole = cq.Solid.makeCylinder(1.7, 26.0, p0, n_in)
            wp = wp.cut(cq.Workplane(obj=hole))

    # 4x symmetric M3 mounting holes on rear boss (54 x 22 mm pitch)
    for sx in (-27.0, 27.0):
        for sz in (z_mid - 11.0, z_mid + 11.0):
            hole = cq.Solid.makeCylinder(
                1.7, 22.0,
                cq.Vector(sx, -(out_d / 2.0 + 10.0), sz),
                cq.Vector(0, 1, 0),
            )
            wp = wp.cut(cq.Workplane(obj=hole))

    # 2x side M3 retention pinch-bolt holes (locks collar onto neck truss)
    for side in (-1.0, 1.0):
        p_side = cq.Solid.makeCylinder(
            1.7, wall + 6.0,
            cq.Vector(side * (out_w / 2.0 + 2.0), 0.0, z_mid),
            cq.Vector(-side, 0, 0),
        )
        wp = wp.cut(cq.Workplane(obj=p_side))

    return lay_flat_z0(ensure_single_valid(wp, "neck_collar_symmetric_front15_4c_rear_5h"))


# ==============================================================================
# PART 5: Seeed ReSpeaker XVF3800 Middle-Tray Isolator Bracket (Ø102 mm, 3x M3 tabs)
# ==============================================================================
def build_xvf3800_tray_mount() -> cq.Solid:
    r_cavity = 51.3    # Ø102.6 mm slip fit for Ø102 mm XVF3800 acoustic shell
    r_outer = 56.3     # 5.0 mm radial wall
    r_floor_in = 42.0  # Open center for airflow & bottom cable routing
    floor_t = 4.0
    rim_h = 16.0
    tab_t = 4.5
    tab_w = 16.0
    tab_r_tip_c = 58.0  # Tip reaches R = 58 + 8 = 66.0 mm
    tab_r_hole = 60.5   # Wall past Ø3.4 hole = 66.0 - 60.5 - 1.7 = 3.8 mm

    ring_wall = cq.Solid.makeCylinder(r_outer, rim_h, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1))
    wp = cq.Workplane(obj=ring_wall)

    # 3x M3 outer mounting tabs at 90, 210, 330 deg
    for deg in (90.0, 210.0, 330.0):
        tab_rect = cq.Solid.makeBox(tab_r_tip_c - 44.0, tab_w, tab_t, cq.Vector(44.0, -tab_w / 2.0, 0.0))
        tab_end = cq.Solid.makeCylinder(tab_w / 2.0, tab_t, cq.Vector(tab_r_tip_c, 0.0, 0.0), cq.Vector(0, 0, 1))
        tab = tab_rect.fuse(tab_end).rotate((0, 0, 0), (0, 0, 1), deg)
        wp = wp.union(cq.Workplane(obj=tab))

    # Cut inner cavity (Z >= floor_t) and bottom center opening (all Z)
    cav = cq.Solid.makeCylinder(r_cavity, rim_h + 2.0, cq.Vector(0, 0, floor_t), cq.Vector(0, 0, 1))
    bot_hole = cq.Solid.makeCylinder(r_floor_in, floor_t + 4.0, cq.Vector(0, 0, -1.0), cq.Vector(0, 0, 1))
    wp = wp.cut(cq.Workplane(obj=cav)).cut(cq.Workplane(obj=bot_hole))

    # Rear USB-C / 3.5 mm audio cable cutout on -Y rim (keeps 4.0 mm bottom ring unbroken)
    cable_notch = cq.Solid.makeBox(26.0, 20.0, rim_h + 2.0, cq.Vector(-13.0, -r_outer - 2.0, floor_t))
    wp = wp.cut(cq.Workplane(obj=cable_notch))

    # 3x M3 tab clearance holes (Ø3.4 mm)
    for deg in (90.0, 210.0, 330.0):
        rad = math.radians(deg)
        hx = tab_r_hole * math.cos(rad)
        hy = tab_r_hole * math.sin(rad)
        m3 = cq.Solid.makeCylinder(1.7, tab_t + 4.0, cq.Vector(hx, hy, -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=m3))

    return lay_flat_z0(ensure_single_valid(wp, "xvf3800_tray_mount"))


# ==============================================================================
# PART 6: Seeed XVF3800 Fallback Rear Upper-Neck Shelf (Z ~ 1030 mm)
# ==============================================================================
def build_xvf3800_neck_fallback_mount() -> cq.Solid:
    r_cavity = 51.3
    r_shelf = 55.5     # 4.2 mm retaining rim wall
    r_center = 22.0    # Ø44 mm center pass-through
    shelf_t = 5.0
    rim_top = 11.0
    flange_w = 76.0
    flange_t = 7.0
    flange_y0 = 56.5   # Clears R=55.5 shelf outer edge cleanly
    flange_h = 42.0

    shelf_full = cq.Solid.makeCylinder(r_shelf, rim_top, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1))
    bridge = cq.Solid.makeBox(flange_w, flange_y0 + 2.0 - 40.0, shelf_t, cq.Vector(-flange_w / 2.0, 40.0, 0.0))
    flange = cq.Solid.makeBox(flange_w, flange_t, flange_h, cq.Vector(-flange_w / 2.0, flange_y0, 0.0))

    wp = cq.Workplane(obj=shelf_full).union(cq.Workplane(obj=bridge)).union(cq.Workplane(obj=flange))

    # 2x outboard truncated stiffening gussets (X in [+-33, +-38], strictly OUTSIDE Ø102 mm XVF3800!)
    gus_pts = [
        (46.0, shelf_t - 1.0),
        (flange_y0 + 1.0, shelf_t - 1.0),
        (flange_y0 + 1.0, 36.0),
        (flange_y0 - 3.0, 36.0),
        (46.0, shelf_t + 3.0),
    ]
    for x0 in (-flange_w / 2.0, flange_w / 2.0 - 5.0):
        gus = (
            cq.Workplane("YZ")
            .workplane(offset=x0)
            .polyline(gus_pts)
            .close()
            .extrude(5.0)
        )
        wp = wp.union(gus)

    # Cut XVF3800 seating cavity (Z >= shelf_t), center pass-through, and neck-side cable notch
    cav = cq.Solid.makeCylinder(r_cavity, rim_top + 2.0, cq.Vector(0, 0, shelf_t), cq.Vector(0, 0, 1))
    center_hole = cq.Solid.makeCylinder(r_center, shelf_t + 4.0, cq.Vector(0, 0, -1.0), cq.Vector(0, 0, 1))
    cable_notch = cq.Solid.makeBox(24.0, flange_y0 - 48.0, rim_top + 2.0, cq.Vector(-12.0, 48.0, shelf_t))
    wp = wp.cut(cq.Workplane(obj=cav)).cut(cq.Workplane(obj=center_hole)).cut(cq.Workplane(obj=cable_notch))

    # 3x M3 retention holes on circular shelf (R = 44 mm)
    for deg in (30.0, 150.0, 270.0):
        rad = math.radians(deg)
        m3 = cq.Solid.makeCylinder(1.7, shelf_t + 4.0, cq.Vector(44.0 * math.cos(rad), 44.0 * math.sin(rad), -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=m3))

    # 4x M3 neck-mounting holes on vertical flange (54 x 20 mm pitch, aligns with neck collar rear boss)
    for sx in (-27.0, 27.0):
        for sz in (14.0, 34.0):
            m3 = cq.Solid.makeCylinder(1.7, flange_t + 4.0, cq.Vector(sx, flange_y0 - 2.0, sz), cq.Vector(0, 1, 0))
            wp = wp.cut(cq.Workplane(obj=m3))

    return lay_flat_z0(ensure_single_valid(wp, "xvf3800_neck_fallback_mount"))


# ==============================================================================
# PART 7: Industrial Ø22 mm 20A Mushroom E-Stop Side Bracket
#         Clamps onto RASKOG Ø19 mm side upright (X=+225..+260, Y=-145, Z=690..750).
# ==============================================================================
def build_estop_20a_bracket() -> cq.Solid:
    clamp_w = 60.0
    clamp_d = 38.0
    clamp_h = 28.0
    face_w = 52.0
    face_l = 52.0
    face_t = 5.0
    face_y0 = 35.0

    clamp_blk = cq.Solid.makeBox(clamp_w, clamp_d, clamp_h, cq.Vector(0.0, 0.0, 0.0))
    face_plate = (
        cq.Workplane("XY")
        .rect(face_w, face_l, centered=False)
        .extrude(face_t)
        .edges("|Z")
        .fillet(4.0)
        .translate((4.0, face_y0, 0.0))
    )
    shroud_l = cq.Solid.makeBox(5.0, 41.0, clamp_h, cq.Vector(4.0, face_y0, 0.0))
    shroud_r = cq.Solid.makeBox(5.0, 41.0, clamp_h, cq.Vector(51.0, face_y0, 0.0))

    wp = (
        cq.Workplane(obj=clamp_blk)
        .union(face_plate)
        .union(cq.Workplane(obj=shroud_l))
        .union(cq.Workplane(obj=shroud_r))
    )

    # Ø19.4 mm (R=9.7 mm) RASKOG upright tube saddle channel along X at (Y=19.7, Z=18.0)
    tube_r = 9.7
    tube_y = 19.7
    tube_z = 18.0
    bore = cq.Solid.makeCylinder(tube_r, clamp_w + 4.0, cq.Vector(-2.0, tube_y, tube_z), cq.Vector(1, 0, 0))
    top_open = cq.Solid.makeBox(clamp_w + 4.0, 2.0 * tube_r, clamp_h - tube_z + 2.0, cq.Vector(-2.0, tube_y - tube_r, tube_z))
    wp = wp.cut(cq.Workplane(obj=bore)).cut(cq.Workplane(obj=top_open))

    # 2x M4 clamp-strap bolt holes (Ø4.3 mm) along Z in 10.0 mm front flange (wall = 2.85 mm)
    for sx in (12.0, 48.0):
        m4 = cq.Solid.makeCylinder(2.15, clamp_h + 4.0, cq.Vector(sx, 5.0, -1.0), cq.Vector(0, 0, 1))
        wp = wp.cut(cq.Workplane(obj=m4))

    # 2x heavy nylon zip-tie retention slots through 8.3 mm saddle floor
    for sx in (20.0, 40.0):
        zt = cq.Solid.makeBox(6.0, 3.0, 12.0, cq.Vector(sx - 3.0, tube_y - 1.5, -1.0))
        wp = wp.cut(cq.Workplane(obj=zt))

    # Industrial Ø22.4 mm E-stop bore + 3.2 x 1.6 mm anti-rotation keyway notch at (X=30, Y=61)
    estop_cx, estop_cy = 30.0, face_y0 + face_l / 2.0  # (30.0, 61.0)
    estop_bore = cq.Solid.makeCylinder(11.2, face_t + 4.0, cq.Vector(estop_cx, estop_cy, -1.0), cq.Vector(0, 0, 1))
    keyway = cq.Solid.makeBox(3.2, 2.6, face_t + 4.0, cq.Vector(estop_cx - 1.6, estop_cy + 10.2, -1.0))
    wp = wp.cut(cq.Workplane(obj=estop_bore)).cut(cq.Workplane(obj=keyway))

    return lay_flat_z0(ensure_single_valid(wp, "estop_20a_bracket"))


# ==============================================================================
# PART 8: RDK X5 8GB Middle-Tray Ventilated Cradle (58 x 49 mm, 6 mm standoffs)
# ==============================================================================
def build_rdk_x5_tray_cradle() -> cq.Solid:
    base_x, base_y, base_t = 98.0, 68.0, 4.0
    standoff_h = 6.0
    standoff_r = 4.5    # Ø9.0 mm boss -> 3.05 mm radial wall around Ø2.9 mm bore
    bore_r = 1.45
    hx, hy = 58.0 / 2.0, 49.0 / 2.0  # Exact 58 x 49 mm RDK X5 / RPi 5 pattern

    wp = (
        cq.Workplane("XY")
        .rect(base_x, base_y)
        .extrude(base_t)
        .edges("|Z")
        .fillet(4.0)
    )

    # 4x 6.0 mm standoffs rising from Z = 4.0 to Z = 10.0
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            boss = cq.Solid.makeCylinder(standoff_r, standoff_h + 1.0, cq.Vector(sx, sy, base_t - 1.0), cq.Vector(0, 0, 1))
            wp = wp.union(cq.Workplane(obj=boss))

    # 2x flush PCB side registration bumpers (4.0 mm wide, clear of all USB/HDMI/GPIO ports)
    for x0 in (-49.0, 45.0):
        rail = cq.Solid.makeBox(4.0, 20.0, standoff_h + 1.0, cq.Vector(x0, -10.0, base_t - 1.0))
        wp = wp.union(cq.Workplane(obj=rail))

    # Cut 4x M2.5/M3 standoff through-bores
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            hole = cq.Solid.makeCylinder(bore_r, base_t + standoff_h + 4.0, cq.Vector(sx, sy, -1.0), cq.Vector(0, 0, 1))
            wp = wp.cut(cq.Workplane(obj=hole))

    # 3x longitudinal ventilation cooling stadium slots under SoC/heatsink (4.0 mm ribs)
    for sy in (-14.0, 0.0, 14.0):
        vent = (
            cq.Workplane("XY")
            .workplane(offset=-1.0)
            .center(0.0, sy)
            .slot2D(38.0, 10.0, 0.0)
            .extrude(base_t + 2.0)
        )
        wp = wp.cut(vent)

    # 4x perimeter wire-basket zip-tie slots (6.0 x 3.0 mm)
    for sx in (-41.5, 41.5):
        for sy in (-22.0, 22.0):
            zt = cq.Solid.makeBox(6.0, 3.0, base_t + 2.0, cq.Vector(sx - 3.0, sy - 1.5, -1.0))
            wp = wp.cut(cq.Workplane(obj=zt))

    return lay_flat_z0(ensure_single_valid(wp, "rdk_x5_tray_cradle"))


# ==============================================================================
# Upstream Verified STL Loader (Read-Only)
# ==============================================================================
def load_upstream_tris(rel_plate_path: str, alt_names: tuple[str, ...] = ()) -> np.ndarray:
    """Resolve a verified upstream STL from read-only print-plate/ or derived folders."""
    candidates = [
        UPSTREAM_PLATE_ROOT / rel_plate_path,
        DERIVED_PARTS_ROOT / Path(rel_plate_path).name,
    ]
    for nm in alt_names:
        candidates.append(DERIVED_PARTS_ROOT / nm)

    for cand in candidates:
        if cand.exists():
            tris = read_stl_tris(cand)
            tris = ensure_watertight_tris(tris, cand.name)
            return shift_tris_origin_z0(tris)

    searched = "\n  - ".join(str(c) for c in candidates)
    raise FileNotFoundError(f"Could not find upstream STL '{rel_plate_path}'. Searched:\n  - {searched}")


def pack_plate(
    placements: list[tuple[str, np.ndarray, float, float]],
    plate_name: str,
) -> tuple[np.ndarray, list[dict]]:
    """Place grounded watertight parts at exact (x_min, y_min, z=0) inside [0, 242]^3."""
    placed_arrays = []
    placed_meta = []
    for part_label, tris, tx, ty in placements:
        m = translate_tris(shift_tris_origin_z0(tris), (float(tx), float(ty), 0.0))
        b0, b1 = tris_bounds(m)
        placed_arrays.append(m)
        placed_meta.append({
            "name": part_label,
            "xmin": round(float(b0[0]), 2),
            "xmax": round(float(b1[0]), 2),
            "ymin": round(float(b0[1]), 2),
            "ymax": round(float(b1[1]), 2),
            "zmin": round(float(b0[2]), 2),
            "zmax": round(float(b1[2]), 2),
        })

    combined = np.concatenate(placed_arrays, axis=0)
    cb0, _ = tris_bounds(combined)
    shift = (-float(cb0[0]), -float(cb0[1]), -float(cb0[2]))
    combined = translate_tris(combined, shift)
    for meta in placed_meta:
        meta["xmin"] = round(meta["xmin"] + shift[0], 2)
        meta["xmax"] = round(meta["xmax"] + shift[0], 2)
        meta["ymin"] = round(meta["ymin"] + shift[1], 2)
        meta["ymax"] = round(meta["ymax"] + shift[1], 2)
        meta["zmin"] = round(meta["zmin"] + shift[2], 2)
        meta["zmax"] = round(meta["zmax"] + shift[2], 2)

    ext = tris_extents(combined)
    if ext[0] > SAFE_BOX_MM + 0.05 or ext[1] > SAFE_BOX_MM + 0.05 or ext[2] > SAFE_BOX_MM + 0.05:
        raise RuntimeError(
            f"Plate '{plate_name}' exceeds {SAFE_BOX_MM} mm Bambu safe box: "
            f"[{ext[0]:.2f}, {ext[1]:.2f}, {ext[2]:.2f}] mm"
        )
    st = manifold_stats_f32(combined)
    if not st["watertight"]:
        raise RuntimeError(f"Plate '{plate_name}' is not watertight after concatenation: {st}")

    return combined, placed_meta


def load_manifest_xy(plate_num: int) -> dict[str, tuple[float, float]]:
    """Read verified relative XY placements for SO-101 arm plates from read-only manifest.json."""
    mpath = UPSTREAM_PLATE_ROOT / "manifest.json"
    if not mpath.exists():
        raise FileNotFoundError(f"Missing upstream manifest: {mpath}")
    data = json.loads(mpath.read_text(encoding="utf-8"))
    for pl in data["plates"]:
        if pl["plate_num"] == plate_num:
            return {it["name"]: (float(it["xmin"]), float(it["ymin"])) for it in pl["placement"]["items"]}
    raise KeyError(f"Plate {plate_num} not found in {mpath}")


# ==============================================================================
# Main Pipeline
# ==============================================================================
def main() -> None:
    print("Step 1/3: Building all 8 parametric XLeRobot upper-body & electronics parts...")
    custom_specs = [
        ("xlerobot_tolerance_coupon", COUPON_DIR / "xlerobot_tolerance_coupon.stl", build_tolerance_coupon()),
        ("gemini335_head_mount", ORIG_DIR / "gemini335_head_mount.stl", build_rgbd_head_mount(30.0, 76.0, "gemini335_head_mount")),
        ("d435i_head_mount", ORIG_DIR / "d435i_head_mount.stl", build_rgbd_head_mount(45.0, 82.0, "d435i_head_mount")),
        ("neck_collar_symmetric_front15_4c_rear_5h", ORIG_DIR / "neck_collar_symmetric_front15_4c_rear_5h.stl", build_neck_collar_symmetric()),
        ("xvf3800_tray_mount", ORIG_DIR / "xvf3800_tray_mount.stl", build_xvf3800_tray_mount()),
        ("xvf3800_neck_fallback_mount", ORIG_DIR / "xvf3800_neck_fallback_mount.stl", build_xvf3800_neck_fallback_mount()),
        ("estop_20a_bracket", ORIG_DIR / "estop_20a_bracket.stl", build_estop_20a_bracket()),
        ("rdk_x5_tray_cradle", ORIG_DIR / "rdk_x5_tray_cradle.stl", build_rdk_x5_tray_cradle()),
    ]

    custom_tris: dict[str, np.ndarray] = {}
    custom_manifest = []
    for name, stl_path, solid in custom_specs:
        step_path = STEP_DIR / f"{name}.step"
        cq.exporters.export(solid, str(step_path))
        tris = solid_to_clean_tris(solid, name)
        write_binary_stl(stl_path, tris)
        rt = read_stl_tris(stl_path)
        st = manifold_stats_f32(rt)
        assert st["watertight"], f"Exported binary STL not watertight: {stl_path} ({st})"
        ext = tris_extents(rt)
        assert float(ext.max()) <= SAFE_BOX_MM + 0.05, f"Custom part exceeds 242 mm safe box: {name} {ext}"
        custom_tris[name] = rt
        custom_manifest.append({
            "name": name,
            "stl_relpath": str(stl_path.relative_to(PRINT_DIR)),
            "step_relpath": str(step_path.relative_to(PRINT_DIR)),
            "extent_mm": [round(float(ext[i]), 2) for i in range(3)],
            "volume_cm3": round(float(st["volume"] / 1000.0), 2),
            "faces": int(len(rt)),
            "stl_sha256": sha256(stl_path),
            "step_sha256": sha256(step_path),
        })
        print(f"  [OK] {name:42s} bbox={custom_manifest[-1]['extent_mm']} mm  vol={custom_manifest[-1]['volume_cm3']} cm3")

    print("\nStep 2/3: Loading verified upstream STLs (read-only)...")
    u_gauge0 = load_upstream_tris("plate-01-calibration-and-gauges/stl/01_Gauge_0.stl")
    u_hf_coupon = load_upstream_tris("plate-01-calibration-and-gauges/stl/02_head_hf867_v2_coupon.stl")
    u_tube_gauge = load_upstream_tris("plate-01-calibration-and-gauges/stl/03_raskog_tube_gauge_16_19_20_22mm.stl")

    u_rail_l = load_upstream_tris("plate-02-armbase-rails/stl/01_040_armbase_rail_left.stl")
    u_rail_r = load_upstream_tris("plate-02-armbase-rails/stl/02_040_armbase_rail_right.stl")
    u_spine = load_upstream_tris("plate-03-armbase-spine-and-discs/stl/01_040_armbase_spine_center.stl")
    u_disc_l = load_upstream_tris("plate-03-armbase-spine-and-discs/stl/02_040_armbase_rotary_disc_left.stl")
    u_disc_r = load_upstream_tris("plate-03-armbase-spine-and-discs/stl/03_040_armbase_rotary_disc_right.stl")
    u_neck = load_upstream_tris("plate-04-head-neck-pillar/stl/01_040_head_neck_pillar.stl")

    u_gbase = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/01_040_head_gimbal_base.stl")
    u_gyaw = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/02_040_head_gimbal_yaw.stl")
    u_head_hf = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/03_head_hf867_v2_gimbal040.stl")
    u_wrist_l = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/04_wrist_hf867_mount_left.stl")
    u_wrist_r = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/05_wrist_hf867_mount_right.stl")
    u_bus_1 = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/06_waveshare_bus_mount_follower_L.stl")
    u_hat = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/09_ddsm_driver_hat_a_mount.stl")
    u_clip = load_upstream_tris("plate-05-head-gimbal-cameras-and-boards/stl/10_ddsm_2040_cable_clip_1.stl")

    fol_xy = load_manifest_xy(6)
    fol_parts = [
        (nm, load_upstream_tris(f"plate-06-follower-arm-left/stl/{nm}"), fol_xy[nm][0], fol_xy[nm][1])
        for nm in sorted(fol_xy.keys())
    ]

    u_tpu_finger = load_upstream_tris("plate-08-tpu95a-finray-fingers/stl/01_finray_finger_tpu95a_L1.stl")

    ldr_xy = load_manifest_xy(9)
    ldr_parts = [
        (nm, load_upstream_tris(f"plate-09-leader-arm-second/stl/{nm}"), ldr_xy[nm][0], ldr_xy[nm][1])
        for nm in sorted(ldr_xy.keys())
    ]

    print("\nStep 3/3: Packing all 11 pure binary .stl Bambu 256x256 plates (safe box <= 242x242x242 mm)...")
    plates_def = [
        (
            "plate_01_calibration_and_gauges.stl",
            "PETG",
            "No-support calibration & 30-min tolerance coupon (print first!)",
            [
                ("xlerobot_tolerance_coupon.stl", custom_tris["xlerobot_tolerance_coupon"], 0.0, 0.0),
                ("01_Gauge_0.stl", u_gauge0, 88.0, 0.0),
                ("02_head_hf867_v2_coupon.stl", u_hf_coupon, 150.0, 0.0),
                ("03_raskog_tube_gauge_16_19_20_22mm.stl", u_tube_gauge, 0.0, 60.0),
            ],
        ),
        (
            "plate_02_armbase_rails.stl",
            "PETG",
            "0.4.0 rear armbase left & right structural rails",
            [
                ("01_040_armbase_rail_left.stl", u_rail_l, 0.0, 0.0),
                ("02_040_armbase_rail_right.stl", u_rail_r, 0.0, 96.0),
            ],
        ),
        (
            "plate_03_armbase_spine_and_discs.stl",
            "PETG",
            "0.4.0 center spine & left/right arm rotary discs",
            [
                ("02_040_armbase_rotary_disc_left.stl", u_disc_l, 0.0, 0.0),
                ("03_040_armbase_rotary_disc_right.stl", u_disc_r, 122.0, 0.0),
                ("01_040_armbase_spine_center.stl", u_spine, 46.0, 124.0),
            ],
        ),
        (
            "plate_04_head_neck_pillar.stl",
            "PETG",
            "0.4.0 head neck pillar (native 45-deg diagonal; use 6 mm outer brim)",
            [
                ("01_040_head_neck_pillar.stl", u_neck, 0.0, 0.0),
            ],
        ),
        (
            "plate_05_head_gimbal_and_rgbd_mounts.stl",
            "PETG",
            "0.4.0 head gimbal, Gemini 335 & D435i RGB-D mounts, HF867 head/wrist mounts",
            [
                ("01_040_head_gimbal_base.stl", u_gbase, 0.0, 0.0),
                ("04_wrist_hf867_mount_left.stl", u_wrist_l, 72.0, 0.0),
                ("05_wrist_hf867_mount_right.stl", u_wrist_r, 156.0, 0.0),
                ("gemini335_head_mount.stl", custom_tris["gemini335_head_mount"], 0.0, 76.0),
                ("d435i_head_mount.stl", custom_tris["d435i_head_mount"], 88.0, 76.0),
                ("02_040_head_gimbal_yaw.stl", u_gyaw, 182.0, 76.0),
                ("03_head_hf867_v2_gimbal040.stl", u_head_hf, 0.0, 138.0),
            ],
        ),
        (
            "plate_06_follower_arm_left.stl",
            "PETG",
            "Left SO-101 follower arm (8 links) + rigid Fin-ray jaw bases (2 pcs)",
            fol_parts,
        ),
        (
            "plate_07_follower_arm_right.stl",
            "PETG",
            "Right SO-101 follower arm (8 links) + rigid Fin-ray jaw bases (2 pcs)",
            fol_parts,
        ),
        (
            "plate_08_tpu95a_finray_fingers.stl",
            "TPU 95A",
            "4x TPU 95A Fin-ray soft gripper fingers (isolated spool, no support, no brim)",
            [
                ("01_finray_finger_tpu95a_L1.stl", u_tpu_finger, 0.0, 0.0),
                ("02_finray_finger_tpu95a_L2.stl", u_tpu_finger, 0.0, 40.0),
                ("03_finray_finger_tpu95a_R1.stl", u_tpu_finger, 0.0, 80.0),
                ("04_finray_finger_tpu95a_R2.stl", u_tpu_finger, 0.0, 120.0),
            ],
        ),
        (
            "plate_09_leader_arm_second.stl",
            "PETG",
            "SO-101 teleoperation leader arm (11 links; print 1x if reusing S1 leader or 2x for dual)",
            ldr_parts,
        ),
        (
            "plate_10_compute_power_and_estop.stl",
            "PETG",
            "RDK X5 cradle, 20A E-stop bracket, DDSM HAT mount, 3x bus servo mounts, 4x cable clips",
            [
                ("rdk_x5_tray_cradle.stl", custom_tris["rdk_x5_tray_cradle"], 0.0, 0.0),
                ("09_ddsm_driver_hat_a_mount.stl", u_hat, 112.0, 0.0),
                ("estop_20a_bracket.stl", custom_tris["estop_20a_bracket"], 0.0, 80.0),
                ("06_waveshare_bus_mount_1.stl", u_bus_1, 72.0, 80.0),
                ("07_waveshare_bus_mount_2.stl", u_bus_1, 134.0, 80.0),
                ("08_waveshare_bus_mount_3.stl", u_bus_1, 72.0, 134.0),
                ("10_ddsm_2040_cable_clip_1.stl", u_clip, 134.0, 134.0),
                ("11_ddsm_2040_cable_clip_2.stl", u_clip, 160.0, 134.0),
                ("12_ddsm_2040_cable_clip_3.stl", u_clip, 186.0, 134.0),
                ("13_ddsm_2040_cable_clip_4.stl", u_clip, 212.0, 134.0),
            ],
        ),
        (
            "plate_11_hri_screen_and_audio.stl",
            "PETG",
            "Ultra HRI pack: front +15-deg 4\"C/rear 5\"H neck collar, XVF3800 tray & fallback neck shelf",
            [
                ("xvf3800_tray_mount.stl", rotate_tris_z(custom_tris["xvf3800_tray_mount"], 180.0), 0.0, 0.0),
                ("neck_collar_symmetric_front15_4c_rear_5h.stl", custom_tris["neck_collar_symmetric_front15_4c_rear_5h"], 140.0, 0.0),
                ("xvf3800_neck_fallback_mount.stl", custom_tris["xvf3800_neck_fallback_mount"], 127.0, 117.0),
            ],
        ),
    ]

    plates_manifest = []
    for idx, (plate_fname, filament, desc, placements) in enumerate(plates_def, start=1):
        plate_tris, meta = pack_plate(placements, plate_fname)
        out_path = PLATE_DIR / plate_fname
        write_binary_stl(out_path, plate_tris)
        rt = read_stl_tris(out_path)
        st = manifold_stats_f32(rt)
        assert st["watertight"], f"Written plate not watertight: {out_path} ({st})"
        ext = tris_extents(rt)
        plates_manifest.append({
            "plate_num": idx,
            "file": f"plate/{plate_fname}",
            "filament": filament,
            "description": desc,
            "part_count": len(placements),
            "extent_mm": [round(float(ext[i]), 2) for i in range(3)],
            "volume_cm3": round(float(st["volume"] / 1000.0), 2),
            "faces": int(len(rt)),
            "sha256": sha256(out_path),
            "items": meta,
        })
        print(
            f"  [OK] Plate {idx:02d} ({filament:7s}): {plate_fname:42s} "
            f"{len(placements):2d} pcs | bbox={plates_manifest[-1]['extent_mm']} mm"
        )

    # Confirm zero .3mf or .gcode anywhere under print-stl/
    forbidden = list(PRINT_DIR.rglob("*.3mf")) + list(PRINT_DIR.rglob("*.gcode"))
    if forbidden:
        raise RuntimeError(f"Forbidden .3mf/.gcode files found under print-stl/: {forbidden}")

    manifest = {
        "schema_version": "1.0.0",
        "project": "XLeRobot Pure Binary STL Print Pack (11 Plates · Bambu 256x256)",
        "safe_box_mm": [SAFE_BOX_MM, SAFE_BOX_MM, SAFE_BOX_MM],
        "format": "Pure Binary STL only (zero .3mf, zero .gcode)",
        "custom_parts": custom_manifest,
        "plates": plates_manifest,
    }
    (PRINT_DIR / "print_pack_manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(f"\nBuilt {len(custom_manifest)} custom parts (.step + .stl) and {len(plates_manifest)} pure binary .stl plates.")


if __name__ == "__main__":
    main()

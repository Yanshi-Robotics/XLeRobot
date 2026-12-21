#!/usr/bin/env python3
"""Independent CAD & Manufacturing Gate Verifier (G_CAD_10_10) for yanshi-hardware.

Uses Python stdlib + CadQuery/OCP + NumPy (zero trimesh dependency; identical
edge-manifold watertightness math).

Verifies ALL generated B-Rep .step, 2D .dxf, and pure binary .stl deliverables:
  1. Watertight manifold check (every welded undirected edge shared by 2 faces,
     positive signed volume, strictly pure binary STL format)
  2. Z=0 bed contact check (|z_min| <= 0.05 mm and Z=0 downward bed contact area >= 100.0 mm^2)
  3. Bambu 242x242x242 mm safe bounding-box check across all 8 printable STLs & 11 plates
  4. Real OpenCASCADE (OCP) B-Rep wall-thickness probes via BRepIntCurveSurface_Inter +
     BRepClass3d_SolidClassifier (>= 3.0 mm metal / >= 1.8 mm plastic)
  5. Zero floating disconnected shells (clustered physical part grounding at Z=0)
  6. Dual-directory JLC Sheet-Metal v3 .step/.dxf parity & DXF integrity
  7. Zero .3mf or .gcode files anywhere under yanshi-hardware/print-stl/

Writes yanshi-hardware/cad_verification_report.json and exits 0 ONLY if ALL checks PASS.
"""

from __future__ import annotations

import hashlib
import json
import os
import struct
import sys
from collections import defaultdict
from pathlib import Path

sys.dont_write_bytecode = True

import cadquery as cq
import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepIntCurveSurface import BRepIntCurveSurface_Inter
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
from OCP.TopAbs import TopAbs_IN


# ==============================================================================
# Paths & Gate Thresholds
# ==============================================================================
HW_EXT_DIR = Path(__file__).resolve().parent
JLC_EXPORT_DIR = HW_EXT_DIR / "jlc-sheet-metal-v3" / "exports"
PRINT_STL_DIR = HW_EXT_DIR / "print-stl"
PLATE_DIR = PRINT_STL_DIR / "plate"
STEP_PLASTIC_DIR = PRINT_STL_DIR / "step"
REPORT_PATH = HW_EXT_DIR / "cad_verification_report.json"

SEASON_ROOT = HW_EXT_DIR.parents[2] if len(HW_EXT_DIR.parents) >= 3 else HW_EXT_DIR
JLC_MIRROR_DIR = Path(
    os.environ.get(
        "XLEROBOT_JLC_MIRROR_DIR",
        str(SEASON_ROOT / "01-硬件与打印件" / "DDSM115-connector" / "jlc-v3"),
    )
)

SAFE_BOX_MM = 242.0
SAFE_BOX_TOL = 0.05
ZMIN_TOL_MM = 0.05
MIN_BED_CONTACT_MM2 = 100.0
MIN_METAL_WALL_MM = 3.0
MIN_PLASTIC_WALL_MM = 1.8
WALL_NUM_TOL = 0.02

EXPECTED_JLC_PARTS = [
    "jlc_v3_slide_plate_outer_4mm_5052",
    "jlc_v3_slide_plate_inner_6mm_5052",
    "jlc_v3_clamp_l_bracket_3mm_304",
]

EXPECTED_CUSTOM_STLS = [
    "00-first-print-30min-tolerance-coupon/xlerobot_tolerance_coupon.stl",
    "original/gemini335_head_mount.stl",
    "original/d435i_head_mount.stl",
    "original/neck_collar_symmetric_front15_4c_rear_5h.stl",
    "original/xvf3800_tray_mount.stl",
    "original/xvf3800_neck_fallback_mount.stl",
    "original/estop_20a_bracket.stl",
    "original/rdk_x5_tray_cradle.stl",
]

EXPECTED_PLATES = [
    "plate_01_calibration_and_gauges.stl",
    "plate_02_armbase_rails.stl",
    "plate_03_armbase_spine_and_discs.stl",
    "plate_04_head_neck_pillar.stl",
    "plate_05_head_gimbal_and_rgbd_mounts.stl",
    "plate_06_follower_arm_left.stl",
    "plate_07_follower_arm_right.stl",
    "plate_08_tpu95a_finray_fingers.stl",
    "plate_09_leader_arm_second.stl",
    "plate_10_compute_power_and_estop.stl",
    "plate_11_hri_screen_and_audio.stl",
]


# ==============================================================================
# Pure-NumPy Binary STL & Manifold / Floating-Shell Probes
# ==============================================================================
def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_pure_binary_stl(path: Path) -> tuple[bool, np.ndarray]:
    """Return (is_pure_binary_stl, tris_float64[N, 3, 3])."""
    raw = path.read_bytes()
    if len(raw) < 84:
        return False, np.zeros((0, 3, 3), dtype=np.float64)
    n_tris = struct.unpack("<I", raw[80:84])[0]
    if n_tris == 0 or len(raw) != 84 + n_tris * 50:
        return False, np.zeros((0, 3, 3), dtype=np.float64)
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    tris = np.frombuffer(raw[84:], dtype=dt)["v"].astype(np.float64).copy()
    return True, tris


def analyze_watertight_and_volume(tris: np.ndarray) -> dict:
    if len(tris) == 0:
        return {"watertight": False, "volume_mm3": 0.0, "open_edges": 0, "nonmanifold_edges": 0}
    v32 = tris.astype(np.float32).reshape(-1, 3)
    _, inv = np.unique(v32, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    valid = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])
    faces = faces[valid]
    if len(faces) == 0:
        return {"watertight": False, "volume_mm3": 0.0, "open_edges": 0, "nonmanifold_edges": 0}

    edges = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    edges_sorted = np.sort(edges, axis=1)
    _, counts = np.unique(edges_sorted, axis=0, return_counts=True)
    open_edges = int(np.sum(counts == 1))
    nonmanifold_edges = int(np.sum(counts > 2))

    vt = tris[valid]
    v0, v1, v2 = vt[:, 0], vt[:, 1], vt[:, 2]
    vol = float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)
    return {
        "watertight": (open_edges == 0) and (nonmanifold_edges == 0) and (vol > 0.0),
        "volume_mm3": vol,
        "open_edges": open_edges,
        "nonmanifold_edges": nonmanifold_edges,
    }


def compute_bed_contact_area_mm2(tris: np.ndarray, z_tol: float = 0.12) -> float:
    """Exact area (mm^2) of downward-facing triangles resting on the Z=0 build plate."""
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    cr = np.cross(v1 - v0, v2 - v0)
    dbl_area = np.linalg.norm(cr, axis=1)
    areas = 0.5 * dbl_area
    nz = np.divide(cr[:, 2], np.maximum(dbl_area, 1e-12))
    z_max_tri = tris[:, :, 2].max(axis=1)
    z_min_tri = tris[:, :, 2].min(axis=1)
    mask = (nz < -0.95) & (z_max_tri <= z_tol) & (z_min_tri >= -z_tol)
    return float(areas[mask].sum())


def split_connected_shells_bounds(tris: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
    """Fast pure-NumPy connected-component split returning [(min_xyz, max_xyz), ...] per shell."""
    n_f = len(tris)
    if n_f == 0:
        return []
    v32 = tris.astype(np.float32).reshape(-1, 3)
    _, inv = np.unique(v32, axis=0, return_inverse=True)
    fv = inv.reshape(n_f, 3)
    parent = list(range(n_f))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    vf: dict[int, int] = {}
    for fi in range(n_f):
        for vi in (int(fv[fi, 0]), int(fv[fi, 1]), int(fv[fi, 2])):
            other = vf.get(vi)
            if other is not None:
                ra, rb = find(fi), find(other)
                if ra != rb:
                    parent[ra] = rb
            else:
                vf[vi] = fi

    groups: dict[int, list[int]] = defaultdict(list)
    for fi in range(n_f):
        groups[find(fi)].append(fi)

    out = []
    for idxs in groups.values():
        pts = tris[idxs].reshape(-1, 3)
        out.append((pts.min(axis=0), pts.max(axis=0)))
    return out


def cluster_floating_shell_check(tris: np.ndarray, single_part: bool) -> dict:
    """Group connected mesh shells into physical part clusters via 3D AABB overlap and verify
    every cluster sits cleanly on Z=0 (zero floating disconnected shells)."""
    bounds = split_connected_shells_bounds(tris)
    n_comps = len(bounds)
    if n_comps == 0:
        return {"component_count": 0, "cluster_count": 0, "floating_clusters": [{"reason": "empty"}], "pass": False}

    parent = list(range(n_comps))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    eps = 0.1
    for i in range(n_comps):
        bi0, bi1 = bounds[i]
        for j in range(i + 1, n_comps):
            bj0, bj1 = bounds[j]
            if (
                bi0[0] <= bj1[0] + eps and bi1[0] >= bj0[0] - eps
                and bi0[1] <= bj1[1] + eps and bi1[1] >= bj0[1] - eps
                and bi0[2] <= bj1[2] + eps and bi1[2] >= bj0[2] - eps
            ):
                ri, rj = find(i), find(j)
                if ri != rj:
                    parent[ri] = rj

    clusters: dict[int, list[int]] = defaultdict(list)
    for i in range(n_comps):
        clusters[find(i)].append(i)

    floating = []
    max_cluster_zmin = -1e9
    for cid, idxs in clusters.items():
        zmin = min(float(bounds[k][0][2]) for k in idxs)
        max_cluster_zmin = max(max_cluster_zmin, zmin)
        if abs(zmin) > ZMIN_TOL_MM:
            floating.append({"cluster_id": int(cid), "shells": len(idxs), "zmin_mm": round(zmin, 4)})

    passed = (len(floating) == 0) and ((len(clusters) == 1) if single_part else (len(clusters) >= 1))
    return {
        "component_count": n_comps,
        "cluster_count": len(clusters),
        "max_cluster_zmin_mm": round(max_cluster_zmin, 4),
        "floating_clusters": floating,
        "pass": passed,
    }


# ==============================================================================
# Real OpenCASCADE (OCP) B-Rep Wall-Thickness Probe
# ==============================================================================
def ocp_probe_wall_thickness(solid: cq.Solid, min_required_mm: float) -> dict:
    """Real OpenCASCADE (OCP) B-Rep wall-thickness probe using BRepIntCurveSurface_Inter
    and BRepClass3d_SolidClassifier across all structural planar and cylindrical faces."""
    topo_solid = solid.wrapped
    clf = BRepClass3d_SolidClassifier(topo_solid)
    inter = BRepIntCurveSurface_Inter()

    wall_samples: list[float] = []
    probed_faces = 0

    for face in solid.Faces():
        gtype = face.geomType()
        area = face.Area()
        if gtype not in ("PLANE", "CYLINDER") or area < 12.0:
            continue

        tess_tol = 0.25 if gtype == "PLANE" else 0.015
        verts, tris = face.tessellate(tess_tol)
        if not tris:
            continue
        pts = np.array([[v.x, v.y, v.z] for v in verts], dtype=np.float64)
        idx = np.array(tris, dtype=np.int64)
        v0, v1, v2 = pts[idx[:, 0]], pts[idx[:, 1]], pts[idx[:, 2]]
        tri_areas = 0.5 * np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
        order = np.argsort(-tri_areas)

        min_tri_area = 0.5 if gtype == "PLANE" else 0.1
        face_hits: list[float] = []
        picked = 0
        for ti in order:
            if picked >= 6 or tri_areas[ti] < min_tri_area:
                break
            c = (v0[ti] + v1[ti] + v2[ti]) / 3.0
            try:
                nv = face.normalAt(cq.Vector(float(c[0]), float(c[1]), float(c[2])))
            except Exception:
                continue
            n_arr = np.array([nv.x, nv.y, nv.z], dtype=np.float64)
            n_norm = float(np.linalg.norm(n_arr))
            if n_norm < 1e-9:
                continue
            n_arr /= n_norm

            probe_eps = 0.08
            p_plus = c + probe_eps * n_arr
            p_minus = c - probe_eps * n_arr
            clf.Perform(gp_Pnt(float(p_plus[0]), float(p_plus[1]), float(p_plus[2])), 1e-6)
            in_plus = (clf.State() == TopAbs_IN)
            clf.Perform(gp_Pnt(float(p_minus[0]), float(p_minus[1]), float(p_minus[2])), 1e-6)
            in_minus = (clf.State() == TopAbs_IN)

            if in_plus and not in_minus:
                d_in = n_arr
                c_in = p_plus
            elif in_minus and not in_plus:
                d_in = -n_arr
                c_in = p_minus
            else:
                continue

            picked += 1
            line = gp_Lin(
                gp_Pnt(float(c_in[0]), float(c_in[1]), float(c_in[2])),
                gp_Dir(float(d_in[0]), float(d_in[1]), float(d_in[2])),
            )
            inter.Init(topo_solid, line, 1e-6)

            w_fwd = None
            hit_face_fwd = None
            w_bwd = None
            while inter.More():
                w = float(inter.W())
                if w > 1e-4:
                    if w_fwd is None or w < w_fwd:
                        w_fwd = w
                        hit_face_fwd = inter.Face()
                elif w < -1e-4:
                    d_back = -w
                    if w_bwd is None or d_back < w_bwd:
                        w_bwd = d_back
                inter.Next()

            if w_fwd is None or w_bwd is None or hit_face_fwd is None:
                continue

            thickness = w_fwd + w_bwd
            p_mid = c_in + (0.5 * (w_fwd - w_bwd)) * d_in
            clf.Perform(gp_Pnt(float(p_mid[0]), float(p_mid[1]), float(p_mid[2])), 1e-6)
            if clf.State() != TopAbs_IN:
                continue

            # Filter oblique 45-deg countersinks/chamfers and 90-deg tangent fillet chords
            # (parallel walls have |dot|=1.0, 15-deg tilted boss has |dot|=0.966 >= 0.82)
            p_hit = c_in + w_fwd * d_in
            try:
                hit_cq_face = cq.Face(hit_face_fwd)
                nh = hit_cq_face.normalAt(cq.Vector(float(p_hit[0]), float(p_hit[1]), float(p_hit[2])))
                nh_arr = np.array([nh.x, nh.y, nh.z], dtype=np.float64)
                nh_norm = float(np.linalg.norm(nh_arr))
                if nh_norm > 1e-9:
                    nh_arr /= nh_norm
                    if abs(float(np.dot(d_in, nh_arr))) < 0.82:
                        continue
            except Exception:
                pass

            face_hits.append(thickness)

        if face_hits:
            probed_faces += 1
            wall_samples.extend(face_hits)

    if not wall_samples:
        return {
            "probed_faces": probed_faces,
            "valid_rays": 0,
            "min_wall_mm": 0.0,
            "p10_wall_mm": 0.0,
            "median_wall_mm": 0.0,
            "threshold_mm": min_required_mm,
            "pass": False,
        }

    arr = np.array(wall_samples, dtype=np.float64)
    min_w = float(arr.min())
    p10_w = float(np.percentile(arr, 10))
    med_w = float(np.median(arr))
    passed = (len(wall_samples) >= 6) and (min_w >= (min_required_mm - WALL_NUM_TOL))
    return {
        "probed_faces": probed_faces,
        "valid_rays": int(len(wall_samples)),
        "min_wall_mm": round(min_w, 3),
        "p10_wall_mm": round(p10_w, 3),
        "median_wall_mm": round(med_w, 3),
        "threshold_mm": min_required_mm,
        "pass": passed,
    }


def verify_stl_file(stl_path: Path, single_part: bool) -> dict:
    if not stl_path.exists():
        return {"file": stl_path.name, "exists": False, "pass": False}

    binary_ok, tris = read_pure_binary_stl(stl_path)
    if not binary_ok or len(tris) == 0:
        return {"file": str(stl_path.relative_to(HW_EXT_DIR)), "exists": True, "pure_binary_stl": False, "pass": False}

    mf = analyze_watertight_and_volume(tris)
    watertight = bool(mf["watertight"])
    vol = float(mf["volume_mm3"])
    vol_ok = vol > 0.0

    pts = tris.reshape(-1, 3)
    b0, b1 = pts.min(axis=0), pts.max(axis=0)
    ext = b1 - b0
    zmin = float(b0[2])
    zmin_ok = abs(zmin) <= ZMIN_TOL_MM
    bed_area = compute_bed_contact_area_mm2(tris)
    bed_ok = bed_area >= MIN_BED_CONTACT_MM2

    bbox_ext_ok = (
        float(ext[0]) <= SAFE_BOX_MM + SAFE_BOX_TOL
        and float(ext[1]) <= SAFE_BOX_MM + SAFE_BOX_TOL
        and float(ext[2]) <= SAFE_BOX_MM + SAFE_BOX_TOL
    )
    bbox_pos_ok = (
        float(b0[0]) >= -SAFE_BOX_TOL and float(b1[0]) <= SAFE_BOX_MM + SAFE_BOX_TOL
        and float(b0[1]) >= -SAFE_BOX_TOL and float(b1[1]) <= SAFE_BOX_MM + SAFE_BOX_TOL
        and float(b1[2]) <= SAFE_BOX_MM + SAFE_BOX_TOL
    )
    bbox_ok = bbox_ext_ok and bbox_pos_ok
    shell_chk = cluster_floating_shell_check(tris, single_part=single_part)

    passed = binary_ok and watertight and vol_ok and zmin_ok and bed_ok and bbox_ok and shell_chk["pass"]
    return {
        "file": str(stl_path.relative_to(HW_EXT_DIR)),
        "exists": True,
        "pure_binary_stl": binary_ok,
        "watertight": watertight,
        "open_edges": mf["open_edges"],
        "nonmanifold_edges": mf["nonmanifold_edges"],
        "volume_cm3": round(vol / 1000.0, 2),
        "faces": int(len(tris)),
        "bounds_min_mm": [round(float(b0[i]), 3) for i in range(3)],
        "bounds_max_mm": [round(float(b1[i]), 3) for i in range(3)],
        "extent_mm": [round(float(ext[i]), 2) for i in range(3)],
        "zmin_ok": zmin_ok,
        "bed_contact_mm2": round(bed_area, 1),
        "bed_contact_ok": bed_ok,
        "bambu_242_safe_box_ok": bbox_ok,
        "floating_shell_check": shell_chk,
        "sha256": sha256(stl_path),
        "pass": passed,
    }


def verify_step_file(step_path: Path, min_wall_mm: float, category: str) -> dict:
    if not step_path.exists():
        return {"file": step_path.name, "exists": False, "pass": False}
    shape = cq.importers.importStep(str(step_path))
    solids = shape.val().Solids()
    single_valid = (len(solids) == 1) and bool(solids[0].isValid()) and (solids[0].Volume() > 0.0)
    if not single_valid:
        return {
            "file": str(step_path.relative_to(HW_EXT_DIR)),
            "exists": True,
            "single_valid_solid": False,
            "pass": False,
        }
    sol = solids[0]
    bb = sol.BoundingBox()
    wall_probe = ocp_probe_wall_thickness(sol, min_wall_mm)
    passed = single_valid and wall_probe["pass"]
    return {
        "file": str(step_path.relative_to(HW_EXT_DIR)),
        "category": category,
        "exists": True,
        "single_valid_solid": single_valid,
        "volume_cm3": round(sol.Volume() / 1000.0, 2),
        "bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
        "ocp_wall_thickness_probe": wall_probe,
        "sha256": sha256(step_path),
        "pass": passed,
    }


# ==============================================================================
# Main Runner
# ==============================================================================
def main() -> None:
    print("=== G_CAD_10_10 Verification Suite · yanshi-hardware ===")
    failures: list[str] = []

    # 1. Zero .3mf or .gcode under print-stl/
    found_3mf = [str(p.relative_to(HW_EXT_DIR)) for p in PRINT_STL_DIR.rglob("*.3mf")]
    found_gcode = [str(p.relative_to(HW_EXT_DIR)) for p in PRINT_STL_DIR.rglob("*.gcode")]
    zero_forbidden_ok = (len(found_3mf) == 0 and len(found_gcode) == 0)
    if not zero_forbidden_ok:
        failures.append(f"Forbidden .3mf/.gcode found under print-stl/: 3mf={found_3mf}, gcode={found_gcode}")

    # 2. Verify all 3 JLC Sheet-Metal v3 .step & .dxf + mirror sync
    print("\n[1/4] Verifying JLC Sheet-Metal v3 B-Rep .step, 2D .dxf & OCP wall thickness (>= 3.0 mm)...")
    jlc_results = []
    for name in EXPECTED_JLC_PARTS:
        step_p = JLC_EXPORT_DIR / f"{name}.step"
        dxf_p = JLC_EXPORT_DIR / f"{name}.dxf"
        rec = verify_step_file(step_p, MIN_METAL_WALL_MM, "metal_jlc_v3")
        dxf_ok = False
        dxf_bytes = 0
        if dxf_p.exists():
            dxf_txt = dxf_p.read_text(encoding="utf-8", errors="ignore")
            dxf_bytes = dxf_p.stat().st_size
            dxf_ok = (dxf_bytes > 200) and ("ENTITIES" in dxf_txt) and ("EOF" in dxf_txt)
        mirror_ok = True
        if JLC_MIRROR_DIR.exists():
            m_step = JLC_MIRROR_DIR / f"{name}.step"
            m_dxf = JLC_MIRROR_DIR / f"{name}.dxf"
            mirror_ok = (
                m_step.exists() and m_dxf.exists()
                and sha256(m_step) == sha256(step_p)
                and sha256(m_dxf) == sha256(dxf_p)
            )
        rec["dxf_valid"] = dxf_ok
        rec["dxf_bytes"] = dxf_bytes
        rec["mirror_synced"] = mirror_ok
        rec["pass"] = bool(rec["pass"] and dxf_ok and mirror_ok)
        jlc_results.append(rec)
        status = "PASS" if rec["pass"] else "FAIL"
        wp = rec.get("ocp_wall_thickness_probe", {})
        print(
            f"  [{status}] {name:36s} min_wall={wp.get('min_wall_mm', 0):.2f} mm "
            f"(rays={wp.get('valid_rays', 0)}) | dxf={dxf_ok} | mirror={mirror_ok}"
        )
        if not rec["pass"]:
            failures.append(f"JLC metal check failed: {name}")

    # 3. Verify all 8 custom upper-body plastic B-Rep .step files (OCP wall >= 1.8 mm)
    print("\n[2/4] Verifying 8 custom plastic B-Rep .step solids (OCP wall thickness >= 1.8 mm)...")
    plastic_step_results = []
    for rel_stl in EXPECTED_CUSTOM_STLS:
        stem = Path(rel_stl).stem
        step_p = STEP_PLASTIC_DIR / f"{stem}.step"
        rec = verify_step_file(step_p, MIN_PLASTIC_WALL_MM, "plastic_petg_custom")
        plastic_step_results.append(rec)
        status = "PASS" if rec["pass"] else "FAIL"
        wp = rec.get("ocp_wall_thickness_probe", {})
        print(
            f"  [{status}] {stem:42s} min_wall={wp.get('min_wall_mm', 0):.2f} mm "
            f"(rays={wp.get('valid_rays', 0)}, p10={wp.get('p10_wall_mm', 0):.2f} mm)"
        )
        if not rec["pass"]:
            failures.append(f"Plastic B-Rep wall check failed: {stem}")

    # 4. Verify all 8 individual custom STLs (single-part manifold, Z=0 bed >= 100 mm2, <= 242^3)
    print("\n[3/4] Verifying 8 individual pure binary .stl parts...")
    custom_stl_results = []
    for rel_stl in EXPECTED_CUSTOM_STLS:
        stl_p = PRINT_STL_DIR / rel_stl
        rec = verify_stl_file(stl_p, single_part=True)
        custom_stl_results.append(rec)
        status = "PASS" if rec["pass"] else "FAIL"
        print(
            f"  [{status}] {Path(rel_stl).name:46s} wt={rec.get('watertight')} "
            f"bed={rec.get('bed_contact_mm2', 0):6.1f} mm2 bbox={rec.get('extent_mm')}"
        )
        if not rec["pass"]:
            failures.append(f"Custom STL check failed: {rel_stl}")

    # 5. Verify all 11 Bambu 256x256 pure binary .stl plates
    print("\n[4/4] Verifying all 11 pure binary .stl Bambu print plates (safe box <= 242x242x242 mm)...")
    plate_results = []
    for pname in EXPECTED_PLATES:
        stl_p = PLATE_DIR / pname
        rec = verify_stl_file(stl_p, single_part=False)
        plate_results.append(rec)
        status = "PASS" if rec["pass"] else "FAIL"
        sh = rec.get("floating_shell_check", {})
        print(
            f"  [{status}] {pname:42s} wt={rec.get('watertight')} "
            f"bed={rec.get('bed_contact_mm2', 0):7.1f} mm2 clusters={sh.get('cluster_count', 0)} "
            f"float={len(sh.get('floating_clusters', []))} bbox={rec.get('extent_mm')}"
        )
        if not rec["pass"]:
            failures.append(f"Print plate check failed: {pname}")

    all_passed = (len(failures) == 0)
    report = {
        "gate": "G_CAD_10_10",
        "overall_status": "PASS" if all_passed else "FAIL",
        "thresholds": {
            "bambu_safe_box_mm": [SAFE_BOX_MM, SAFE_BOX_MM, SAFE_BOX_MM],
            "zmin_tol_mm": ZMIN_TOL_MM,
            "min_bed_contact_mm2": MIN_BED_CONTACT_MM2,
            "min_metal_wall_mm": MIN_METAL_WALL_MM,
            "min_plastic_wall_mm": MIN_PLASTIC_WALL_MM,
        },
        "summary": {
            "jlc_metal_parts_checked": len(jlc_results),
            "jlc_metal_parts_passed": sum(1 for r in jlc_results if r["pass"]),
            "plastic_brep_steps_checked": len(plastic_step_results),
            "plastic_brep_steps_passed": sum(1 for r in plastic_step_results if r["pass"]),
            "custom_stls_checked": len(custom_stl_results),
            "custom_stls_passed": sum(1 for r in custom_stl_results if r["pass"]),
            "plates_checked": len(plate_results),
            "plates_passed": sum(1 for r in plate_results if r["pass"]),
            "forbidden_3mf_count": len(found_3mf),
            "forbidden_gcode_count": len(found_gcode),
            "zero_forbidden_files_ok": zero_forbidden_ok,
            "failure_count": len(failures),
        },
        "failures": failures,
        "jlc_metal_v3": jlc_results,
        "plastic_brep_steps": plastic_step_results,
        "custom_stls": custom_stl_results,
        "print_plates": plate_results,
    }
    REPORT_PATH.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print("\n============================================================")
    print(f"G_CAD_10_10 RESULT: {report['overall_status']} (failures={len(failures)})")
    print(f"Report written to: {REPORT_PATH.name}")
    print("============================================================")
    if not all_passed:
        for msg in failures:
            print(f"  FAILURE: {msg}", file=sys.stderr)
        sys.exit(1)
    sys.exit(0)


if __name__ == "__main__":
    main()

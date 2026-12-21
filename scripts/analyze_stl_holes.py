#!/usr/bin/env python3
"""
STL Screw-Hole Detector & Analyzer (axis-independent).

Loads binary or ASCII STL files, automatically discovers dominant part axes
(so parts rotated off X/Y/Z are handled seamlessly), slices the mesh along each
axis, detects circular interior holes, refines exact diameters and depths,
maps hole diameters to metric screw recommendations, and saves annotated
orthographic plots for visual verification.

Usage:
    python3 scripts/analyze_stl_holes.py cad/mg90/files/tibia-b.stl cad/mg90/files/tibia-f.stl
"""

import argparse
import math
import os
import struct
from collections import defaultdict
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

# Use non-interactive backend and writable cache dir if needed
os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle


# ---------------------------------------------------------------------------
# STL Loading (Binary & ASCII)
# ---------------------------------------------------------------------------

def load_stl(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Load an STL file (binary or ASCII).

    Returns:
        triangles: (N, 3, 3) float64 array of vertex coordinates.
        normals:   (N, 3) float64 array of unit geometric face normals.
    """
    with open(path, "rb") as f:
        data = f.read()

    if len(data) >= 84:
        n_tris = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * n_tris:
            dt = np.dtype([
                ("normal", "<f4", (3,)),
                ("v", "<f4", (3, 3)),
                ("attr", "<u2"),
            ])
            arr = np.frombuffer(data, dtype=dt, offset=84, count=n_tris)
            tris = arr["v"].astype(np.float64)
            return _clean_triangles(tris)

    # Fallback: ASCII STL
    text = data.decode("utf-8", errors="ignore")
    verts = []
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("vertex"):
            parts = s.split()
            if len(parts) >= 4:
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
    if len(verts) % 3 != 0 or len(verts) == 0:
        raise ValueError(f"Failed to parse STL file: {path}")
    tris = np.array(verts, dtype=np.float64).reshape(-1, 3, 3)
    return _clean_triangles(tris)


def _clean_triangles(tris: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    cross = np.cross(e1, e2)
    norms = np.linalg.norm(cross, axis=1)
    valid = norms > 1e-10
    tris = tris[valid]
    normals = cross[valid] / norms[valid, None]
    return tris, normals


# ---------------------------------------------------------------------------
# Axis Discovery (handles off-axis / rotated parts)
# ---------------------------------------------------------------------------

def discover_candidate_axes(
    tris: np.ndarray,
    normals: np.ndarray,
    angle_tol_deg: float = 3.0,
    min_area_frac: float = 0.015,
    max_axes: int = 8,
) -> List[np.ndarray]:
    """Find dominant planar face normals (unsigned), plus PCA & world axes."""
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    areas = 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1)
    total_area = float(np.sum(areas))

    # Canonicalize normals to upper hemisphere so +n and -n merge
    canon = normals.copy()
    flip = (
        (canon[:, 2] < -1e-6)
        | ((np.abs(canon[:, 2]) <= 1e-6) & (canon[:, 1] < -1e-6))
        | ((np.abs(canon[:, 2]) <= 1e-6) & (np.abs(canon[:, 1]) <= 1e-6) & (canon[:, 0] < 0))
    )
    canon[flip] *= -1.0

    # Quantize to 2-degree bins to aggregate quickly
    order = np.argsort(-areas)
    cos_tol = math.cos(math.radians(angle_tol_deg))

    clusters_dir: List[np.ndarray] = []
    clusters_area: List[float] = []

    for idx in order:
        n = canon[idx]
        a = areas[idx]
        matched = False
        for ci, cdir in enumerate(clusters_dir):
            if abs(float(np.dot(n, cdir))) >= cos_tol:
                sign = 1.0 if np.dot(n, cdir) >= 0 else -1.0
                new_vec = cdir * clusters_area[ci] + sign * n * a
                clusters_area[ci] += a
                clusters_dir[ci] = new_vec / np.linalg.norm(new_vec)
                matched = True
                break
        if not matched:
            clusters_dir.append(n.copy())
            clusters_area.append(float(a))

    # Keep significant planar clusters
    axes: List[np.ndarray] = []
    for cdir, carea in sorted(zip(clusters_dir, clusters_area), key=lambda x: -x[1]):
        if carea / total_area >= min_area_frac:
            axes.append(cdir / np.linalg.norm(cdir))
        if len(axes) >= max_axes:
            break

    # Also add PCA principal axes (in case part is rotated with small flat faces)
    pts = tris.reshape(-1, 3)
    centered = pts - pts.mean(axis=0)
    cov = np.cov(centered.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    for k in range(3):
        v = eigvecs[:, k]
        v = v / np.linalg.norm(v)
        if not any(abs(float(np.dot(v, a))) >= cos_tol for a in axes):
            axes.append(v)

    # Ensure world axes are represented if not already close
    for w in np.eye(3):
        if not any(abs(float(np.dot(w, a))) >= cos_tol for a in axes):
            axes.append(w)

    return axes


def orthonormal_basis(axis: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return right-handed orthonormal basis (e1, e2, u) with u = normalize(axis)."""
    u = axis / np.linalg.norm(axis)
    ref = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(ref, u)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)
    return e1, e2, u


# ---------------------------------------------------------------------------
# 2D Slicing & Contour Extraction
# ---------------------------------------------------------------------------

def slice_mesh_at_z(
    tris_local: np.ndarray,
    normals_local: np.ndarray,
    z0: float,
) -> List[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Intersect local-frame triangles with plane z = z0.

    Returns list of (p0_2d, p1_2d, n_2d) segments.
    """
    zs = tris_local[:, :, 2]
    zmin = zs.min(axis=1)
    zmax = zs.max(axis=1)
    mask = (zmin < z0) & (zmax > z0)
    if not np.any(mask):
        return []

    sub_tris = tris_local[mask]
    sub_norms = normals_local[mask]
    segments = []

    for tri, n in zip(sub_tris, sub_norms):
        d = tri[:, 2] - z0
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            di, dj = d[i], d[j]
            if (di < 0 and dj > 0) or (di > 0 and dj < 0):
                t = di / (di - dj)
                p = tri[i, :2] + t * (tri[j, :2] - tri[i, :2])
                pts.append(p)
            elif di == 0.0 and dj != 0.0:
                pts.append(tri[i, :2])
        if len(pts) >= 2:
            p0, p1 = pts[0], pts[1]
            if np.linalg.norm(p1 - p0) > 1e-7:
                n2 = n[:2]
                n2_len = np.linalg.norm(n2)
                if n2_len > 1e-8:
                    n2 = n2 / n2_len
                segments.append((p0, p1, n2))
    return segments


def chain_segments_to_loops(
    segments: List[Tuple[np.ndarray, np.ndarray, np.ndarray]],
    snap_tol: float = 1e-3,
) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Chain 2D line segments into closed loops.

    Returns list of (loop_pts (M, 2), seg_normals (M, 2)).
    """
    if not segments:
        return []

    def key(pt: np.ndarray) -> Tuple[int, int]:
        return (int(round(pt[0] / snap_tol)), int(round(pt[1] / snap_tol)))

    adj = defaultdict(list)
    for idx, (p0, p1, n2) in enumerate(segments):
        k0, k1 = key(p0), key(p1)
        if k0 == k1:
            continue
        adj[k0].append((idx, 0, k1, p0, p1, n2))
        adj[k1].append((idx, 1, k0, p1, p0, n2))

    used = set()
    loops = []

    for start_idx, (sp0, sp1, sn2) in enumerate(segments):
        if start_idx in used:
            continue
        k_start = key(sp0)
        k_curr = key(sp1)
        if k_start == k_curr:
            used.add(start_idx)
            continue

        used.add(start_idx)
        pts = [sp0, sp1]
        norms = [sn2]

        closed = False
        while True:
            if k_curr == k_start:
                closed = True
                break
            nxt = None
            for cand in adj[k_curr]:
                c_idx = cand[0]
                if c_idx not in used:
                    nxt = cand
                    break
            if nxt is None:
                break
            c_idx, _, k_next, _, p_next, c_n2 = nxt
            used.add(c_idx)
            pts.append(p_next)
            norms.append(c_n2)
            k_curr = k_next

        if closed and len(pts) >= 4:
            # Drop duplicate closing vertex
            loop_pts = np.array(pts[:-1], dtype=np.float64)
            loop_norms = np.array(norms, dtype=np.float64)
            loops.append((loop_pts, loop_norms))

    return loops


def point_in_polygon(pt: np.ndarray, poly: np.ndarray) -> bool:
    """Standard ray-casting point-in-polygon test."""
    x, y = pt[0], pt[1]
    n = len(poly)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i, 0], poly[i, 1]
        xj, yj = poly[j, 0], poly[j, 1]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-15) + xi):
            inside = not inside
        j = i
    return inside


def fit_circle_kasa(pts: np.ndarray) -> Tuple[float, float, float, float, float]:
    """Algebraic least-squares circle fit (Kasa).

    Returns: (cx, cy, radius, rms_err, max_err).
    """
    x = pts[:, 0]
    y = pts[:, 1]
    A = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    b = x * x + y * y
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy, d = sol
    r_sq = cx * cx + cy * cy + d
    if r_sq <= 0:
        return float(cx), float(cy), 0.0, 1e9, 1e9
    r = math.sqrt(r_sq)
    dists = np.sqrt((x - cx) ** 2 + (y - cy) ** 2)
    errs = np.abs(dists - r)
    return float(cx), float(cy), float(r), float(np.sqrt(np.mean(errs ** 2))), float(np.max(errs))


def polygon_area_perimeter(pts: np.ndarray) -> Tuple[float, float]:
    x = pts[:, 0]
    y = pts[:, 1]
    area = 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))
    diffs = np.roll(pts, -1, axis=0) - pts
    perim = float(np.sum(np.linalg.norm(diffs, axis=1)))
    return area, perim


# ---------------------------------------------------------------------------
# Hole Detection & 3D Grouping
# ---------------------------------------------------------------------------

@dataclass
class SliceCircle:
    z: float
    cx: float
    cy: float
    radius: float
    n_verts: int
    circularity: float
    rms_err: float
    inward_score: float


@dataclass
class DetectedHole:
    axis_idx: int
    axis: np.ndarray
    e1: np.ndarray
    e2: np.ndarray
    cx: float
    cy: float
    z_min: float
    z_max: float
    diameter: float
    inscribed_diameter: float
    n_verts_median: int
    n_slices: int
    circularity: float
    rms_err: float
    through_min: bool = False
    through_max: bool = False
    center_3d_start: np.ndarray = field(default_factory=lambda: np.zeros(3))
    center_3d_end: np.ndarray = field(default_factory=lambda: np.zeros(3))

    @property
    def depth(self) -> float:
        return self.z_max - self.z_min

    @property
    def center_3d_mid(self) -> np.ndarray:
        return 0.5 * (self.center_3d_start + self.center_3d_end)


def detect_holes_along_axis(
    tris: np.ndarray,
    normals: np.ndarray,
    axis: np.ndarray,
    axis_idx: int,
    slice_step: float = 0.35,
    min_diam: float = 0.8,
    max_diam: float = 12.0,
) -> Tuple[List[DetectedHole], np.ndarray, Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Slice mesh along `axis` and group circular interior holes into 3D cylinders."""
    e1, e2, u = orthonormal_basis(axis)
    R = np.vstack([e1, e2, u])  # (3, 3): local = world @ R.T
    tris_local = np.einsum("nij,kj->nik", tris, R)
    normals_local = normals @ R.T

    z_all = tris_local[:, :, 2]
    z_lo, z_hi = float(z_all.min()), float(z_all.max())
    span = z_hi - z_lo
    if span < 0.5:
        return [], tris_local, (e1, e2, u)

    # Build z slice heights (avoid exact vertices by adding tiny offset)
    n_steps = max(12, min(200, int(math.ceil(span / slice_step))))
    z_levels = np.linspace(z_lo + 0.15, z_hi - 0.15, n_steps)

    slice_circles: List[SliceCircle] = []

    for z0 in z_levels:
        segs = slice_mesh_at_z(tris_local, normals_local, float(z0))
        if not segs:
            continue
        loops = chain_segments_to_loops(segs)
        if not loops:
            continue

        # Precompute areas to check containment (inner loop inside a larger outer loop)
        areas_perims = [polygon_area_perimeter(lp) for lp, _ in loops]

        for li, ((lp, ln), (area, perim)) in enumerate(zip(loops, areas_perims)):
            if perim < 1e-6 or len(lp) < 6:
                continue

            # Check if interior hole:
            # 1) Normals point inward toward loop centroid
            centroid = lp.mean(axis=0)
            mids = 0.5 * (lp + np.roll(lp, -1, axis=0))
            to_center = centroid - mids
            to_center_norm = np.linalg.norm(to_center, axis=1, keepdims=True)
            valid_tc = (to_center_norm[:, 0] > 1e-8) & (np.linalg.norm(ln, axis=1) > 0.5)
            if np.any(valid_tc):
                dots = np.sum((to_center[valid_tc] / to_center_norm[valid_tc]) * ln[valid_tc], axis=1)
                inward_score = float(np.mean(dots))
            else:
                inward_score = 0.0

            # 2) Containment count inside larger loops (odd => interior hole)
            contain_count = 0
            for lj, ((other_lp, _), (other_area, _)) in enumerate(zip(loops, areas_perims)):
                if lj == li or other_area <= area * 1.05:
                    continue
                if point_in_polygon(lp[0], other_lp):
                    contain_count += 1

            is_hole = ((contain_count % 2 == 1) and (inward_score > 0.3)) or (inward_score > 0.80)
            if not is_hole:
                continue

            circ = 4.0 * math.pi * area / (perim * perim)
            if circ < 0.85:
                continue

            cx, cy, r, rms_err, max_err = fit_circle_kasa(lp)
            diam = 2.0 * r
            if not (min_diam <= diam <= max_diam):
                continue
            if rms_err / max(r, 1e-6) > 0.08 or max_err / max(r, 1e-6) > 0.18:
                continue

            slice_circles.append(SliceCircle(
                z=float(z0),
                cx=cx,
                cy=cy,
                radius=r,
                n_verts=len(lp),
                circularity=circ,
                rms_err=rms_err,
                inward_score=inward_score,
            ))

    if not slice_circles:
        return [], tris_local, (e1, e2, u)

    # Group consecutive slice circles into 3D cylindrical holes
    slice_circles.sort(key=lambda c: c.z)
    groups: List[List[SliceCircle]] = []
    max_z_gap = max(2.2 * (z_levels[1] - z_levels[0]) if len(z_levels) > 1 else 1.0, 0.8)

    for sc in slice_circles:
        best_g = None
        best_dist = 1e9
        for g in groups:
            last = g[-1]
            if sc.z - last.z > max_z_gap:
                continue
            dist = math.hypot(sc.cx - last.cx, sc.cy - last.cy)
            r_diff = abs(sc.radius - last.radius)
            if dist <= max(0.30, 0.25 * last.radius) and r_diff <= max(0.18, 0.12 * last.radius):
                if dist < best_dist:
                    best_dist = dist
                    best_g = g
        if best_g is not None:
            best_g.append(sc)
        else:
            groups.append([sc])

    # Convert groups into DetectedHole and refine exact z_min/z_max from wall triangles
    holes: List[DetectedHole] = []
    # Pre-select cylindrical wall triangles (normal nearly perpendicular to u)
    wall_mask = np.abs(normals_local[:, 2]) < 0.06
    wall_tris = tris_local[wall_mask]
    wall_centroids = wall_tris.mean(axis=1)

    for g in groups:
        if len(g) < 2:
            continue
        cx = float(np.median([c.cx for c in g]))
        cy = float(np.median([c.cy for c in g]))
        r = float(np.median([c.radius for c in g]))
        n_verts = int(np.median([c.n_verts for c in g]))
        z_min_s = min(c.z for c in g)
        z_max_s = max(c.z for c in g)

        # Verify actual cylindrical wall triangles exist along this axis (rejects oblique slices)
        d_xy = np.hypot(wall_centroids[:, 0] - cx, wall_centroids[:, 1] - cy)
        in_r = np.abs(d_xy - r) <= max(0.20, 0.15 * r)
        tri_zmin = wall_tris[:, :, 2].min(axis=1)
        tri_zmax = wall_tris[:, :, 2].max(axis=1)
        overlaps_z = (tri_zmax >= z_min_s - 0.5) & (tri_zmin <= z_max_s + 0.5)
        matched_tris = wall_tris[in_r & overlaps_z]

        if len(matched_tris) < 6:
            continue

        z_min_exact = float(matched_tris[:, :, 2].min())
        z_max_exact = float(matched_tris[:, :, 2].max())

        if z_max_exact - z_min_exact < 0.8:
            continue

        # Inscribed diameter (flat-to-flat for low-poly n-gon)
        inscribed_d = 2.0 * r * math.cos(math.pi / max(n_verts, 6))

        p_start = cx * e1 + cy * e2 + z_min_exact * u
        p_end = cx * e1 + cy * e2 + z_max_exact * u

        holes.append(DetectedHole(
            axis_idx=axis_idx,
            axis=u.copy(),
            e1=e1.copy(),
            e2=e2.copy(),
            cx=cx,
            cy=cy,
            z_min=z_min_exact,
            z_max=z_max_exact,
            diameter=2.0 * r,
            inscribed_diameter=inscribed_d,
            n_verts_median=n_verts,
            n_slices=len(g),
            circularity=float(np.median([c.circularity for c in g])),
            rms_err=float(np.median([c.rms_err for c in g])),
            through_min=(abs(z_min_exact - z_lo) < 0.35),
            through_max=(abs(z_max_exact - z_hi) < 0.35),
            center_3d_start=p_start,
            center_3d_end=p_end,
        ))

    return holes, tris_local, (e1, e2, u)


def deduplicate_holes(holes: List[DetectedHole]) -> List[DetectedHole]:
    """Remove duplicate detections of the same physical hole across candidate axes."""
    # Sort by fit quality (lowest relative RMS error, highest circularity, deepest)
    holes_sorted = sorted(
        holes,
        key=lambda h: (h.rms_err / max(h.diameter, 1e-6), -h.circularity, -h.depth),
    )
    kept: List[DetectedHole] = []
    for h in holes_sorted:
        dup = False
        for k in kept:
            dist = float(np.linalg.norm(h.center_3d_mid - k.center_3d_mid))
            if dist < max(0.8, 0.6 * max(h.diameter, k.diameter)):
                dup = True
                break
        if not dup:
            kept.append(h)
    # Stable sort by diameter descending, then 3D midpoint
    kept.sort(key=lambda h: (-round(h.diameter, 1), round(h.center_3d_mid[0], 1), round(h.center_3d_mid[2], 1)))
    return kept


# ---------------------------------------------------------------------------
# Metric Screw Recommendation
# ---------------------------------------------------------------------------

def recommend_screw(diameter_mm: float, depth_mm: float) -> str:
    """Map CAD hole diameter (mm) to likely metric screw size for FDM PLA."""
    d = diameter_mm
    if d < 1.35:
        return f"M1.2–M1.4 (furo muito fino: {d:.2f} mm)"
    elif d < 1.65:
        return "M1.6 / M1.7 auto-atarraxante (ou M1.4 passante)"
    elif d < 1.95:
        return "M2 auto-atarraxante no PLA (ou M1.6 passante)"
    elif d < 2.35:
        return "M2 passante (ou M2.5 auto-atarraxante no PLA)"
    elif d < 2.85:
        return "M2.5 passante (ou M3 auto-atarraxante no PLA)"
    elif d < 3.55:
        return "M3 passante"
    elif d < 4.60:
        return "M4 passante (ou pivô / encaixe de eixo)"
    else:
        return f"Furo grande ({d:.2f} mm — provável pivô/eixo de servo ou passagem)"


# ---------------------------------------------------------------------------
# Annotated Orthographic Plot for Visual Verification
# ---------------------------------------------------------------------------

def save_annotated_plot(
    stl_path: str,
    tris: np.ndarray,
    holes: List[DetectedHole],
    out_path: str,
) -> None:
    """Plot XY, XZ, YZ projections of the part with all detected holes labeled."""
    pts = tris.reshape(-1, 3)
    # Subsample triangle edges if mesh is very dense
    step = max(1, len(tris) // 4000)
    sub = tris[::step]

    fig, axes_plt = plt.subplots(1, 3, figsize=(16, 5.5))
    views = [
        ("Vista XY (Topo)", 0, 1, "X (mm)", "Y (mm)"),
        ("Vista XZ (Frente)", 0, 2, "X (mm)", "Z (mm)"),
        ("Vista YZ (Lateral)", 1, 2, "Y (mm)", "Z (mm)"),
    ]

    for ax, (title, ix, iy, xlabel, ylabel) in zip(axes_plt, views):
        # Draw light wireframe
        xs = np.column_stack([sub[:, 0, ix], sub[:, 1, ix], sub[:, 2, ix], sub[:, 0, ix], np.full(len(sub), np.nan)]).ravel()
        ys = np.column_stack([sub[:, 0, iy], sub[:, 1, iy], sub[:, 2, iy], sub[:, 0, iy], np.full(len(sub), np.nan)]).ravel()
        ax.plot(xs, ys, color="#4a6fa5", linewidth=0.35, alpha=0.35)

        # Draw each detected hole
        for hi, h in enumerate(holes, start=1):
            p0 = h.center_3d_start
            p1 = h.center_3d_end
            pm = h.center_3d_mid
            # Check if hole axis is mostly perpendicular to this view plane
            other_idx = 3 - ix - iy
            if abs(h.axis[other_idx]) > 0.7:
                circ = Circle((pm[ix], pm[iy]), h.diameter / 2.0, fill=False, edgecolor="#e63946", linewidth=1.8)
                ax.add_patch(circ)
                ax.plot(pm[ix], pm[iy], "+", color="#e63946", markersize=6)
            else:
                ax.plot([p0[ix], p1[ix]], [p0[iy], p1[iy]], color="#e63946", linewidth=2.2)
                ax.plot([p0[ix], p1[ix]], [p0[iy], p1[iy]], "o", color="#e63946", markersize=3.5)

            ax.annotate(
                f"#{hi}\nØ{h.diameter:.2f}",
                (pm[ix], pm[iy]),
                textcoords="offset points",
                xytext=(6, 6),
                fontsize=8,
                fontweight="bold",
                color="#b00020",
                bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="#e63946", alpha=0.85),
            )

        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(True, linestyle="--", alpha=0.3)

    bbox = pts.max(axis=0) - pts.min(axis=0)
    fig.suptitle(
        f"{os.path.basename(stl_path)}  |  Dimensões: {bbox[0]:.1f} × {bbox[1]:.1f} × {bbox[2]:.1f} mm  |  Furos detectados: {len(holes)}",
        fontsize=12,
        fontweight="bold",
    )
    plt.tight_layout()
    plt.savefig(out_path, dpi=160)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Main CLI
# ---------------------------------------------------------------------------

def analyze_file(stl_path: str, plot_dir: Optional[str], max_diam: float) -> List[DetectedHole]:
    tris, normals = load_stl(stl_path)
    pts = tris.reshape(-1, 3)
    bmin, bmax = pts.min(axis=0), pts.max(axis=0)
    size = bmax - bmin

    axes = discover_candidate_axes(tris, normals)
    all_holes: List[DetectedHole] = []
    for ai, ax in enumerate(axes):
        found, _, _ = detect_holes_along_axis(tris, normals, ax, ai, max_diam=max_diam)
        all_holes.extend(found)

    holes = deduplicate_holes(all_holes)

    print("=" * 78)
    print(f"ARQUIVO: {stl_path}")
    print(f"Triângulos: {len(tris)}  |  Bounding Box: {size[0]:.2f} × {size[1]:.2f} × {size[2]:.2f} mm")
    print(f"Eixos candidatos analisados: {len(axes)}")
    for ai, ax in enumerate(axes[:6]):
        print(f"  eixo[{ai}]: ({ax[0]:+.3f}, {ax[1]:+.3f}, {ax[2]:+.3f})")
    print(f"Furos cilíndricos detectados: {len(holes)}")
    print("-" * 78)
    for idx, h in enumerate(holes, start=1):
        ax_str = f"({h.axis[0]:+.2f}, {h.axis[1]:+.2f}, {h.axis[2]:+.2f})"
        mid = h.center_3d_mid
        tipo = "passante (borda a borda)" if (h.through_min and h.through_max) else "cego / interno"
        rec = recommend_screw(h.diameter, h.depth)
        print(
            f"  #{idx:2d} | Ø={h.diameter:5.2f} mm (inscrito {h.inscribed_diameter:5.2f} mm, {h.n_verts_median:2d} lados) "
            f"| Prof={h.depth:5.2f} mm | Eixo={ax_str} | Centro=({mid[0]:6.2f}, {mid[1]:6.2f}, {mid[2]:6.2f})"
        )
        print(f"       Status: {tipo} | Circ={h.circularity:.3f} | RMS={h.rms_err:.3f} mm | Sugestão: {rec}")

    if plot_dir:
        os.makedirs(plot_dir, exist_ok=True)
        base = os.path.splitext(os.path.basename(stl_path))[0]
        out_png = os.path.join(plot_dir, f"{base}_holes.png")
        save_annotated_plot(stl_path, tris, holes, out_png)
        print(f"Plot salvo em: {out_png}")

    return holes


def main() -> None:
    parser = argparse.ArgumentParser(description="Detect cylindrical screw holes in STL files.")
    parser.add_argument("files", nargs="+", help="Paths to .stl files")
    parser.add_argument("--plot-dir", default="scripts/plots", help="Directory to save annotated PNG plots")
    parser.add_argument("--max-diam", type=float, default=12.0, help="Maximum hole diameter (mm) to report")
    args = parser.parse_args()

    for fpath in args.files:
        analyze_file(fpath, args.plot_dir, args.max_diam)


if __name__ == "__main__":
    main()

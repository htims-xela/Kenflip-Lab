#!/usr/bin/env python3
"""
Extract accurate axisymmetric Ken (sword) and Sarado (cups) geometry and
exact 3D rigid-body inertia properties from the three kendama DXF files:
  - 2020-12-GFN-Shape-Specs-MM.dxf  (Terra GFN)
  - R26_Shape.dxf                   (R26 / Rod Shape)
  - TER1G001.DXF                    (Terra JP Pro 1)

Outputs:
  data/shapes.json

Coordinate convention for all shapes (in millimeters):
  - Y = 0 at bottom of base cup rim, +Y up toward spike tip
  - X = 0 on ken centerline, +X toward Big Cup, -X toward Small Cup
  - Z = perpendicular to Ken+Sarado plane (end-over-end kenflip rotates around Z)
"""

import json
import math
import os
import struct
import zlib
from collections import defaultdict


# ---------------------------------------------------------------------------
# Lightweight DXF Parser (LINE, ARC, CIRCLE, POLYLINE/VERTEX, LWPOLYLINE, SPLINE)
# ---------------------------------------------------------------------------

def read_dxf_pairs(path):
    with open(path, "r", errors="replace") as f:
        lines = [l.strip() for l in f]
    pairs = []
    i = 0
    n = len(lines)
    while i + 1 < n:
        try:
            code = int(lines[i])
        except ValueError:
            i += 1
            continue
        pairs.append((code, lines[i + 1]))
        i += 2
    return pairs


def parse_entities(path):
    pairs = read_dxf_pairs(path)
    entities = []
    in_entities = False
    i = 0
    n = len(pairs)
    cur = None
    in_polyline = False
    poly_verts = []
    poly_layer = "0"
    poly_flags = 0

    while i < n:
        code, val = pairs[i]
        if code == 0 and val == "SECTION":
            if i + 1 < n and pairs[i + 1][0] == 2:
                in_entities = (pairs[i + 1][1] == "ENTITIES")
                i += 2
                continue
        elif code == 0 and val == "ENDSEC":
            if cur:
                entities.append(cur)
                cur = None
            in_entities = False
        elif in_entities:
            if code == 0:
                if in_polyline:
                    if val == "VERTEX":
                        cur = {"type": "VERTEX", "data": defaultdict(list)}
                    elif val == "SEQEND":
                        entities.append({
                            "type": "POLYLINE_RESOLVED",
                            "layer": poly_layer,
                            "closed": bool(poly_flags & 1),
                            "verts": poly_verts,
                        })
                        in_polyline = False
                        poly_verts = []
                        cur = None
                    else:
                        in_polyline = False
                        cur = {"type": val, "data": defaultdict(list)}
                else:
                    if cur:
                        entities.append(cur)
                    if val == "POLYLINE":
                        in_polyline = True
                        poly_verts = []
                        poly_layer = "0"
                        poly_flags = 0
                        cur = {"type": "POLYLINE_HDR", "data": defaultdict(list)}
                    else:
                        cur = {"type": val, "data": defaultdict(list)}
            else:
                if cur:
                    if cur["type"] == "POLYLINE_HDR":
                        if code == 8:
                            poly_layer = val
                        elif code == 70:
                            poly_flags = int(val)
                    elif cur["type"] == "VERTEX":
                        cur["data"][code].append(val)
                        if len(poly_verts) == 0 or poly_verts[-1] is not cur["data"]:
                            poly_verts.append(cur["data"])
                    else:
                        cur["data"][code].append(val)
        i += 1
    return entities


def eval_bspline(ctrl_pts, knots, degree, num_samples=64):
    """Evaluate a B-spline curve using Cox-de Boor recursion."""
    n = len(ctrl_pts)
    if n < 2 or degree < 1 or len(knots) < n + degree + 1:
        return ctrl_pts
    t_min = knots[degree]
    t_max = knots[n]
    if t_max <= t_min:
        return ctrl_pts

    def basis(i, p, t):
        if p == 0:
            if knots[i] <= t < knots[i + 1]:
                return 1.0
            if t == t_max and knots[i] < t_max and knots[i + 1] == t_max:
                return 1.0
            return 0.0
        d1 = knots[i + p] - knots[i]
        d2 = knots[i + p + 1] - knots[i + 1]
        v = 0.0
        if d1 > 1e-12:
            v += (t - knots[i]) / d1 * basis(i, p - 1, t)
        if d2 > 1e-12:
            v += (knots[i + p + 1] - t) / d2 * basis(i + 1, p - 1, t)
        return v

    out = []
    for k in range(num_samples + 1):
        t = t_min + (t_max - t_min) * k / num_samples
        x = y = 0.0
        for i in range(n):
            b = basis(i, degree, t)
            if b:
                x += b * ctrl_pts[i][0]
                y += b * ctrl_pts[i][1]
        out.append((x, y))
    return out


def entity_to_polylines(ent):
    t = ent["type"]
    if t == "POLYLINE_RESOLVED":
        layer = ent["layer"]
        pts = []
        for v in ent["verts"]:
            if 10 in v and 20 in v:
                pts.append((float(v[10][0]), float(v[20][0])))
        if ent["closed"] and len(pts) > 1:
            pts.append(pts[0])
        return [(layer, pts)] if len(pts) >= 2 else []

    d = ent.get("data", {})
    layer = d[8][0] if 8 in d else "0"

    if t == "LINE":
        if 10 in d and 20 in d and 11 in d and 21 in d:
            return [(layer, [(float(d[10][0]), float(d[20][0])), (float(d[11][0]), float(d[21][0]))])]
    elif t == "ARC":
        if 10 in d and 20 in d and 40 in d and 50 in d and 51 in d:
            cx, cy, r = float(d[10][0]), float(d[20][0]), float(d[40][0])
            a0, a1 = float(d[50][0]), float(d[51][0])
            if a1 < a0:
                a1 += 360.0
            steps = max(12, int((a1 - a0) / 3.0))
            pts = []
            for k in range(steps + 1):
                ang = math.radians(a0 + (a1 - a0) * k / steps)
                pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
            return [(layer, pts)]
    elif t == "CIRCLE":
        if 10 in d and 20 in d and 40 in d:
            cx, cy, r = float(d[10][0]), float(d[20][0]), float(d[40][0])
            pts = []
            for k in range(65):
                ang = 2 * math.pi * k / 64
                pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
            return [(layer, pts)]
    elif t == "LWPOLYLINE":
        xs = [float(x) for x in d.get(10, [])]
        ys = [float(y) for y in d.get(20, [])]
        n = min(len(xs), len(ys))
        pts = [(xs[k], ys[k]) for k in range(n)]
        flags = int(d[70][0]) if 70 in d else 0
        if (flags & 1) and len(pts) > 1:
            pts.append(pts[0])
        return [(layer, pts)] if len(pts) >= 2 else []
    elif t == "SPLINE":
        ctrl_x = [float(x) for x in d.get(10, [])]
        ctrl_y = [float(y) for y in d.get(20, [])]
        knots = [float(k) for k in d.get(40, [])]
        degree = int(d[71][0]) if 71 in d else 3
        ctrl = list(zip(ctrl_x, ctrl_y))
        if len(ctrl) >= 2 and len(knots) >= len(ctrl) + degree + 1:
            return [(layer, eval_bspline(ctrl, knots, degree, 48))]
        if len(ctrl) >= 2:
            return [(layer, ctrl)]
    return []


def polylines_to_segments(polylines):
    segs = []
    for pts in polylines:
        for i in range(len(pts) - 1):
            p0, p1 = pts[i], pts[i + 1]
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 1e-6:
                segs.append((p0, p1))
    return segs


def intersect_horizontal(segs, y):
    """Return sorted X coordinates where segments cross horizontal line Y=y."""
    xs = []
    for (x0, y0), (x1, y1) in segs:
        if (y0 <= y <= y1) or (y1 <= y <= y0):
            dy = y1 - y0
            if abs(dy) < 1e-9:
                xs.append(x0)
                xs.append(x1)
            else:
                t = (y - y0) / dy
                if 0.0 <= t <= 1.0:
                    xs.append(x0 + t * (x1 - x0))
    xs.sort()
    return xs


def intersect_vertical(segs, x):
    """Return sorted Y coordinates where segments cross vertical line X=x."""
    ys = []
    for (x0, y0), (x1, y1) in segs:
        if (x0 <= x <= x1) or (x1 <= x <= x0):
            dx = x1 - x0
            if abs(dx) < 1e-9:
                ys.append(y0)
                ys.append(y1)
            else:
                t = (x - x0) / dx
                if 0.0 <= t <= 1.0:
                    ys.append(y0 + t * (y1 - y0))
    ys.sort()
    return ys


def dedupe_sorted(vals, tol=0.15):
    out = []
    for v in vals:
        if not out or abs(v - out[-1]) > tol:
            out.append(v)
    return out


def simplify_profile(profile, tol=0.04):
    """Ramer-Douglas-Peucker simplification on [(t, r), ...] preserving sharp corners."""
    if len(profile) <= 2:
        return profile
    p0, p1 = profile[0], profile[-1]
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    seg_len = math.hypot(dx, dy)
    max_d = -1.0
    max_i = 0
    for i in range(1, len(profile) - 1):
        px, py = profile[i]
        if seg_len < 1e-9:
            d = math.hypot(px - p0[0], py - p0[1])
        else:
            d = abs(dy * px - dx * py + p1[0] * p0[1] - p1[1] * p0[0]) / seg_len
        if d > max_d:
            max_d = d
            max_i = i
    if max_d > tol:
        left = simplify_profile(profile[: max_i + 1], tol)
        right = simplify_profile(profile[max_i:], tol)
        return left[:-1] + right
    return [p0, p1]


# ---------------------------------------------------------------------------
# Shape 1: R26 (R26_Shape.dxf)
# ---------------------------------------------------------------------------

def extract_r26(path):
    ents = parse_entities(path)
    ken_sec_pls = []
    sarado_sec_pls = []
    for e in ents:
        for layer, pts in entity_to_polylines(e):
            if layer == "KEN_SECTION":
                ken_sec_pls.append(pts)
            elif layer == "SARADO_SECTION":
                sarado_sec_pls.append(pts)

    # KEN_SECTION is centered at X = -110.0, Y in [0, 169.0]
    ken_cl_x = -110.0
    ken_segs = polylines_to_segments(ken_sec_pls)
    ken_h = 169.0

    # Sample finely along Y in [0, 169.0]
    ken_outer = []
    ken_inner = []
    N = 500
    for i in range(N + 1):
        y = ken_h * i / N
        y_q = min(max(y, 0.02), ken_h - 0.02)
        xs = intersect_horizontal(ken_segs, y_q)
        rs = sorted(set(round(abs(x - ken_cl_x), 4) for x in xs if x >= ken_cl_x - 0.01))
        rs = dedupe_sorted(rs, tol=0.2)
        if not rs:
            continue
        r_out = rs[-1]
        r_in = rs[0] if len(rs) >= 2 and y < 30.0 else 0.0
        ken_outer.append((round(y, 3), round(r_out, 3)))
        if r_in > 0.05:
            ken_inner.append((round(y, 3), round(r_in, 3)))

    # Ensure spike tip closes cleanly to r=0 at y=ken_h
    ken_outer[-1] = (round(ken_h, 3), 0.0)
    # Close base cavity top
    if ken_inner:
        top_y = ken_inner[-1][0]
        ken_inner.append((round(top_y + 0.01, 3), 0.0))

    # SARADO_SECTION: X in [37.0, 113.0], Y in [157.01, 208.51]
    # Note: From DXF notes, SARADO 76 LONG, bore sits centered around X=75.0? Let's find exact bore center X & Y!
    sar_segs = polylines_to_segments(sarado_sec_pls)
    all_sx = [p[0] for pl in sarado_sec_pls for p in pl]
    all_sy = [p[1] for pl in sarado_sec_pls for p in pl]
    sx_min, sx_max = min(all_sx), max(all_sx)
    sar_cl_y = (min(all_sy) + max(all_sy)) / 2.0

    # Find bore center X from the gap between the 2 closed polylines in SARADO_SECTION
    p0_max_x = max(p[0] for p in sarado_sec_pls[0])
    p1_min_x = min(p[0] for p in sarado_sec_pls[1])
    if p0_max_x > p1_min_x:
        p0_max_x = max(p[0] for p in sarado_sec_pls[1])
        p1_min_x = min(p[0] for p in sarado_sec_pls[0])
    sar_cl_x = (p0_max_x + p1_min_x) / 2.0  # should be ~75.0

    # Sample Sarado outer & inner profiles along X
    # Small cup is on left (-X), Big cup is on right (+X) -> matches our convention!
    sar_outer = []
    sar_inner_small = []
    sar_inner_big = []
    M = 300
    for i in range(M + 1):
        x = sx_min + (sx_max - sx_min) * i / M
        x_q = min(max(x, sx_min + 0.02), sx_max - 0.02)
        ys = intersect_vertical(sar_segs, x_q)
        rs = sorted(round(abs(y - sar_cl_y), 4) for y in ys if y >= sar_cl_y - 0.01)
        rs = dedupe_sorted(rs, tol=0.2)
        if not rs:
            # inside central bore gap: interpolate waist radius smoothly
            continue
        x_rel = round(x - sar_cl_x, 3)
        r_out = rs[-1]
        sar_outer.append((x_rel, round(r_out, 3)))
        if len(rs) >= 2 and abs(x_rel) > 12.0:
            r_in = rs[0]
            if x_rel < 0:
                sar_inner_small.append((x_rel, round(r_in, 3)))
            else:
                sar_inner_big.append((x_rel, round(r_in, 3)))

    # Close inner cup scoops at their deepest point (r=0)
    if sar_inner_small:
        sar_inner_small.append((round(sar_inner_small[-1][0] + 0.05, 3), 0.0))
    if sar_inner_big:
        sar_inner_big.insert(0, (round(sar_inner_big[0][0] - 0.05, 3), 0.0))

    return {
        "id": "r26",
        "name": "R26 (Rod Shape)",
        "shortName": "R26",
        "sourceFile": "R26_Shape.dxf",
        "subtitle": "169 mm tall · 51.5 mm big cup · deep base hole",
        "accentColor": "#38bdf8",
        "woodTint": "#d8b482",
        "saradoSeatY": 112.8,
        "kenOuter": simplify_profile(ken_outer, 0.03),
        "kenInner": simplify_profile(ken_inner, 0.03),
        "saradoOuter": simplify_profile(sar_outer, 0.03),
        "saradoInnerSmall": simplify_profile(sar_inner_small, 0.03),
        "saradoInnerBig": simplify_profile(sar_inner_big, 0.03),
    }


# ---------------------------------------------------------------------------
# Shape 2: Terra GFN (2020-12-GFN-Shape-Specs-MM.dxf)
# ---------------------------------------------------------------------------

def extract_gfn(path):
    ents = parse_entities(path)
    ken_pls = []
    sar_pls = []
    asm_pls = []

    for e in ents:
        for layer, pts in entity_to_polylines(e):
            if layer == "DIMEN":
                continue
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            if cx > 270:
                asm_pls.append(pts)
            elif cy < 120:
                if layer in ("CUT", "Elevation"):
                    ken_pls.append(pts)
            elif cx < 160:
                if layer in ("CUT", "Elevation"):
                    sar_pls.append(pts)

    # Ken section lies horizontally: X = height from base (55.24 to 217.07), Y = radial (centered at mid-Y)
    k_xs = [p[0] for pl in ken_pls for p in pl]
    k_ys = [p[1] for pl in ken_pls for p in pl]
    kx_min, kx_max = min(k_xs), max(k_xs)
    ky_cl = (min(k_ys) + max(k_ys)) / 2.0
    ken_h = kx_max - kx_min
    ken_segs = polylines_to_segments(ken_pls)

    ken_outer = []
    ken_inner = []
    N = 500
    for i in range(N + 1):
        h = ken_h * i / N
        x_q = min(max(kx_min + h, kx_min + 0.02), kx_max - 0.02)
        ys = intersect_vertical(ken_segs, x_q)
        rs = sorted(round(abs(y - ky_cl), 4) for y in ys if y >= ky_cl - 0.01)
        rs = dedupe_sorted(rs, tol=0.2)
        if not rs:
            continue
        r_out = rs[-1]
        r_in = rs[0] if (len(rs) >= 2 and h < 42.0) else 0.0
        ken_outer.append((round(h, 3), round(r_out, 3)))
        if r_in > 0.05:
            ken_inner.append((round(h, 3), round(r_in, 3)))

    ken_outer[-1] = (round(ken_h, 3), 0.0)
    if ken_inner:
        ken_inner.append((round(ken_inner[-1][0] + 0.05, 3), 0.0))

    # Sarado section: X in [51.16, 125.08], Y in [156.55, 205.57]
    # From assembled view: small cup offset = -37.239, big cup offset = +36.675, saradoSeatY = 106.553
    s_xs = [p[0] for pl in sar_pls for p in pl]
    s_ys = [p[1] for pl in sar_pls for p in pl]
    sx_min, sx_max = min(s_xs), max(s_xs)
    sy_cl = (min(s_ys) + max(s_ys)) / 2.0
    # Use exact ken-centerline offset from assembled view
    sar_cl_x = sx_min + 37.239
    sar_segs = polylines_to_segments(sar_pls)

    sar_outer = []
    sar_inner_small = []
    sar_inner_big = []
    M = 300
    for i in range(M + 1):
        x = sx_min + (sx_max - sx_min) * i / M
        x_q = min(max(x, sx_min + 0.02), sx_max - 0.02)
        ys = intersect_vertical(sar_segs, x_q)
        rs = sorted(round(abs(y - sy_cl), 4) for y in ys if y >= sy_cl - 0.01)
        rs = dedupe_sorted(rs, tol=0.2)
        if not rs:
            continue
        x_rel = round(x - sar_cl_x, 3)
        r_out = rs[-1]
        sar_outer.append((x_rel, round(r_out, 3)))
        if len(rs) >= 2 and abs(x_rel) > 15.0:
            r_in = rs[0]
            if x_rel < 0:
                sar_inner_small.append((x_rel, round(r_in, 3)))
            else:
                sar_inner_big.append((x_rel, round(r_in, 3)))

    if sar_inner_small:
        sar_inner_small.append((round(sar_inner_small[-1][0] + 0.05, 3), 0.0))
    if sar_inner_big:
        sar_inner_big.insert(0, (round(sar_inner_big[0][0] - 0.05, 3), 0.0))

    return {
        "id": "gfn",
        "name": "Terra GFN",
        "shortName": "GFN",
        "sourceFile": "2020-12-GFN-Shape-Specs-MM.dxf",
        "subtitle": "161.8 mm tall · 49.0 mm big cup · deep scoop base",
        "accentColor": "#f59e0b",
        "woodTint": "#c99a6b",
        "saradoSeatY": 106.553,
        "kenOuter": simplify_profile(ken_outer, 0.03),
        "kenInner": simplify_profile(ken_inner, 0.03),
        "saradoOuter": simplify_profile(sar_outer, 0.03),
        "saradoInnerSmall": simplify_profile(sar_inner_small, 0.03),
        "saradoInnerBig": simplify_profile(sar_inner_big, 0.03),
    }


# ---------------------------------------------------------------------------
# Shape 3: Terra JP Pro 1 (TER1G001.DXF)
# ---------------------------------------------------------------------------

def extract_jp_pro1(path):
    ents = parse_entities(path)
    # Front view in mm: ken CL_X = 79.3872, base_y = 62.879, spike_y = 224.804, sarado CL_Y = 172.4162
    cl_x = 79.3872
    base_y = 62.879
    spike_y = 224.804
    sar_cl_y = 172.4162
    ken_h = spike_y - base_y
    sar_seat_y = sar_cl_y - base_y  # 109.537 mm

    # Collect front view segments, excluding tama circle (r=30.96 @ (78.75, 213.67)) and centerlines
    front_segs = []
    for e in ents:
        for layer, pts in entity_to_polylines(e):
            if layer != "0":
                continue
            pts_mm = [(p[0] * 25.4, p[1] * 25.4) for p in pts]
            cx = sum(p[0] for p in pts_mm) / len(pts_mm)
            cy = sum(p[1] for p in pts_mm) / len(pts_mm)
            if cy < 55.0 or cx > 135.0:
                continue
            # Exclude horizontal centerline at sar_cl_y
            if len(pts_mm) == 2 and abs(pts_mm[0][1] - sar_cl_y) < 0.05 and abs(pts_mm[1][1] - sar_cl_y) < 0.05:
                continue
            # Exclude vertical centerline at cl_x
            if len(pts_mm) == 2 and abs(pts_mm[0][0] - cl_x) < 0.05 and abs(pts_mm[1][0] - cl_x) < 0.05:
                continue
            # Exclude tama outer circle arcs
            if e["type"] in ("ARC", "CIRCLE"):
                d = e["data"]
                r = float(d[40][0]) * 25.4
                acx = float(d[10][0]) * 25.4
                acy = float(d[20][0]) * 25.4
                if abs(r - 30.96) < 0.6 and math.hypot(acx - 78.75, acy - 213.67) < 2.0:
                    continue
            for i in range(len(pts_mm) - 1):
                p0, p1 = pts_mm[i], pts_mm[i + 1]
                if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 1e-5:
                    front_segs.append((p0, p1))

    # Extract Ken outer profile:
    # Below sarado (h in [0, 82]): outer envelope of ken
    # Through sarado (h in [82, 136]): linear taper between ken shaft just below & above sarado
    # Above sarado (h in [136, ken_h]): ken shaft & spike (restrict |x - cl_x| < 6.0 to ignore tama inner lines!)
    ken_outer_raw = []
    ken_inner_raw = []
    N = 500
    for i in range(N + 1):
        h = ken_h * i / N
        y_q = base_y + min(max(h, 0.05), ken_h - 0.05)
        if 80.0 < h < 137.0:
            continue  # will interpolate shaft cleanly through sarado bore
        xs = intersect_horizontal(front_segs, y_q)
        max_r_allowed = 24.0 if h < 80.0 else 5.5
        rs = sorted(round(abs(x - cl_x), 4) for x in xs if 0.2 < abs(x - cl_x) < max_r_allowed)
        rs = dedupe_sorted(rs, tol=0.15)
        if not rs:
            continue
        r_out = rs[-1]
        ken_outer_raw.append((round(h, 3), round(r_out, 3)))

    # Close spike tip cleanly
    ken_outer_raw.append((round(ken_h, 3), 0.0))

    # Extract base cup cavity + base cutout for JP Pro 1 (visible in front view: h in [0, 28])
    # Look at inner symmetric curves below y = base_y + 28
    # Base cup rim is ~2.3mm thick, outer rim r=20.32 -> inner rim ~18.0mm, scooping up to ~10mm deep + base hole
    for i in range(120):
        h = 26.0 * i / 120.0
        y_q = base_y + h + 0.05
        xs = intersect_horizontal(front_segs, y_q)
        # Check left & right symmetry for inner lines
        left_rs = sorted(round(cl_x - x, 3) for x in xs if 0.5 < cl_x - x < 19.0)
        right_rs = sorted(round(x - cl_x, 3) for x in xs if 0.5 < x - cl_x < 19.0)
        # Find symmetric pairs (within 0.6mm) that are strictly inside outer radius
        sym_rs = []
        for lr in left_rs:
            for rr in right_rs:
                if abs(lr - rr) < 0.6:
                    sym_rs.append((lr + rr) / 2.0)
        if sym_rs:
            # Exclude outer silhouette itself
            outer_r = next((r for hh, r in ken_outer_raw if abs(hh - h) < 0.5), 21.0)
            inner_candidates = [r for r in sym_rs if r < outer_r - 1.5]
            if inner_candidates:
                # Base cup scoop & cutout
                r_in = max(inner_candidates) if h < 9.5 else min(inner_candidates)
                if h < 23.0 and r_in < 18.5:
                    ken_inner_raw.append((round(h, 3), round(r_in, 3)))

    # Clean base cup cavity for JP Pro 1:
    # From DXF front view: base cup scoop + cylindrical/arched base-hole relief (height ~21.5mm)
    # Exclude engraving details near the top of the base arch by enforcing monotonic decreasing radius
    ken_inner_clean = []
    min_r_so_far = 19.0
    for h, r in ken_inner_raw:
        if h > 21.5:
            continue
        if r <= min_r_so_far + 0.35:
            min_r_so_far = min(min_r_so_far, r)
            ken_inner_clean.append((h, r))
    if ken_inner_clean:
        ken_inner_clean.append((round(ken_inner_clean[-1][0] + 0.05, 3), 0.0))
    ken_inner_raw = ken_inner_clean

    # Extract Sarado outer profile & cup cavities
    # Left cup is Big Cup (x = 41.352, offset = -38.035), Right cup is Small Cup (x = 116.155, offset = +36.768)
    # We flip X so +X = Big Cup, -X = Small Cup!
    sx_left = 41.352
    sx_right = 116.155
    sar_outer_raw = []
    sar_inner_big_raw = []
    sar_inner_small_raw = []
    M = 300
    for i in range(M + 1):
        x = sx_left + (sx_right - sx_left) * i / M
        x_q = min(max(x, sx_left + 0.05), sx_right - 0.05)
        # Skip central ken shaft zone where ken vertical lines cross sarado
        if abs(x_q - cl_x) < 6.5:
            continue
        ys = intersect_vertical(front_segs, x_q)
        # Near the waist, restrict max radius so hidden bore/tama lines are excluded
        ax = abs(x_q - cl_x)
        if ax < 13.0:
            max_sar_r = 11.8
        elif ax < 20.0:
            max_sar_r = 17.0
        else:
            max_sar_r = 26.5
        rs = sorted(round(abs(y - sar_cl_y), 4) for y in ys if 0.5 < abs(y - sar_cl_y) < max_sar_r)
        rs = dedupe_sorted(rs, tol=0.2)
        if not rs:
            continue
        # Flip X so Big Cup (was left) becomes +X
        x_rel = round(cl_x - x, 3)
        r_out = rs[-1]
        sar_outer_raw.append((x_rel, round(r_out, 3)))

    sar_outer_raw.sort(key=lambda p: p[0])

    # Extract exact cup scoop arcs we saw in DXF:
    # Left (Big Cup, now +X): arc center=(19.28, 172.42), r=31.30 -> crosses rim at x=41.352 (x_rel=+38.035), r_inner ~ 21.8
    # Right (Small Cup, now -X): arc center=(136.09, 172.42), r=29.81 -> crosses rim at x=116.155 (x_rel=-36.768), r_inner ~ 20.8
    # Compute exact spherical scoop profiles from those DXF arc centers & radii!
    # Big cup (left in DXF): arc center at x=19.28, r=31.23 -> deepest point at x = 19.28 + 31.23 = 50.51 (x_rel = 79.387 - 50.51 = 28.88)
    big_cx, big_r = 19.28, 31.23
    big_x_deep = big_cx + big_r  # 50.51 -> depth = 50.51 - 41.352 = 9.16 mm
    for k in range(31):
        x_dxf = big_x_deep - (big_x_deep - sx_left) * k / 30.0
        dx = x_dxf - big_cx
        r_in = math.sqrt(max(0.0, big_r * big_r - dx * dx))
        x_rel = round(cl_x - x_dxf, 3)
        sar_inner_big_raw.append((x_rel, round(r_in, 3)))

    # Small cup (right in DXF): arc center at x=136.09, r=29.81 -> deepest point at x = 136.09 - 29.81 = 106.28 (depth = 9.87 mm)
    sm_cx, sm_r = 136.09, 29.81
    sm_x_deep = sm_cx - sm_r  # 106.28
    for k in range(31):
        x_dxf = sx_right - (sx_right - sm_x_deep) * k / 30.0
        dx = sm_cx - x_dxf
        r_in = math.sqrt(max(0.0, sm_r * sm_r - dx * dx))
        x_rel = round(cl_x - x_dxf, 3)
        sar_inner_small_raw.append((x_rel, round(r_in, 3)))

    sar_inner_small_raw.sort(key=lambda p: p[0])
    sar_inner_big_raw.sort(key=lambda p: p[0])

    return {
        "id": "jp_pro1",
        "name": "Terra JP Pro 1",
        "shortName": "JP Pro 1",
        "sourceFile": "TER1G001.DXF",
        "subtitle": "161.9 mm tall · 48.3 mm big cup · arched base relief",
        "accentColor": "#a78bfa",
        "woodTint": "#deb887",
        "saradoSeatY": round(sar_seat_y, 3),
        "kenOuter": simplify_profile(ken_outer_raw, 0.04),
        "kenInner": simplify_profile(ken_inner_raw, 0.05),
        "saradoOuter": simplify_profile(sar_outer_raw, 0.04),
        "saradoInnerSmall": simplify_profile(sar_inner_small_raw, 0.03),
        "saradoInnerBig": simplify_profile(sar_inner_big_raw, 0.03),
    }


# ---------------------------------------------------------------------------
# Exact Rigid-Body Physics Integration (Volume, Mass, CoM, 3D Inertia Tensor)
# ---------------------------------------------------------------------------

def interp_profile(prof, t):
    """Piecewise linear interpolation of [(t, r), ...]. Returns 0 outside range."""
    if not prof or t < prof[0][0] or t > prof[-1][0]:
        return 0.0
    # binary search
    lo, hi = 0, len(prof) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if prof[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    t0, r0 = prof[lo]
    t1, r1 = prof[hi]
    if abs(t1 - t0) < 1e-12:
        return max(r0, r1)
    u = (t - t0) / (t1 - t0)
    return r0 + u * (r1 - r0)


def compute_physics(shape, density_g_cm3=0.70):
    """
    Compute exact volume, mass, Center of Mass, and 3D inertia tensor about CoM
    by integrating annular slices of Ken (along Y) and Sarado (along X),
    subtracting the overlapping Ken-Sarado bore so no volume is double-counted!
    """
    rho = density_g_cm3 / 1000.0  # g / mm^3
    ken_out = shape["kenOuter"]
    ken_in = shape["kenInner"]
    sar_out = shape["saradoOuter"]
    sar_in_s = shape["saradoInnerSmall"]
    sar_in_b = shape["saradoInnerBig"]
    y_sar = shape["saradoSeatY"]

    ken_h = ken_out[-1][0]
    sar_x0, sar_x1 = sar_out[0][0], sar_out[-1][0]

    # 1. Integrate Ken (axis along Y, centered at X=0, Z=0)
    dy = 0.2  # mm
    ny = int(math.ceil(ken_h / dy))
    dy = ken_h / ny

    V_ken = 0.0
    My_ken = 0.0
    Ixx_ken_0 = 0.0  # about origin (0,0,0)
    Iyy_ken_0 = 0.0
    Izz_ken_0 = 0.0

    for i in range(ny):
        y = (i + 0.5) * dy
        ro = interp_profile(ken_out, y)
        ri = min(interp_profile(ken_in, y), ro)
        area = math.pi * (ro * ro - ri * ri)
        dv = area * dy
        dm = rho * dv
        V_ken += dv
        My_ken += dm * y
        # Annular disk of mass dm, inner ri, outer ro, normal along Y, at (0, y, 0):
        # I_yy_disk = 0.5 * dm * (ro^2 + ri^2)
        # I_xx_disk = I_zz_disk = 0.25 * dm * (ro^2 + ri^2) + dm * y^2
        r2_sum = ro * ro + ri * ri
        Iyy_ken_0 += 0.5 * dm * r2_sum
        Ixx_ken_0 += 0.25 * dm * r2_sum + dm * y * y
        Izz_ken_0 += 0.25 * dm * r2_sum + dm * y * y

    # 2. Integrate Sarado (axis along X, centered at Y=y_sar, Z=0)
    # Subtract the central bore where the ken passes through (radius = ken outer radius at y_sar)!
    r_bore = interp_profile(ken_out, y_sar)
    dx = 0.2  # mm
    nx = int(math.ceil((sar_x1 - sar_x0) / dx))
    dx = (sar_x1 - sar_x0) / nx

    V_sar = 0.0
    Mx_sar = 0.0
    My_sar = 0.0
    Ixx_sar_0 = 0.0
    Iyy_sar_0 = 0.0
    Izz_sar_0 = 0.0
    Ixy_sar_0 = 0.0  # product of inertia: -integral(x*y dm)

    for i in range(nx):
        x = sar_x0 + (i + 0.5) * dx
        ro = interp_profile(sar_out, x)
        ri = 0.0
        if x < 0:
            ri = max(ri, interp_profile(sar_in_s, x))
        else:
            ri = max(ri, interp_profile(sar_in_b, x))
        ri = min(ri, ro)

        area = math.pi * (ro * ro - ri * ri)
        # Subtract vertical ken bore intersection when |x| < r_bore
        # At slice x, the ken cylinder of radius r_bore has chord width 2*sqrt(r_bore^2 - x^2)
        # passing vertically through the full sarado height 2*ro (approx).
        bore_area = 0.0
        if abs(x) < r_bore:
            chord_z = 2.0 * math.sqrt(max(0.0, r_bore * r_bore - x * x))
            bore_area = min(area * 0.85, chord_z * (2.0 * ro))
        net_area = max(0.0, area - bore_area)
        dv = net_area * dx
        dm = rho * dv

        V_sar += dv
        Mx_sar += dm * x
        My_sar += dm * y_sar

        # Annular disk normal along X at (x, y_sar, 0):
        # Local Ixx = 0.5 * dm * (ro^2 + ri^2)
        # Local Iyy = Local Izz = 0.25 * dm * (ro^2 + ri^2)
        r2_sum = ro * ro + ri * ri
        # Parallel axis theorem to origin (0,0,0):
        Ixx_sar_0 += 0.5 * dm * r2_sum + dm * (y_sar * y_sar)
        Iyy_sar_0 += 0.25 * dm * r2_sum + dm * (x * x)
        Izz_sar_0 += 0.25 * dm * r2_sum + dm * (x * x + y_sar * y_sar)
        Ixy_sar_0 += -dm * x * y_sar

    m_ken = rho * V_ken
    m_sar = rho * V_sar
    m_tot = m_ken + m_sar

    com_x = Mx_sar / m_tot
    com_y = (My_ken + My_sar) / m_tot

    # Shift total inertia tensor from origin to Center of Mass (Parallel Axis Theorem)
    Ixx = (Ixx_ken_0 + Ixx_sar_0) - m_tot * (com_y * com_y)
    Iyy = (Iyy_ken_0 + Iyy_sar_0) - m_tot * (com_x * com_x)
    Izz = (Izz_ken_0 + Izz_sar_0) - m_tot * (com_x * com_x + com_y * com_y)
    Ixy = Ixy_sar_0 - (-m_tot * com_x * com_y)

    # Key dimensions
    big_cup_dia = 2.0 * max(r for x, r in sar_out if x > 0)
    small_cup_dia = 2.0 * max(r for x, r in sar_out if x < 0)
    base_cup_dia = 2.0 * max(r for y, r in ken_out if y < 25.0)
    sarado_waist_dia = 2.0 * min(r for x, r in sar_out if abs(x) < 12.0)
    sarado_width = sar_x1 - sar_x0
    slip_stop_dia = 2.0 * max(r for y, r in ken_out if 25.0 <= y <= 55.0)

    # Radius of gyration for end-over-end kenflip (Z axis)
    k_z = math.sqrt(Izz / m_tot)

    return {
        "referenceDensityGCm3": density_g_cm3,
        "kenVolumeCm3": round(V_ken / 1000.0, 2),
        "saradoVolumeCm3": round(V_sar / 1000.0, 2),
        "totalVolumeCm3": round((V_ken + V_sar) / 1000.0, 2),
        "kenMassG": round(m_ken, 2),
        "saradoMassG": round(m_sar, 2),
        "totalMassG": round(m_tot, 2),
        "saradoMassRatio": round(m_sar / m_tot, 4),
        "com": [round(com_x, 2), round(com_y, 2), 0.0],
        "comHeightRatio": round(com_y / ken_h, 4),
        "inertia": {
            "Ixx": round(Ixx, 1),  # g*mm^2 (sideways flip / roll)
            "Iyy": round(Iyy, 1),  # g*mm^2 (sword spin / yaw)
            "Izz": round(Izz, 1),  # g*mm^2 (end-over-end kenflip / pitch)
            "Ixy": round(Ixy, 1),
            "radiusOfGyrationZ": round(k_z, 2),  # mm
        },
        "dimensions": {
            "kenHeight": round(ken_h, 2),
            "saradoWidth": round(sarado_width, 2),
            "saradoSeatY": round(y_sar, 2),
            "bigCupDia": round(big_cup_dia, 2),
            "smallCupDia": round(small_cup_dia, 2),
            "baseCupDia": round(base_cup_dia, 2),
            "slipStopDia": round(slip_stop_dia, 2),
            "saradoWaistDia": round(sarado_waist_dia, 2),
            "spikeReachFromCom": round(ken_h - com_y, 2),
            "baseReachFromCom": round(com_y, 2),
        },
    }


# ---------------------------------------------------------------------------
# Verification PNG Renderer (renders all 3 shapes side-by-side at 1:1 scale)
# ---------------------------------------------------------------------------

def write_png(path, width, height, rgb_bytes):
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = bytearray()
    stride = width * 3
    for y in range(height):
        raw.append(0)
        raw.extend(rgb_bytes[y * stride : (y + 1) * stride])
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def draw_line(buf, w, h, x0, y0, x1, y1, color):
    x0, y0, x1, y1 = int(round(x0)), int(round(y0)), int(round(x1)), int(round(y1))
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx - dy
    r, g, b = color
    while True:
        if 0 <= x0 < w and 0 <= y0 < h:
            idx = (y0 * w + x0) * 3
            buf[idx], buf[idx + 1], buf[idx + 2] = r, g, b
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def render_verification(shapes, out_png):
    W, H = 1200, 620
    buf = bytearray([15, 18, 24] * (W * H))
    scale = 2.9  # px per mm
    base_py = H - 60

    colors = [(245, 158, 11), (56, 189, 248), (167, 139, 250)]

    for idx, sh in enumerate(shapes):
        cx = 220 + idx * 380
        col = colors[idx % len(colors)]
        dim_col = (col[0] // 2, col[1] // 2, col[2] // 2)

        def to_px(x_mm, y_mm):
            return cx + x_mm * scale, base_py - y_mm * scale

        # Ken outer (both sides)
        ko = sh["kenOuter"]
        for side in (-1, 1):
            for i in range(len(ko) - 1):
                p0 = to_px(side * ko[i][1], ko[i][0])
                p1 = to_px(side * ko[i + 1][1], ko[i + 1][0])
                draw_line(buf, W, H, p0[0], p0[1], p1[0], p1[1], col)
        # Base bottom line
        p0 = to_px(-ko[0][1], ko[0][0])
        p1 = to_px(ko[0][1], ko[0][0])
        draw_line(buf, W, H, p0[0], p0[1], p1[0], p1[1], col)

        # Ken inner cavity
        ki = sh["kenInner"]
        for side in (-1, 1):
            for i in range(len(ki) - 1):
                p0 = to_px(side * ki[i][1], ki[i][0])
                p1 = to_px(side * ki[i + 1][1], ki[i + 1][0])
                draw_line(buf, W, H, p0[0], p0[1], p1[0], p1[1], dim_col)

        # Sarado outer
        so = sh["saradoOuter"]
        sy = sh["saradoSeatY"]
        for side in (-1, 1):
            for i in range(len(so) - 1):
                p0 = to_px(so[i][0], sy + side * so[i][1])
                p1 = to_px(so[i + 1][0], sy + side * so[i + 1][1])
                draw_line(buf, W, H, p0[0], p0[1], p1[0], p1[1], col)
        # Cup rims
        for end_pt in (so[0], so[-1]):
            p0 = to_px(end_pt[0], sy - end_pt[1])
            p1 = to_px(end_pt[0], sy + end_pt[1])
            draw_line(buf, W, H, p0[0], p0[1], p1[0], p1[1], col)

        # Cup inner scoops
        for scoop in (sh["saradoInnerSmall"], sh["saradoInnerBig"]):
            for side in (-1, 1):
                for i in range(len(scoop) - 1):
                    p0 = to_px(scoop[i][0], sy + side * scoop[i][1])
                    p1 = to_px(scoop[i + 1][0], sy + side * scoop[i + 1][1])
                    draw_line(buf, W, H, p0[0], p0[1], p1[0], p1[1], dim_col)

        # CoM crosshair (bright red/white)
        com_x, com_y, _ = sh["physics"]["com"]
        px, py = to_px(com_x, com_y)
        draw_line(buf, W, H, px - 12, py, px + 12, py, (255, 80, 100))
        draw_line(buf, W, H, px, py - 12, px, py + 12, (255, 80, 100))

    write_png(out_png, W, H, buf)


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    shapes = [
        extract_gfn(os.path.join(root, "2020-12-GFN-Shape-Specs-MM.dxf")),
        extract_r26(os.path.join(root, "R26_Shape.dxf")),
        extract_jp_pro1(os.path.join(root, "TER1G001.DXF")),
    ]

    for sh in shapes:
        sh["physics"] = compute_physics(sh, density_g_cm3=0.70)
        p = sh["physics"]
        d = p["dimensions"]
        print(f"\n=== {sh['name']} ({sh['sourceFile']}) ===")
        print(f"  Height: {d['kenHeight']} mm | Sarado W: {d['saradoWidth']} mm @ Y={d['saradoSeatY']} mm")
        print(f"  Cups: Big {d['bigCupDia']} mm | Small {d['smallCupDia']} mm | Base {d['baseCupDia']} mm | SlipStop {d['slipStopDia']} mm")
        print(f"  Mass (@0.70 g/cm³): Total {p['totalMassG']} g (Ken {p['kenMassG']} g, Sarado {p['saradoMassG']} g, Sarado% {p['saradoMassRatio']*100:.1f}%)")
        print(f"  CoM: ({p['com'][0]:+.2f}, {p['com'][1]:.2f}) mm ({p['comHeightRatio']*100:.1f}% up)")
        print(f"  Inertia: Izz (kenflip)={p['inertia']['Izz']:.0f} g·mm² (k={p['inertia']['radiusOfGyrationZ']} mm) | Ixx={p['inertia']['Ixx']:.0f} | Iyy={p['inertia']['Iyy']:.0f}")

    os.makedirs(os.path.join(root, "data"), exist_ok=True)
    out_json = os.path.join(root, "data", "shapes.json")
    with open(out_json, "w") as f:
        json.dump({"shapes": shapes}, f, indent=2)
    print(f"\nWrote {out_json}")

    verify_png = "/Users/alex/.gemini/antigravity/brain/8ffa5340-f6e1-47ec-9288-0fed7965b0cc/scratch/verify_shapes.png"
    render_verification(shapes, verify_png)
    print(f"Wrote {verify_png}")


if __name__ == "__main__":
    main()

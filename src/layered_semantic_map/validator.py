"""Fail-closed validator for the Open 9-Layer Semantic Map Specification (v1.0 & v1.1 multi-floor)."""

from __future__ import annotations

import hashlib
import json
import math
from fractions import Fraction
from typing import Any, Dict, List, Optional, Sequence, Tuple

REQUIRED_LAYERS: Tuple[str, ...] = (
    "L1_pointcloud_2d",
    "L2_elevation_grid",
    "L3_floorplan_alignment",
    "L4_static_obstacles",
    "L5_electronic_fences",
    "L6_semantic_zones",
    "L7_road_graph",
    "L8_waypoints_docking",
    "L9_task_annotations",
)

SUPPORTED_SCHEMA_VERSIONS: Tuple[str, ...] = (
    "guma_layered_semantic_map/1.0",
    "guma_layered_semantic_map/1.1",
)

VALID_TRANSITION_KINDS: Tuple[str, ...] = ("elevator", "stairs")
VALID_ROBOT_PLATFORMS: Tuple[str, ...] = ("quadruped", "humanoid", "wheeled")
DEFAULT_FLOOR_ID = "F1"

_MIN_SPAN_M = 1e-3
_MIN_FLOOR_ELEVATION_DELTA_FRAC = Fraction(1, 2)
_MAX_COORD_ABS_V11 = 1e6
_MAX_COORD_ABS_V10 = 1e9
_MAX_FLOORS = 64
_MAX_TRANSITIONS = 256
_MAX_L1_POINTS = 50_000
_MAX_OBSTACLES_PER_FLOOR = 256
_MAX_FENCES_PER_FLOOR = 256
_MAX_ZONES_PER_FLOOR = 256
_MAX_POLYGON_VERTICES = 128
_MAX_ROAD_NODES_PER_FLOOR = 2_000
_MAX_ROAD_EDGES_PER_FLOOR = 8_000
_MAX_WAYPOINTS_PER_FLOOR = 1_000
_MAX_ANNOTATIONS_PER_FLOOR = 2_000
_MAX_ERRORS = 128
_MAX_TOTAL_GEOM_CHECKS = 200_000

_V11_ROOT_KEYS = {"schema_version", "map_id", "coordinate_frame", "floors", "floor_transitions"}
_V11_FLOOR_KEYS = {"floor_id", "name", "elevation_z_m", "bounds_m", "layers"}
_V11_BOUNDS_KEYS = {"x_min", "x_max", "y_min", "y_max"}
_V11_LAYER_KEYS = set(REQUIRED_LAYERS)
_V11_LAYER_ALLOWED_FIELDS: Dict[str, set[str]] = {
    "L1_pointcloud_2d": {"resolution_m", "points"},
    "L2_elevation_grid": {"resolution_m", "flat_floor_z_m"},
    "L3_floorplan_alignment": {"origin_xy_m", "yaw_rad", "scale_m_per_px"},
    "L4_static_obstacles": {"obstacles"},
    "L5_electronic_fences": {"fences"},
    "L6_semantic_zones": {"zones"},
    "L7_road_graph": {"nodes", "edges"},
    "L8_waypoints_docking": {"waypoints"},
    "L9_task_annotations": {"annotations"},
}
_V11_TRANSITION_KEYS = {
    "id", "kind", "from_floor", "to_floor", "from_xy", "to_xy",
    "bidirectional", "traversal_cost_m", "allowed_platforms",
}


def _has_lone_surrogate(text: str) -> bool:
    for ch in text:
        code = ord(ch)
        if 0xD800 <= code <= 0xDFFF:
            return True
    return False


def _safe_str_val(val: Any, default: str = "unknown") -> str:
    if val is None:
        return default
    if isinstance(val, int) and not isinstance(val, bool) and val.bit_length() > 100:
        return "<oversized-int>"
    if isinstance(val, str):
        return val
    try:
        return str(val)
    except Exception:
        return "<unprintable>"


def _safe_repr_val(val: Any) -> str:
    if isinstance(val, int) and not isinstance(val, bool) and val.bit_length() > 100:
        return "'<oversized-int>'"
    try:
        return repr(val)
    except Exception:
        return "'<unprintable>'"


def _add_err(errors: List[str], msg: str) -> None:
    if len(errors) < _MAX_ERRORS:
        errors.append(msg)
    elif len(errors) == _MAX_ERRORS:
        errors.append(f"Validation error cap ({_MAX_ERRORS}) reached; remaining errors suppressed")


def _as_finite_float(val: Any, *, max_abs: float = _MAX_COORD_ABS_V10) -> Optional[float]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    try:
        f = float(val)
    except OverflowError:
        return None
    if not math.isfinite(f) or abs(f) > max_abs:
        return None
    return f


def _parse_xy(pt: Any, *, allow_extra: bool = False, max_abs: float = _MAX_COORD_ABS_V10) -> Optional[Tuple[float, float]]:
    if not isinstance(pt, (list, tuple)):
        return None
    if allow_extra:
        if len(pt) < 2:
            return None
    else:
        if len(pt) != 2:
            return None
    x = _as_finite_float(pt[0], max_abs=max_abs)
    y = _as_finite_float(pt[1], max_abs=max_abs)
    if x is None or y is None:
        return None
    return (x, y)


def canonical_map_sha256(doc: Dict[str, Any]) -> str:
    """Compute a deterministic SHA-256 fingerprint of a validated map document."""
    payload = json.dumps(doc, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def polygon_area(polygon: Sequence[Sequence[float]]) -> float:
    """Exact origin-shifted unsigned shoelace area in square meters."""
    n = len(polygon)
    if n < 3:
        return 0.0
    x0 = Fraction(float(polygon[0][0]))
    y0 = Fraction(float(polygon[0][1]))
    acc = Fraction(0)
    for i in range(n):
        x1 = Fraction(float(polygon[i][0])) - x0
        y1 = Fraction(float(polygon[i][1])) - y0
        x2 = Fraction(float(polygon[(i + 1) % n][0])) - x0
        y2 = Fraction(float(polygon[(i + 1) % n][1])) - y0
        acc += x1 * y2 - x2 * y1
    return float(abs(acc) / 2)


def _point_to_segment_dist_sq_exact(
    pt: Tuple[float, float],
    a: Tuple[float, float],
    b: Tuple[float, float],
) -> Fraction:
    """Exact squared Euclidean distance from point pt to closed 2D segment a-b using Fraction arithmetic."""
    px, py = Fraction(pt[0]), Fraction(pt[1])
    ax, ay = Fraction(a[0]), Fraction(a[1])
    bx, by = Fraction(b[0]), Fraction(b[1])
    dx = bx - ax
    dy = by - ay
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq == 0:
        return (px - ax) * (px - ax) + (py - ay) * (py - ay)
    dot = (px - ax) * dx + (py - ay) * dy
    if dot <= 0:
        return (px - ax) * (px - ax) + (py - ay) * (py - ay)
    if dot >= seg_len_sq:
        return (px - bx) * (px - bx) + (py - by) * (py - by)
    # Closest point lies strictly in segment interior: perpendicular distance squared = cross^2 / seg_len_sq
    cross = (px - ax) * dy - (py - ay) * dx
    return (cross * cross) / seg_len_sq


def point_to_segment_distance(
    pt: Tuple[float, float],
    a: Tuple[float, float],
    b: Tuple[float, float],
) -> float:
    """Exact Euclidean distance from point pt to closed 2D segment a-b."""
    return math.sqrt(float(_point_to_segment_dist_sq_exact(pt, a, b)))


def point_on_segment(
    pt: Tuple[float, float],
    a: Tuple[float, float],
    b: Tuple[float, float],
    eps: float = 0.0,
) -> bool:
    """Return True if pt lies on closed segment a-b within exact distance tolerance eps."""
    r = Fraction(max(0.0, float(eps)))
    return _point_to_segment_dist_sq_exact(pt, a, b) <= r * r


def _point_in_polygon_exact(
    pt: Tuple[float, float],
    polygon: Sequence[Sequence[float]],
) -> bool:
    """Exact Fraction ray-casting point-in-polygon test (immune to large-coordinate float cancellation)."""
    n = len(polygon)
    if n < 3:
        return False
    px, py = Fraction(float(pt[0])), Fraction(float(pt[1]))
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = Fraction(float(polygon[i][0])), Fraction(float(polygon[i][1]))
        xj, yj = Fraction(float(polygon[j][0])), Fraction(float(polygon[j][1]))
        if (yi > py) != (yj > py):
            x_int = (xj - xi) * (py - yi) / (yj - yi) + xi
            if px < x_int:
                inside = not inside
        j = i
    return inside


def point_in_polygon(x: float, y: float, polygon: Sequence[Sequence[float]]) -> bool:
    """Exact ray-casting point-in-polygon test in 2D ENU coordinates (meters)."""
    return _point_in_polygon_exact((float(x), float(y)), polygon)


def _segments_intersect_exact(
    a: Tuple[float, float],
    b: Tuple[float, float],
    c: Tuple[float, float],
    d: Tuple[float, float],
) -> bool:
    """Exact Fraction-arithmetic 2D closed segment intersection test."""
    ax, ay = Fraction(a[0]), Fraction(a[1])
    bx, by = Fraction(b[0]), Fraction(b[1])
    cx, cy = Fraction(c[0]), Fraction(c[1])
    dx, dy = Fraction(d[0]), Fraction(d[1])

    def orient(px: Fraction, py: Fraction, qx: Fraction, qy: Fraction, rx: Fraction, ry: Fraction) -> Fraction:
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    def on_box(px: Fraction, py: Fraction, qx: Fraction, qy: Fraction, rx: Fraction, ry: Fraction) -> bool:
        return min(px, rx) <= qx <= max(px, rx) and min(py, ry) <= qy <= max(py, ry)

    o1 = orient(ax, ay, bx, by, cx, cy)
    o2 = orient(ax, ay, bx, by, dx, dy)
    o3 = orient(cx, cy, dx, dy, ax, ay)
    o4 = orient(cx, cy, dx, dy, bx, by)

    if ((o1 > 0 and o2 < 0) or (o1 < 0 and o2 > 0)) and ((o3 > 0 and o4 < 0) or (o3 < 0 and o4 > 0)):
        return True
    if o1 == 0 and on_box(ax, ay, cx, cy, bx, by):
        return True
    if o2 == 0 and on_box(ax, ay, dx, dy, bx, by):
        return True
    if o3 == 0 and on_box(cx, cy, ax, ay, dx, dy):
        return True
    if o4 == 0 and on_box(cx, cy, bx, by, dx, dy):
        return True
    return False


def _segment_to_segment_dist_sq_exact(
    a: Tuple[float, float],
    b: Tuple[float, float],
    c: Tuple[float, float],
    d: Tuple[float, float],
) -> Fraction:
    if _segments_intersect_exact(a, b, c, d):
        return Fraction(0)
    return min(
        _point_to_segment_dist_sq_exact(a, c, d),
        _point_to_segment_dist_sq_exact(b, c, d),
        _point_to_segment_dist_sq_exact(c, a, b),
        _point_to_segment_dist_sq_exact(d, a, b),
    )


def segment_to_segment_distance(
    a: Tuple[float, float],
    b: Tuple[float, float],
    c: Tuple[float, float],
    d: Tuple[float, float],
) -> float:
    """Exact minimum Euclidean distance between closed 2D segments a-b and c-d."""
    return math.sqrt(float(_segment_to_segment_dist_sq_exact(a, b, c, d)))


def point_in_or_near_polygon(
    pt: Tuple[float, float],
    poly: Sequence[Tuple[float, float]],
    clearance_m: float = 0.0,
) -> bool:
    """Exact Fraction test: True if pt is inside poly or within exact clearance_m of its boundary."""
    n = len(poly)
    if n < 3:
        return False
    r = Fraction(max(0.0, float(clearance_m)))
    r_sq = r * r
    for i in range(n):
        if _point_to_segment_dist_sq_exact(pt, poly[i], poly[(i + 1) % n]) <= r_sq:
            return True
    return _point_in_polygon_exact(pt, poly)


def _segment_intersects_polygon(
    a: Tuple[float, float],
    b: Tuple[float, float],
    poly: Sequence[Tuple[float, float]],
) -> bool:
    return segment_intersects_or_near_polygon(a, b, poly, clearance_m=0.0)


def segment_intersects_or_near_polygon(
    a: Tuple[float, float],
    b: Tuple[float, float],
    poly: Sequence[Tuple[float, float]],
    clearance_m: float = 0.0,
) -> bool:
    """Exact Fraction test: True if closed segment a-b intersects poly or comes within exact clearance_m of it."""
    n = len(poly)
    if n < 3:
        return False
    r = Fraction(max(0.0, float(clearance_m)))
    r_sq = r * r
    for i in range(n):
        if _segment_to_segment_dist_sq_exact(a, b, poly[i], poly[(i + 1) % n]) <= r_sq:
            return True
    if _point_in_polygon_exact(a, poly) or _point_in_polygon_exact(b, poly):
        return True
    return False


def _has_self_intersection(poly: Sequence[Tuple[float, float]], budget: Optional[List[int]] = None) -> bool:
    """Return True if any two non-adjacent edges of poly intersect (exact Fraction geometry with optional work budget)."""
    n = len(poly)
    if n < 4:
        return False
    for i in range(n):
        a1, a2 = poly[i], poly[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            if budget is not None:
                budget[0] += 1
                if budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                    return False
            b1, b2 = poly[j], poly[(j + 1) % n]
            if _segments_intersect_exact(a1, a2, b1, b2):
                return True
    return False


def _has_zero_length_edge(poly: Sequence[Tuple[float, float]]) -> bool:
    n = len(poly)
    for i in range(n):
        p1, p2 = poly[i], poly[(i + 1) % n]
        if p1[0] == p2[0] and p1[1] == p2[1]:
            return True
        if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) <= 1e-9:
            return True
    return False


def is_simple_polygon(poly: Sequence[Tuple[float, float]]) -> bool:
    """Return True if polygon has >= 3 distinct vertices, positive area, and no self-intersections."""
    if len(poly) < 3 or _has_zero_length_edge(poly):
        return False
    if _has_self_intersection(poly):
        return False
    return polygon_area(poly) > 1e-6


def _poly_aabb(poly: Sequence[Tuple[float, float]]) -> Tuple[float, float, float, float]:
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return (min(xs), max(xs), min(ys), max(ys))


def _validate_single_floor_body(
    *,
    prefix: str,
    bounds: Any,
    layers: Any,
    expected_z: Optional[float],
    is_v11: bool,
    errors: List[str],
    geom_budget: List[int],
) -> Dict[str, Any]:
    """Validate one floor's bounds_m and L1..L9 layers, returning parsed metrics and hazards."""
    max_abs = _MAX_COORD_ABS_V11 if is_v11 else _MAX_COORD_ABS_V10
    x_min = x_max = y_min = y_max = 0.0
    bounds_ok = False
    if not isinstance(bounds, dict):
        _add_err(errors, f"{prefix}Missing or invalid bounds_m object")
    else:
        if is_v11:
            extra_b = sorted(set(bounds.keys()) - _V11_BOUNDS_KEYS)
            if extra_b:
                _add_err(errors, f"{prefix}Unexpected fields in bounds_m: {extra_b}")
        bx0 = _as_finite_float(bounds.get("x_min"), max_abs=max_abs)
        bx1 = _as_finite_float(bounds.get("x_max"), max_abs=max_abs)
        by0 = _as_finite_float(bounds.get("y_min"), max_abs=max_abs)
        by1 = _as_finite_float(bounds.get("y_max"), max_abs=max_abs)
        if None in (bx0, bx1, by0, by1):
            _add_err(errors, f"{prefix}bounds_m fields (x_min, x_max, y_min, y_max) must be finite numbers")
        else:
            x_min, x_max, y_min, y_max = bx0, bx1, by0, by1  # type: ignore[assignment]
            if x_min >= x_max or y_min >= y_max:
                _add_err(errors, f"{prefix}Invalid bounds_m ordering: {bounds}")
            elif is_v11 and ((x_max - x_min) < _MIN_SPAN_M or (y_max - y_min) < _MIN_SPAN_M):
                _add_err(errors, f"{prefix}bounds_m span must be >= {_MIN_SPAN_M}m on both axes")
            else:
                bounds_ok = True

    empty_ret = {
        "layers_present": 0,
        "pointcloud_points": 0,
        "static_obstacles": 0,
        "electronic_fences": 0,
        "semantic_zones": 0,
        "road_nodes": 0,
        "road_edges": 0,
        "waypoints": 0,
        "annotations": 0,
        "bounds_ok": bounds_ok,
        "bounds": (x_min, x_max, y_min, y_max),
        "obstacle_polys": [],
        "fence_polys": [],
        "elevation_z_m": expected_z if expected_z is not None else 0.0,
    }

    if not isinstance(layers, dict):
        _add_err(errors, f"{prefix}Top-level 'layers' must be an object containing L1..L9")
        return empty_ret

    if is_v11:
        extra_l = sorted(set(layers.keys()) - _V11_LAYER_KEYS)
        if extra_l:
            _add_err(errors, f"{prefix}Unexpected layer keys in 'layers': {extra_l}")

    missing_or_bad = False
    for lname in REQUIRED_LAYERS:
        if lname not in layers:
            _add_err(errors, f"{prefix}Missing required semantic layer: {lname}")
            missing_or_bad = True
        elif not isinstance(layers[lname], dict):
            _add_err(errors, f"{prefix}Layer '{lname}' must be a JSON object, got {type(layers[lname]).__name__}")
            missing_or_bad = True
        elif is_v11:
            extra_lf = sorted(set(layers[lname].keys()) - _V11_LAYER_ALLOWED_FIELDS[lname])
            if extra_lf:
                _add_err(errors, f"{prefix}Layer '{lname}' contains unexpected fields: {extra_lf}")

    if missing_or_bad:
        empty_ret["layers_present"] = sum(1 for lname in REQUIRED_LAYERS if isinstance(layers.get(lname), dict))
        return empty_ret

    # L1 pointcloud (v1.0 requires finite resolution_m >= 0 per v1 schema; v1.1 strictly requires > 0)
    l1 = layers["L1_pointcloud_2d"]
    l1_res = _as_finite_float(l1.get("resolution_m"), max_abs=max_abs)
    if is_v11:
        if l1_res is None or l1_res <= 0.0:
            _add_err(errors, f"{prefix}L1_pointcloud_2d.resolution_m must be a positive finite number")
    else:
        if l1_res is None or l1_res < 0.0:
            _add_err(errors, f"{prefix}L1_pointcloud_2d.resolution_m must be a non-negative finite number")
    pts_raw = l1.get("points")
    if not isinstance(pts_raw, list) or len(pts_raw) == 0:
        _add_err(errors, f"{prefix}L1_pointcloud_2d.points must be a non-empty list of finite [x, y] pairs")
        pts_count = 0
    elif is_v11 and len(pts_raw) > _MAX_L1_POINTS:
        _add_err(errors, f"{prefix}L1_pointcloud_2d.points exceeds safety limit ({_MAX_L1_POINTS})")
        pts_count = len(pts_raw)
    else:
        pts_count = len(pts_raw)
        for idx, pt in enumerate(pts_raw):
            if _parse_xy(pt, allow_extra=not is_v11, max_abs=max_abs) is None:
                _add_err(errors, f"{prefix}L1_pointcloud_2d.points[{idx}] has invalid or non-finite coordinates")
                break

    # L2 elevation grid & L3 floorplan alignment
    l2_res = _as_finite_float(layers["L2_elevation_grid"].get("resolution_m"), max_abs=max_abs)
    l2_z = _as_finite_float(layers["L2_elevation_grid"].get("flat_floor_z_m"), max_abs=max_abs)
    if l2_res is None or l2_res <= 0.0 or l2_z is None:
        _add_err(errors, f"{prefix}L2_elevation_grid must specify finite positive resolution_m and finite flat_floor_z_m")
    elif expected_z is not None and abs(Fraction(l2_z) - Fraction(expected_z)) > Fraction(1, 1_000_000):
        _add_err(
            errors,
            f"{prefix}Floor elevation_z_m ({expected_z}) does not match L2_elevation_grid.flat_floor_z_m ({l2_z})",
        )

    l3_scale = _as_finite_float(layers["L3_floorplan_alignment"].get("scale_m_per_px"), max_abs=max_abs)
    l3_yaw = _as_finite_float(layers["L3_floorplan_alignment"].get("yaw_rad"), max_abs=max_abs)
    if _parse_xy(layers["L3_floorplan_alignment"].get("origin_xy_m"), allow_extra=not is_v11, max_abs=max_abs) is None or l3_scale is None or l3_scale <= 0.0 or l3_yaw is None:
        _add_err(
            errors,
            f"{prefix}L3_floorplan_alignment must specify finite origin_xy_m [x, y], finite yaw_rad, and positive finite scale_m_per_px",
        )

    # L4 static obstacles
    obstacles_raw = layers["L4_static_obstacles"].get("obstacles")
    obstacle_polys: List[Tuple[str, List[Tuple[float, float]], Tuple[float, float, float, float]]] = []
    if not isinstance(obstacles_raw, list):
        _add_err(errors, f"{prefix}L4_static_obstacles.obstacles must be a list")
    elif len(obstacles_raw) > _MAX_OBSTACLES_PER_FLOOR:
        _add_err(errors, f"{prefix}L4_static_obstacles.obstacles exceeds safety limit ({_MAX_OBSTACLES_PER_FLOOR})")
    else:
        for o_idx, ob in enumerate(obstacles_raw):
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            if not isinstance(ob, dict):
                _add_err(errors, f"{prefix}L4_static_obstacles.obstacles[{o_idx}] must be an object")
                continue
            if "id" in ob and not isinstance(ob.get("id"), str):
                _add_err(errors, f"{prefix}L4_static_obstacles.obstacles[{o_idx}].id must be a string")
            oid = _safe_str_val(ob.get("id", f"obstacle_{o_idx}"), f"obstacle_{o_idx}")
            poly_raw = ob.get("polygon")
            if not isinstance(poly_raw, list) or len(poly_raw) < 3:
                _add_err(errors, f"{prefix}L4_static_obstacles.obstacles[{o_idx}] must have >= 3 finite polygon vertices")
                continue
            if len(poly_raw) > _MAX_POLYGON_VERTICES:
                _add_err(errors, f"{prefix}L4_static_obstacles '{oid}' exceeds max polygon vertices ({_MAX_POLYGON_VERTICES})")
                continue
            parsed_ob: List[Tuple[float, float]] = []
            bad_v = False
            for v in poly_raw:
                pv = _parse_xy(v, allow_extra=not is_v11, max_abs=max_abs)
                if pv is None:
                    bad_v = True
                    break
                parsed_ob.append(pv)
            if bad_v:
                _add_err(errors, f"{prefix}L4_static_obstacles.obstacles[{o_idx}] must have >= 3 finite polygon vertices")
            elif _has_zero_length_edge(parsed_ob):
                _add_err(errors, f"{prefix}L4_static_obstacles '{oid}' has duplicate/zero-length polygon edge")
            elif _has_self_intersection(parsed_ob, geom_budget):
                _add_err(errors, f"{prefix}L4_static_obstacles '{oid}' has self-intersecting polygon")
            elif geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            elif polygon_area(parsed_ob) <= 1e-6:
                _add_err(errors, f"{prefix}L4_static_obstacles '{oid}' has zero/degenerate polygon area")
            else:
                obstacle_polys.append((oid, parsed_ob, _poly_aabb(parsed_ob)))

    # L5 electronic fences
    fences_raw = layers["L5_electronic_fences"].get("fences")
    fence_polys: List[Tuple[str, List[Tuple[float, float]], Tuple[float, float, float, float]]] = []
    if not isinstance(fences_raw, list):
        _add_err(errors, f"{prefix}L5_electronic_fences.fences must be a list")
    elif len(fences_raw) > _MAX_FENCES_PER_FLOOR:
        _add_err(errors, f"{prefix}L5_electronic_fences.fences exceeds safety limit ({_MAX_FENCES_PER_FLOOR})")
    else:
        for f_idx, fence in enumerate(fences_raw):
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            if not isinstance(fence, dict):
                _add_err(errors, f"{prefix}L5_electronic_fences.fences[{f_idx}] must be an object")
                continue
            if "id" in fence and not isinstance(fence.get("id"), str):
                _add_err(errors, f"{prefix}L5_electronic_fences.fences[{f_idx}].id must be a string")
            if "kind" in fence and not isinstance(fence.get("kind"), str):
                _add_err(errors, f"{prefix}L5_electronic_fences.fences[{f_idx}].kind must be a string")
            fid = _safe_str_val(fence.get("id", f"fence_{f_idx}"), f"fence_{f_idx}")
            poly_raw = fence.get("polygon", [])
            if not isinstance(poly_raw, list) or len(poly_raw) < 3:
                _add_err(errors, f"{prefix}L5_electronic_fences '{fid}' must have >= 3 polygon vertices")
                continue
            if len(poly_raw) > _MAX_POLYGON_VERTICES:
                _add_err(errors, f"{prefix}L5_electronic_fences '{fid}' exceeds max polygon vertices ({_MAX_POLYGON_VERTICES})")
                continue
            parsed_poly: List[Tuple[float, float]] = []
            bad_v = False
            for v in poly_raw:
                pv = _parse_xy(v, allow_extra=not is_v11, max_abs=max_abs)
                if pv is None:
                    bad_v = True
                    break
                parsed_poly.append(pv)
            if bad_v:
                _add_err(errors, f"{prefix}L5_electronic_fences '{fid}' contains non-finite vertex coordinates")
            elif _has_zero_length_edge(parsed_poly):
                _add_err(errors, f"{prefix}L5_electronic_fences '{fid}' has duplicate/zero-length polygon edge")
            elif _has_self_intersection(parsed_poly, geom_budget):
                _add_err(errors, f"{prefix}L5_electronic_fences '{fid}' has self-intersecting polygon")
            elif geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            elif polygon_area(parsed_poly) <= 1e-6:
                _add_err(errors, f"{prefix}L5_electronic_fences '{fid}' has zero/degenerate polygon area")
            else:
                fence_polys.append((fid, parsed_poly, _poly_aabb(parsed_poly)))

    # L6 semantic zones
    zones_raw = layers["L6_semantic_zones"].get("zones")
    zone_count = 0
    if not isinstance(zones_raw, list):
        _add_err(errors, f"{prefix}L6_semantic_zones.zones must be a list")
    elif len(zones_raw) > _MAX_ZONES_PER_FLOOR:
        _add_err(errors, f"{prefix}L6_semantic_zones.zones exceeds safety limit ({_MAX_ZONES_PER_FLOOR})")
    else:
        for z_idx, zone in enumerate(zones_raw):
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            if not isinstance(zone, dict):
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}] must be an object")
                continue
            if "id" in zone and not isinstance(zone.get("id"), str):
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}].id must be a string")
            if "label" in zone and not isinstance(zone.get("label"), str):
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}].label must be a string")
            poly_raw = zone.get("polygon")
            if not isinstance(poly_raw, list) or len(poly_raw) < 3:
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}] must have >= 3 finite polygon vertices")
                continue
            if len(poly_raw) > _MAX_POLYGON_VERTICES:
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}] exceeds max polygon vertices ({_MAX_POLYGON_VERTICES})")
                continue
            parsed_z: List[Tuple[float, float]] = []
            bad_z = False
            for v in poly_raw:
                pv = _parse_xy(v, allow_extra=not is_v11, max_abs=max_abs)
                if pv is None:
                    bad_z = True
                    break
                parsed_z.append(pv)
            if bad_z:
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}] must have >= 3 finite polygon vertices")
            elif is_v11 and (_has_self_intersection(parsed_z, geom_budget) or polygon_area(parsed_z) <= 1e-6):
                _add_err(errors, f"{prefix}L6_semantic_zones.zones[{z_idx}] has degenerate or self-intersecting polygon")
            else:
                zone_count += 1

    # L7 road graph nodes & edges (shared global geometry budget)
    road_graph = layers["L7_road_graph"]
    nodes_raw = road_graph.get("nodes")
    edges_raw = road_graph.get("edges")
    node_coords: Dict[str, Tuple[float, float]] = {}
    if not isinstance(nodes_raw, list) or not isinstance(edges_raw, list):
        _add_err(errors, f"{prefix}L7_road_graph must contain list fields 'nodes' and 'edges'")
    elif len(nodes_raw) > _MAX_ROAD_NODES_PER_FLOOR or len(edges_raw) > _MAX_ROAD_EDGES_PER_FLOOR:
        _add_err(
            errors,
            f"{prefix}L7_road_graph exceeds safety limits (nodes<={_MAX_ROAD_NODES_PER_FLOOR}, edges<={_MAX_ROAD_EDGES_PER_FLOOR})",
        )
    else:
        for n_idx, n in enumerate(nodes_raw):
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            if not isinstance(n, dict) or not isinstance(n.get("id"), str) or not n["id"].strip():
                _add_err(errors, f"{prefix}L7_road_graph.nodes[{n_idx}] missing valid string 'id'")
                continue
            nid = n["id"]
            nx, ny = _as_finite_float(n.get("x"), max_abs=max_abs), _as_finite_float(n.get("y"), max_abs=max_abs)
            if nx is None or ny is None:
                _add_err(errors, f"{prefix}L7_road_graph node '{nid}' has non-finite coordinates")
                continue
            if nid in node_coords:
                _add_err(errors, f"{prefix}Duplicate L7_road_graph node id: {nid!r}")
                continue
            if bounds_ok and not (x_min <= nx <= x_max and y_min <= ny <= y_max):
                _add_err(errors, f"{prefix}L7_road_graph node '{nid}' ({nx}, {ny}) lies outside map bounds_m")
            for fid_f, poly, (hx0, hx1, hy0, hy1) in fence_polys:
                if hx0 <= nx <= hx1 and hy0 <= ny <= hy1:
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon((nx, ny), poly, 0.0):
                        _add_err(errors, f"{prefix}Safety conflict: L7 road node '{nid}' falls inside L5 electronic fence '{fid_f}'")
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break
            for oid, poly, (hx0, hx1, hy0, hy1) in obstacle_polys:
                if hx0 <= nx <= hx1 and hy0 <= ny <= hy1:
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon((nx, ny), poly, 0.0):
                        _add_err(errors, f"{prefix}Safety conflict: L7 road node '{nid}' falls inside L4 static obstacle '{oid}'")
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break
            node_coords[nid] = (nx, ny)

        for e_idx, edge in enumerate(edges_raw):
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            if not isinstance(edge, dict):
                _add_err(errors, f"{prefix}L7_road_graph.edges[{e_idx}] must be an object")
                continue
            if "bidirectional" in edge and not isinstance(edge.get("bidirectional"), bool):
                _add_err(errors, f"{prefix}L7_road_graph.edges[{e_idx}].bidirectional must be a boolean")
            u_raw, v_raw = edge.get("from"), edge.get("to")
            if not isinstance(u_raw, str) or not isinstance(v_raw, str):
                _add_err(errors, f"{prefix}L7_road_graph edge[{e_idx}] 'from' and 'to' must be strings")
                continue
            if u_raw not in node_coords or v_raw not in node_coords:
                _add_err(errors, f"{prefix}L7_road_graph edge[{e_idx}] references unknown node ({u_raw!r} -> {v_raw!r})")
                continue
            pa, pb = node_coords[u_raw], node_coords[v_raw]
            ex0, ex1 = min(pa[0], pb[0]), max(pa[0], pb[0])
            ey0, ey1 = min(pa[1], pb[1]), max(pa[1], pb[1])
            for fid_f, poly, (hx0, hx1, hy0, hy1) in fence_polys:
                if ex1 < hx0 or ex0 > hx1 or ey1 < hy0 or ey0 > hy1:
                    continue
                geom_budget[0] += len(poly)
                if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                    _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                    break
                if _segment_intersects_polygon(pa, pb, poly):
                    _add_err(errors, f"{prefix}Safety conflict: L7 road edge ({u_raw} -> {v_raw}) intersects L5 electronic fence '{fid_f}'")
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break
            for oid, poly, (hx0, hx1, hy0, hy1) in obstacle_polys:
                if ex1 < hx0 or ex0 > hx1 or ey1 < hy0 or ey0 > hy1:
                    continue
                geom_budget[0] += len(poly)
                if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                    _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                    break
                if _segment_intersects_polygon(pa, pb, poly):
                    _add_err(errors, f"{prefix}Safety conflict: L7 road edge ({u_raw} -> {v_raw}) intersects L4 static obstacle '{oid}'")
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break

    # L8 waypoints
    waypoints_raw = layers["L8_waypoints_docking"].get("waypoints")
    wp_count = 0
    seen_wp_ids: set[str] = set()
    if not isinstance(waypoints_raw, list):
        _add_err(errors, f"{prefix}L8_waypoints_docking.waypoints must be a list")
    elif len(waypoints_raw) > _MAX_WAYPOINTS_PER_FLOOR:
        _add_err(errors, f"{prefix}L8_waypoints_docking.waypoints exceeds safety limit ({_MAX_WAYPOINTS_PER_FLOOR})")
    else:
        wp_count = len(waypoints_raw)
        for wp in waypoints_raw:
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            if not isinstance(wp, dict):
                _add_err(errors, f"{prefix}L8 waypoint entry must be an object")
                continue
            wid_raw = wp.get("id")
            if is_v11:
                if not isinstance(wid_raw, str) or not wid_raw or wid_raw != wid_raw.strip() or "," in wid_raw:
                    _add_err(
                        errors,
                        f"{prefix}L8 waypoint 'id' must be a non-empty trimmed string without commas (got {_safe_repr_val(wid_raw)})",
                    )
                    continue
            else:
                if not isinstance(wid_raw, str) or not wid_raw.strip():
                    _add_err(
                        errors,
                        f"{prefix}L8 waypoint 'id' must be a non-empty string (got {_safe_repr_val(wid_raw)})",
                    )
                    continue
            if wid_raw in seen_wp_ids:
                _add_err(errors, f"{prefix}Duplicate L8 waypoint id: {wid_raw!r}")
                continue
            seen_wp_ids.add(wid_raw)
            wid = wid_raw
            if "yaw_rad" in wp and _as_finite_float(wp.get("yaw_rad"), max_abs=max_abs) is None:
                _add_err(errors, f"{prefix}L8 waypoint '{wid}' field 'yaw_rad' must be a finite number")
            if "kind" in wp and not isinstance(wp.get("kind"), str):
                _add_err(errors, f"{prefix}L8 waypoint '{wid}' field 'kind' must be a string")
            wx, wy = _as_finite_float(wp.get("x"), max_abs=max_abs), _as_finite_float(wp.get("y"), max_abs=max_abs)
            if wx is None or wy is None:
                _add_err(errors, f"{prefix}L8 waypoint '{wid}' has non-finite coordinates")
                continue
            if bounds_ok and not (x_min <= wx <= x_max and y_min <= wy <= y_max):
                _add_err(errors, f"{prefix}L8 waypoint '{wid}' ({wx}, {wy}) lies outside map bounds_m")
            for fid_f, poly, (hx0, hx1, hy0, hy1) in fence_polys:
                if hx0 <= wx <= hx1 and hy0 <= wy <= hy1:
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon((wx, wy), poly, 0.0):
                        _add_err(errors, f"{prefix}Safety conflict: L8 waypoint '{wid}' ({wx}, {wy}) falls inside L5 electronic fence '{fid_f}'")
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break
            for oid, poly, (hx0, hx1, hy0, hy1) in obstacle_polys:
                if hx0 <= wx <= hx1 and hy0 <= wy <= hy1:
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"{prefix}Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon((wx, wy), poly, 0.0):
                        _add_err(errors, f"{prefix}Safety conflict: L8 waypoint '{wid}' ({wx}, {wy}) falls inside L4 static obstacle '{oid}'")
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break

    # L9 task annotations
    annotations_raw = layers["L9_task_annotations"].get("annotations")
    ann_count = 0
    if not isinstance(annotations_raw, list):
        _add_err(errors, f"{prefix}L9_task_annotations.annotations must be a list")
    elif len(annotations_raw) > _MAX_ANNOTATIONS_PER_FLOOR:
        _add_err(errors, f"{prefix}L9_task_annotations.annotations exceeds safety limit ({_MAX_ANNOTATIONS_PER_FLOOR})")
    else:
        ann_count = len(annotations_raw)
        for a_idx, ann in enumerate(annotations_raw):
            if not isinstance(ann, dict):
                _add_err(errors, f"{prefix}L9_task_annotations.annotations[{a_idx}] must be an object")
                continue
            if "id" in ann and not isinstance(ann.get("id"), str):
                _add_err(errors, f"{prefix}L9_task_annotations.annotations[{a_idx}].id must be a string")
            if "note" in ann and not isinstance(ann.get("note"), str):
                _add_err(errors, f"{prefix}L9_task_annotations.annotations[{a_idx}].note must be a string")
            if is_v11:
                twp = ann.get("target_waypoint")
                if not isinstance(twp, str) or twp not in seen_wp_ids:
                    _add_err(
                        errors,
                        f"{prefix}L9_task_annotations.annotations[{a_idx}] references unknown target_waypoint {twp!r}",
                    )

    return {
        "layers_present": len(REQUIRED_LAYERS),
        "pointcloud_points": pts_count,
        "static_obstacles": len(obstacle_polys),
        "electronic_fences": len(fence_polys),
        "semantic_zones": zone_count,
        "road_nodes": len(node_coords),
        "road_edges": len(edges_raw) if isinstance(edges_raw, list) else 0,
        "waypoints": wp_count,
        "annotations": ann_count,
        "bounds_ok": bounds_ok,
        "bounds": (x_min, x_max, y_min, y_max),
        "obstacle_polys": [(oid, poly) for oid, poly, _ in obstacle_polys],
        "fence_polys": [(fid_f, poly) for fid_f, poly, _ in fence_polys],
        "elevation_z_m": expected_z if expected_z is not None else (l2_z if l2_z is not None else 0.0),
    }


def validate_layered_map(doc: Dict[str, Any]) -> Dict[str, Any]:
    """Validate single-floor (v1.0) or multi-floor (v1.1) 9-layer semantic maps fail-closed."""
    errors: List[str] = []
    warnings: List[str] = []
    geom_budget: List[int] = [0]

    if not isinstance(doc, dict):
        return {
            "schema": "guma_layered_map_audit/1.0.0",
            "map_id": None,
            "passed": False,
            "errors": ["Root document must be a JSON object"],
            "warnings": [],
            "summary": {},
        }

    schema_ver = doc.get("schema_version")
    if schema_ver not in SUPPORTED_SCHEMA_VERSIONS:
        _add_err(errors, f"Unsupported schema_version: {schema_ver!r}")

    map_id = doc.get("map_id")
    if not isinstance(map_id, str) or not map_id.strip() or _has_lone_surrogate(map_id):
        _add_err(errors, "Missing, empty, or invalid string 'map_id'")

    if doc.get("coordinate_frame") != "ENU_RIGHT_HANDED_METERS":
        _add_err(errors, f"Unsupported coordinate_frame: {doc.get('coordinate_frame')!r}")

    if schema_ver == "guma_layered_semantic_map/1.0":
        if "floors" in doc or "floor_transitions" in doc:
            _add_err(
                errors,
                "v1.0 documents must not contain multi-floor 'floors' or 'floor_transitions' fields; use schema_version 'guma_layered_semantic_map/1.1'",
            )
        metrics = _validate_single_floor_body(
            prefix="",
            bounds=doc.get("bounds_m"),
            layers=doc.get("layers"),
            expected_z=None,
            is_v11=False,
            errors=errors,
            geom_budget=geom_budget,
        )
        return {
            "schema": "guma_layered_map_audit/1.0.0",
            "map_id": map_id,
            "passed": len(errors) == 0,
            "errors": errors,
            "warnings": warnings,
            "summary": {
                "layers_present": metrics["layers_present"],
                "pointcloud_points": metrics["pointcloud_points"],
                "electronic_fences": metrics["electronic_fences"],
                "semantic_zones": metrics["semantic_zones"],
                "road_nodes": metrics["road_nodes"],
                "road_edges": metrics["road_edges"],
                "waypoints": metrics["waypoints"],
                "annotations": metrics["annotations"],
            },
        }

    if schema_ver != "guma_layered_semantic_map/1.1":
        return {
            "schema": "guma_layered_map_audit/1.0.0",
            "map_id": map_id,
            "passed": False,
            "errors": errors,
            "warnings": warnings,
            "summary": {},
        }

    # Multi-floor v1.1 strict schema parity
    extra_root = sorted(set(doc.keys()) - _V11_ROOT_KEYS)
    if extra_root:
        _add_err(errors, f"Unexpected top-level fields in v1.1 document: {extra_root}")

    floors_raw = doc.get("floors")
    floor_registry: Dict[str, Dict[str, Any]] = {}
    totals = {
        "layers_present": 0,
        "pointcloud_points": 0,
        "static_obstacles": 0,
        "electronic_fences": 0,
        "semantic_zones": 0,
        "road_nodes": 0,
        "road_edges": 0,
        "waypoints": 0,
        "annotations": 0,
    }

    if not isinstance(floors_raw, list) or len(floors_raw) == 0:
        _add_err(errors, "Multi-floor v1.1 document must contain a non-empty 'floors' list")
    elif len(floors_raw) > _MAX_FLOORS:
        _add_err(errors, f"Multi-floor document exceeds max supported floor count ({_MAX_FLOORS})")
    else:
        for f_idx, fl in enumerate(floors_raw):
            if not isinstance(fl, dict):
                _add_err(errors, f"floors[{f_idx}] must be a JSON object")
                continue
            extra_fl = sorted(set(fl.keys()) - _V11_FLOOR_KEYS)
            if extra_fl:
                _add_err(errors, f"floors[{f_idx}] contains unexpected fields: {extra_fl}")
            if "name" in fl and not isinstance(fl.get("name"), str):
                _add_err(errors, f"floors[{f_idx}].name must be a string when provided")
            fid_raw = fl.get("floor_id")
            if not isinstance(fid_raw, str) or not fid_raw or fid_raw != fid_raw.strip() or _has_lone_surrogate(fid_raw):
                _add_err(errors, f"floors[{f_idx}] missing valid trimmed string 'floor_id'")
                continue
            fid = fid_raw
            if fid in floor_registry:
                _add_err(errors, f"Duplicate floor_id: {fid!r}")
                continue
            elev = _as_finite_float(fl.get("elevation_z_m"), max_abs=_MAX_COORD_ABS_V11)
            if elev is None:
                _add_err(errors, f"Floor '{fid}' missing finite 'elevation_z_m'")
            metrics = _validate_single_floor_body(
                prefix=f"[floor:{fid}] ",
                bounds=fl.get("bounds_m"),
                layers=fl.get("layers"),
                expected_z=elev,
                is_v11=True,
                errors=errors,
                geom_budget=geom_budget,
            )
            floor_registry[fid] = metrics
            for k in totals:
                totals[k] += metrics[k]

    transitions_raw = doc.get("floor_transitions", [])
    valid_transitions = 0
    seen_tr_ids: set[str] = set()
    if not isinstance(transitions_raw, list):
        _add_err(errors, "'floor_transitions' must be a list")
    elif len(transitions_raw) > _MAX_TRANSITIONS:
        _add_err(errors, f"'floor_transitions' exceeds max supported count ({_MAX_TRANSITIONS})")
    else:
        for t_idx, tr in enumerate(transitions_raw):
            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                _add_err(errors, f"Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                break
            err_before = len(errors)
            if not isinstance(tr, dict):
                _add_err(errors, f"floor_transitions[{t_idx}] must be a JSON object")
                continue
            extra_tr = sorted(set(tr.keys()) - _V11_TRANSITION_KEYS)
            if extra_tr:
                _add_err(errors, f"floor_transitions[{t_idx}] contains unexpected fields: {extra_tr}")
            tid_raw = tr.get("id")
            if not isinstance(tid_raw, str) or not tid_raw or tid_raw != tid_raw.strip() or _has_lone_surrogate(tid_raw):
                _add_err(errors, f"floor_transitions[{t_idx}] missing valid trimmed string 'id'")
                continue
            tid = tid_raw
            if tid in seen_tr_ids:
                _add_err(errors, f"Duplicate floor_transition id: {tid!r}")
                continue
            seen_tr_ids.add(tid)

            kind = tr.get("kind")
            if kind not in VALID_TRANSITION_KINDS:
                _add_err(errors, f"floor_transition '{tid}' has invalid kind {kind!r} (expected {VALID_TRANSITION_KINDS})")

            from_fl = tr.get("from_floor")
            to_fl = tr.get("to_floor")
            if not isinstance(from_fl, str) or from_fl not in floor_registry:
                _add_err(errors, f"floor_transition '{tid}' references unknown from_floor {from_fl!r}")
            if not isinstance(to_fl, str) or to_fl not in floor_registry:
                _add_err(errors, f"floor_transition '{tid}' references unknown to_floor {to_fl!r}")
            if isinstance(from_fl, str) and isinstance(to_fl, str):
                if from_fl == to_fl:
                    _add_err(errors, f"floor_transition '{tid}' must connect two distinct floors (got {from_fl!r} -> {to_fl!r})")
                elif from_fl in floor_registry and to_fl in floor_registry:
                    dz_exact = abs(
                        Fraction(floor_registry[to_fl]["elevation_z_m"])
                        - Fraction(floor_registry[from_fl]["elevation_z_m"])
                    )
                    if dz_exact < _MIN_FLOOR_ELEVATION_DELTA_FRAC:
                        _add_err(
                            errors,
                            f"floor_transition '{tid}' connects floors '{from_fl}' and '{to_fl}' with exact elevation difference {float(dz_exact):.6f}m < 0.5m",
                        )

            cost = _as_finite_float(tr.get("traversal_cost_m"), max_abs=_MAX_COORD_ABS_V11)
            if cost is None or cost <= 0.0:
                _add_err(errors, f"floor_transition '{tid}' must specify positive finite 'traversal_cost_m'")

            if "bidirectional" not in tr or not isinstance(tr.get("bidirectional"), bool):
                _add_err(errors, f"floor_transition '{tid}' must explicitly specify boolean 'bidirectional'")

            if "allowed_platforms" in tr:
                allowed = tr.get("allowed_platforms")
                if (
                    not isinstance(allowed, list)
                    or len(allowed) == 0
                    or any(not isinstance(p, str) or p not in VALID_ROBOT_PLATFORMS for p in allowed)
                ):
                    _add_err(
                        errors,
                        f"floor_transition '{tid}' field 'allowed_platforms' must be a non-empty subset of {VALID_ROBOT_PLATFORMS}",
                    )
                elif kind == "stairs" and "wheeled" in allowed:
                    _add_err(
                        errors,
                        f"Safety conflict: floor_transition '{tid}' (kind='stairs') cannot authorize 'wheeled' platform",
                    )

            from_xy = _parse_xy(tr.get("from_xy"), allow_extra=False, max_abs=_MAX_COORD_ABS_V11)
            to_xy = _parse_xy(tr.get("to_xy"), allow_extra=False, max_abs=_MAX_COORD_ABS_V11)
            if from_xy is None:
                _add_err(errors, f"floor_transition '{tid}' has invalid or non-finite 'from_xy'")
            elif isinstance(from_fl, str) and from_fl in floor_registry:
                fm = floor_registry[from_fl]
                bx0, bx1, by0, by1 = fm["bounds"]
                if fm["bounds_ok"] and not (bx0 <= from_xy[0] <= bx1 and by0 <= from_xy[1] <= by1):
                    _add_err(errors, f"floor_transition '{tid}' from_xy {from_xy} lies outside floor '{from_fl}' bounds_m")
                for fid_f, poly in fm["fence_polys"]:
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon(from_xy, poly, 0.0):
                        _add_err(errors, f"Safety conflict: floor_transition '{tid}' from_xy falls inside L5 electronic fence '{fid_f}' on floor '{from_fl}'")
                for oid, poly in fm["obstacle_polys"]:
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        break
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon(from_xy, poly, 0.0):
                        _add_err(errors, f"Safety conflict: floor_transition '{tid}' from_xy falls inside L4 static obstacle '{oid}' on floor '{from_fl}'")

            if to_xy is None:
                _add_err(errors, f"floor_transition '{tid}' has invalid or non-finite 'to_xy'")
            elif isinstance(to_fl, str) and to_fl in floor_registry:
                tm = floor_registry[to_fl]
                bx0, bx1, by0, by1 = tm["bounds"]
                if tm["bounds_ok"] and not (bx0 <= to_xy[0] <= bx1 and by0 <= to_xy[1] <= by1):
                    _add_err(errors, f"floor_transition '{tid}' to_xy {to_xy} lies outside floor '{to_fl}' bounds_m")
                for fid_f, poly in tm["fence_polys"]:
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        break
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon(to_xy, poly, 0.0):
                        _add_err(errors, f"Safety conflict: floor_transition '{tid}' to_xy falls inside L5 electronic fence '{fid_f}' on floor '{to_fl}'")
                for oid, poly in tm["obstacle_polys"]:
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        break
                    geom_budget[0] += len(poly)
                    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                        _add_err(errors, f"Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")
                        break
                    if point_in_or_near_polygon(to_xy, poly, 0.0):
                        _add_err(errors, f"Safety conflict: floor_transition '{tid}' to_xy falls inside L4 static obstacle '{oid}' on floor '{to_fl}'")

            if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS:
                break
            if len(errors) == err_before:
                valid_transitions += 1

    if geom_budget[0] > _MAX_TOTAL_GEOM_CHECKS and not any("Global geometry validation budget" in e for e in errors):
        _add_err(errors, f"Global geometry validation budget ({_MAX_TOTAL_GEOM_CHECKS}) exceeded")

    return {
        "schema": "guma_layered_map_audit/1.1.0",
        "map_id": map_id,
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "summary": {
            "layers_present": totals["layers_present"],
            "pointcloud_points": totals["pointcloud_points"],
            "static_obstacles": totals["static_obstacles"],
            "electronic_fences": totals["electronic_fences"],
            "semantic_zones": totals["semantic_zones"],
            "road_nodes": totals["road_nodes"],
            "road_edges": totals["road_edges"],
            "waypoints": totals["waypoints"],
            "annotations": totals["annotations"],
            "floors": len(floor_registry),
            "floor_transitions": valid_transitions,
        },
    }


def normalize_map_floors(doc: Dict[str, Any]) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Return canonical (floors_list, transitions_list) for a validated v1.0 or v1.1 map document."""
    if doc.get("schema_version") == "guma_layered_semantic_map/1.1" and "floors" in doc:
        floors = []
        for fl in doc["floors"]:
            floors.append(
                {
                    "floor_id": str(fl["floor_id"]),
                    "name": str(fl.get("name", fl["floor_id"])),
                    "elevation_z_m": float(fl["elevation_z_m"]),
                    "bounds_m": fl["bounds_m"],
                    "layers": fl["layers"],
                }
            )
        transitions = []
        for tr in doc.get("floor_transitions", []):
            kind = str(tr["kind"])
            default_platforms = ["quadruped", "humanoid"] if kind == "stairs" else list(VALID_ROBOT_PLATFORMS)
            raw_allowed = tr.get("allowed_platforms")
            allowed = list(raw_allowed) if isinstance(raw_allowed, list) else default_platforms
            if kind == "stairs":
                allowed = [p for p in allowed if p != "wheeled"]
            transitions.append(
                {
                    "id": str(tr["id"]),
                    "kind": kind,
                    "from_floor": str(tr["from_floor"]),
                    "to_floor": str(tr["to_floor"]),
                    "from_xy": [float(tr["from_xy"][0]), float(tr["from_xy"][1])],
                    "to_xy": [float(tr["to_xy"][0]), float(tr["to_xy"][1])],
                    "bidirectional": bool(tr["bidirectional"]),
                    "traversal_cost_m": float(tr["traversal_cost_m"]),
                    "allowed_platforms": allowed,
                }
            )
        return floors, transitions

    l2 = doc["layers"]["L2_elevation_grid"]
    return (
        [
            {
                "floor_id": DEFAULT_FLOOR_ID,
                "name": "Main Floor",
                "elevation_z_m": float(l2["flat_floor_z_m"]),
                "bounds_m": doc["bounds_m"],
                "layers": doc["layers"],
            }
        ],
        [],
    )

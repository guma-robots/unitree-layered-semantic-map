"""Deterministic multi-floor semantic A* path planner and independent route verifier (v1.1)."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from fractions import Fraction
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from .validator import (
    VALID_ROBOT_PLATFORMS,
    canonical_map_sha256,
    normalize_map_floors,
    point_in_or_near_polygon,
    segment_intersects_or_near_polygon,
    validate_layered_map,
)

MAX_TOTAL_GRID_CELLS = 200_000
MAX_ASTAR_EXPANSIONS = 300_000
MAX_PAIRWISE_LOS_SPECIALS = 64
MAX_SMOOTH_SEG_CHECKS = 8_000
MAX_ROUTE_WAYPOINTS = 10_000
MIN_GRID_RESOLUTION_M = 0.1
MAX_GRID_RESOLUTION_M = 2.0
MAX_ROBOT_RADIUS_M = 5.0
SAFETY_SCOPE_LABEL = "offline_2d_footprint_and_portal_graph_check_only"

_NEIGHBOR_STEPS: Tuple[Tuple[int, int], ...] = (
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
)


@dataclass(frozen=True)
class _Hazard:
    layer: str
    hazard_id: str
    polygon: Tuple[Tuple[float, float], ...]
    min_x: float
    max_x: float
    min_y: float
    max_y: float


@dataclass(frozen=True)
class _FloorContext:
    floor_id: str
    floor_idx: int
    name: str
    elevation_z_m: float
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    hazards: Tuple[_Hazard, ...]
    zones: Tuple[Tuple[str, Tuple[Tuple[float, float], ...]], ...]
    waypoints: Dict[str, Tuple[float, float]]


def _safe_float(val: Any) -> Optional[float]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    try:
        f = float(val)
    except OverflowError:
        return None
    return f if math.isfinite(f) else None


def _sanitize_param_for_json(val: Any) -> Any:
    if isinstance(val, bool) or val is None or isinstance(val, str):
        return val
    if isinstance(val, int):
        if val.bit_length() > 100:
            return "<oversized-int>"
        return val
    if isinstance(val, float):
        return val if math.isfinite(val) else str(val)
    if isinstance(val, (tuple, list)):
        return [_sanitize_param_for_json(x) for x in val[:8]]
    return "<unsupported-value>"


def _make_hazard(layer: str, hazard_id: str, poly_raw: Sequence[Sequence[float]]) -> _Hazard:
    poly = tuple((float(v[0]), float(v[1])) for v in poly_raw)
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return _Hazard(
        layer=layer,
        hazard_id=hazard_id,
        polygon=poly,
        min_x=min(xs),
        max_x=max(xs),
        min_y=min(ys),
        max_y=max(ys),
    )


def _point_inside_footprint_bounds(pt: Tuple[float, float], fc: _FloorContext, clearance_m: float) -> bool:
    """Exact Fraction check: robot disk of radius clearance_m centered at pt stays strictly inside floor bounds."""
    r = Fraction(max(0.0, float(clearance_m)))
    px, py = Fraction(pt[0]), Fraction(pt[1])
    return (
        Fraction(fc.x_min) + r <= px <= Fraction(fc.x_max) - r
        and Fraction(fc.y_min) + r <= py <= Fraction(fc.y_max) - r
    )


def _point_first_hazard_hit(
    pt: Tuple[float, float],
    hazards: Sequence[_Hazard],
    clearance_m: float,
) -> Optional[_Hazard]:
    px, py = pt
    # Generous AABB pre-filter margin guarantees zero false skips even at large coordinates
    pad = clearance_m + max(1e-3, abs(px) * 1e-12, abs(py) * 1e-12)
    for h in hazards:
        if px < h.min_x - pad or px > h.max_x + pad or py < h.min_y - pad or py > h.max_y + pad:
            continue
        if point_in_or_near_polygon(pt, h.polygon, clearance_m):
            return h
    return None


def _segment_first_hazard_hit(
    a: Tuple[float, float],
    b: Tuple[float, float],
    hazards: Sequence[_Hazard],
    clearance_m: float,
) -> Optional[_Hazard]:
    smin_x = min(a[0], b[0])
    smax_x = max(a[0], b[0])
    smin_y = min(a[1], b[1])
    smax_y = max(a[1], b[1])
    scale = max(abs(a[0]), abs(a[1]), abs(b[0]), abs(b[1]))
    pad = clearance_m + max(1e-3, scale * 1e-12)
    for h in hazards:
        if smax_x < h.min_x - pad or smin_x > h.max_x + pad or smax_y < h.min_y - pad or smin_y > h.max_y + pad:
            continue
        if segment_intersects_or_near_polygon(a, b, h.polygon, clearance_m):
            return h
    return None


def _semantic_zone_for_point(
    pt: Tuple[float, float],
    zones: Sequence[Tuple[str, Tuple[Tuple[float, float], ...]]],
) -> Optional[str]:
    matched = sorted(zid for zid, poly in zones if point_in_or_near_polygon(pt, poly, 0.0))
    return matched[0] if matched else None


def _build_floor_contexts(doc: Dict[str, Any]) -> Tuple[Dict[str, _FloorContext], List[str], List[Dict[str, Any]]]:
    floors_norm, transitions = normalize_map_floors(doc)
    contexts: Dict[str, _FloorContext] = {}
    order: List[str] = []
    for idx, fl in enumerate(floors_norm):
        fid = fl["floor_id"]
        b = fl["bounds_m"]
        layers = fl["layers"]
        hazards: List[_Hazard] = []
        for o_idx, ob in enumerate(layers["L4_static_obstacles"]["obstacles"]):
            hazards.append(_make_hazard("L4_static_obstacles", str(ob.get("id", f"obstacle_{o_idx}")), ob["polygon"]))
        for f_idx, fe in enumerate(layers["L5_electronic_fences"]["fences"]):
            hazards.append(_make_hazard("L5_electronic_fences", str(fe.get("id", f"fence_{f_idx}")), fe["polygon"]))
        zones: List[Tuple[str, Tuple[Tuple[float, float], ...]]] = []
        for z_idx, zn in enumerate(layers["L6_semantic_zones"]["zones"]):
            zid = str(zn.get("id", f"zone_{z_idx}"))
            zones.append((zid, tuple((float(v[0]), float(v[1])) for v in zn["polygon"])))
        wps: Dict[str, Tuple[float, float]] = {}
        for wp in layers["L8_waypoints_docking"]["waypoints"]:
            raw_id = wp.get("id")
            if isinstance(raw_id, str) and raw_id:
                wps[raw_id] = (float(wp["x"]), float(wp["y"]))
        contexts[fid] = _FloorContext(
            floor_id=fid,
            floor_idx=idx,
            name=fl["name"],
            elevation_z_m=float(fl["elevation_z_m"]),
            x_min=float(b["x_min"]),
            x_max=float(b["x_max"]),
            y_min=float(b["y_min"]),
            y_max=float(b["y_max"]),
            hazards=tuple(hazards),
            zones=tuple(zones),
            waypoints=wps,
        )
        order.append(fid)
    return contexts, order, transitions


def _parse_endpoint(
    spec: Union[str, Tuple[float, float], Sequence[float]],
    floor_hint: Optional[str],
    contexts: Dict[str, _FloorContext],
    floor_order: List[str],
    label: str,
) -> Tuple[Optional[Tuple[str, Tuple[float, float], str]], Optional[str]]:
    """Resolve an endpoint specified as exact waypoint ID, 'x,y' string, or (x, y) pair."""
    if floor_hint is not None and floor_hint not in contexts:
        return None, f"{label} references unknown floor_id {_sanitize_param_for_json(floor_hint)!r}"

    if isinstance(spec, (tuple, list)):
        if len(spec) != 2:
            return None, f"{label} coordinate tuple must have exactly 2 elements"
        x = _safe_float(spec[0])
        y = _safe_float(spec[1])
        if x is None or y is None:
            return None, f"{label} coordinate values must be finite numbers"
        if floor_hint is None:
            if len(floor_order) > 1:
                return None, f"{label} coordinate endpoint is ambiguous on multi-floor map; specify floor explicitly"
            fid = floor_order[0]
        else:
            fid = floor_hint
        return (fid, (x, y), f"coord({x:.3f},{y:.3f})"), None

    if not isinstance(spec, str) or not spec.strip():
        return None, f"{label} must be a waypoint ID string, 'x,y' string, or (x, y) coordinate pair"

    if floor_hint is not None:
        fc = contexts[floor_hint]
        if spec in fc.waypoints:
            return (floor_hint, fc.waypoints[spec], spec), None
    else:
        exact_matches = [(fid, contexts[fid].waypoints[spec]) for fid in floor_order if spec in contexts[fid].waypoints]
        if len(exact_matches) == 1:
            return (exact_matches[0][0], exact_matches[0][1], spec), None
        if len(exact_matches) > 1:
            matched_floors = [m[0] for m in exact_matches]
            return None, f"{label} waypoint {spec!r} is ambiguous across floors {matched_floors}; specify floor explicitly"

    spec_str = spec.strip()
    if "," in spec_str:
        parts = [p.strip() for p in spec_str.split(",")]
        if len(parts) != 2:
            return None, f"{label} coordinate string {spec_str!r} must have format 'x,y'"
        try:
            x = _safe_float(float(parts[0]))
            y = _safe_float(float(parts[1]))
        except (ValueError, OverflowError):
            return None, f"{label} coordinate string {spec_str!r} contains invalid numeric values"
        if x is None or y is None:
            return None, f"{label} coordinate string {spec_str!r} contains non-finite values"
        if floor_hint is None:
            if len(floor_order) > 1:
                return None, f"{label} coordinate endpoint {spec_str!r} is ambiguous on multi-floor map; specify floor explicitly"
            fid = floor_order[0]
        else:
            fid = floor_hint
        return (fid, (x, y), f"coord({x:.3f},{y:.3f})"), None

    if floor_hint is not None:
        return None, f"{label} waypoint {spec!r} not found on floor {floor_hint!r}"
    return None, f"{label} waypoint {spec!r} not found on any floor"


def _compute_admissible_portal_heuristic(
    floor_order: List[str],
    goal_floor: str,
    goal_xy: Tuple[float, float],
    portal_nodes_by_floor: Dict[str, List[Tuple[str, Tuple[float, float]]]],
    portal_directed_edges: Sequence[Tuple[str, str, Fraction]],
) -> Dict[str, Fraction]:
    """Compute exact admissible lower-bound remaining cost (Fraction) from every portal node to GOAL via reverse Dijkstra."""
    goal_id = "__GOAL__"
    rev_adj: Dict[str, List[Tuple[str, Fraction]]] = {goal_id: []}

    for fid in floor_order:
        for pid, _ in portal_nodes_by_floor.get(fid, ()):
            rev_adj.setdefault(pid, [])

    _LB_SCALE = Fraction(999_999_999_999, 1_000_000_000_000)
    for fid in floor_order:
        items: List[Tuple[str, Tuple[float, float]]] = list(portal_nodes_by_floor.get(fid, ()))
        if fid == goal_floor:
            items.append((goal_id, goal_xy))
        for i in range(len(items)):
            id_a, xy_a = items[i]
            for j in range(i + 1, len(items)):
                id_b, xy_b = items[j]
                d = Fraction(math.hypot(xy_b[0] - xy_a[0], xy_b[1] - xy_a[1])) * _LB_SCALE
                rev_adj.setdefault(id_b, []).append((id_a, d))
                rev_adj.setdefault(id_a, []).append((id_b, d))

    for src_pid, dst_pid, cost in portal_directed_edges:
        rev_adj.setdefault(dst_pid, []).append((src_pid, cost))

    dist: Dict[str, Fraction] = {goal_id: Fraction(0)}
    pq: List[Tuple[Fraction, str]] = [(Fraction(0), goal_id)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        for v, w in rev_adj.get(u, ()):
            nd = d + w
            prev_v = dist.get(v)
            if prev_v is None or nd < prev_v:
                dist[v] = nd
                heapq.heappush(pq, (nd, v))
    return dist


def _smooth_floor_leg(
    pts: List[Tuple[float, float]],
    hazards: Sequence[_Hazard],
    clearance_m: float,
) -> List[Tuple[float, float]]:
    """Bounded greedy line-of-sight string-pulling that shortcuts only on exact continuous clearance."""
    if len(pts) <= 2:
        return list(pts)
    smoothed: List[Tuple[float, float]] = [pts[0]]
    i = 0
    n = len(pts)
    checks = 0
    while i < n - 1:
        best = i + 1
        if checks < MAX_SMOOTH_SEG_CHECKS:
            for j in range(n - 1, i + 1, -1):
                checks += 1
                if _segment_first_hazard_hit(pts[i], pts[j], hazards, clearance_m) is None:
                    best = j
                    break
                if checks >= MAX_SMOOTH_SEG_CHECKS:
                    break
        smoothed.append(pts[best])
        i = best
    return smoothed


def verify_route_against_map(
    doc: Dict[str, Any],
    route_doc: Dict[str, Any],
    *,
    require_map_hash: bool = True,
) -> Tuple[bool, List[str]]:
    """
    Independent fail-closed route verifier checking a route document against a semantic map:
    - Re-validates the map and verifies map_id + canonical map_sha256 binding;
    - Verifies waypoint sequence continuity (no bools), exact elevation, exact Fraction footprint bounds, and L4/L5 clearance;
    - Verifies every walk segment against L4/L5 exact Fraction geometry;
    - Verifies every transition segment's authorization, mode, platform, landing coordinates, AND landing-to-waypoint clearance;
    - Reconciles all summary fields (waypoint_count, floors_traversed, transitions_used, distances, costs) against verified segments.
    """
    errors: List[str] = []
    if not isinstance(route_doc, dict):
        return False, ["Route document must be a JSON object"]
    if route_doc.get("schema") != "guma_semantic_route/1.1.0":
        return False, [
            f"Unsupported route schema {_sanitize_param_for_json(route_doc.get('schema'))!r} (expected 'guma_semantic_route/1.1.0')"
        ]
    if route_doc.get("passed") is not True:
        return False, ["Route document does not have passed=true"]

    map_audit = validate_layered_map(doc)
    if not map_audit["passed"]:
        return False, [f"Invalid semantic map: {e}" for e in map_audit["errors"]]

    if route_doc.get("map_id") != doc.get("map_id"):
        return False, [
            f"Route map_id ({_sanitize_param_for_json(route_doc.get('map_id'))!r}) does not match map ({_sanitize_param_for_json(doc.get('map_id'))!r})"
        ]

    expected_hash = canonical_map_sha256(doc)
    route_hash = route_doc.get("map_sha256")
    if require_map_hash:
        if not isinstance(route_hash, str) or route_hash != expected_hash:
            return False, ["Route map_sha256 does not match current map document (stale or unbound route)"]
    elif route_hash is not None and route_hash != expected_hash:
        return False, ["Route map_sha256 does not match current map document"]

    params = route_doc.get("parameters")
    if not isinstance(params, dict):
        return False, ["Route document missing 'parameters' object"]

    clearance = _safe_float(params.get("robot_radius_m"))
    if clearance is None or not (0.0 <= clearance <= MAX_ROBOT_RADIUS_M):
        return False, [f"Route parameters.robot_radius_m must be in [0.0, {MAX_ROBOT_RADIUS_M}]"]

    robot_platform = params.get("robot_platform")
    if not isinstance(robot_platform, str) or robot_platform not in VALID_ROBOT_PLATFORMS:
        return False, [f"Route parameters.robot_platform must be one of {VALID_ROBOT_PLATFORMS}"]

    allow_stairs = params.get("allow_stairs")
    if not isinstance(allow_stairs, bool):
        return False, ["Route parameters.allow_stairs must be a boolean"]

    summary = route_doc.get("summary")
    if not isinstance(summary, dict):
        return False, ["Route document missing 'summary' object"]

    waypoints = route_doc.get("waypoints")
    segments = route_doc.get("segments")
    if not isinstance(waypoints, list) or len(waypoints) == 0:
        return False, ["Route document must contain a non-empty 'waypoints' list"]
    if len(waypoints) > MAX_ROUTE_WAYPOINTS:
        return False, [f"Route waypoint count ({len(waypoints)}) exceeds safety limit ({MAX_ROUTE_WAYPOINTS})"]
    if not isinstance(segments, list):
        return False, ["Route document must contain a 'segments' list"]
    if len(segments) != len(waypoints) - 1:
        return False, [f"Route segments length ({len(segments)}) must equal len(waypoints) - 1 ({len(waypoints) - 1})"]

    contexts, floor_order, transitions = _build_floor_contexts(doc)
    if "start" not in params or "goal" not in params:
        return False, ["Route parameters must declare both 'start' and 'goal' endpoints"]
    p_s_floor = params.get("start_floor")
    p_g_floor = params.get("goal_floor")
    if p_s_floor is not None and not isinstance(p_s_floor, str):
        return False, ["Route parameters.start_floor must be a string or null"]
    if p_g_floor is not None and not isinstance(p_g_floor, str):
        return False, ["Route parameters.goal_floor must be a string or null"]
    decl_start, decl_s_err = _parse_endpoint(params.get("start"), p_s_floor, contexts, floor_order, "Route parameters.start")
    if decl_s_err is not None or decl_start is None:
        return False, [decl_s_err or "Route parameters.start is invalid"]
    decl_goal, decl_g_err = _parse_endpoint(params.get("goal"), p_g_floor, contexts, floor_order, "Route parameters.goal")
    if decl_g_err is not None or decl_goal is None:
        return False, [decl_g_err or "Route parameters.goal is invalid"]
    active_transitions: Dict[Tuple[str, str, str], Tuple[Dict[str, Any], Tuple[float, float], Tuple[float, float]]] = {}
    for tr in transitions:
        tid = tr["id"]
        kind = tr["kind"]
        if kind == "stairs" and (not allow_stairs or robot_platform == "wheeled"):
            continue
        if robot_platform not in tr["allowed_platforms"]:
            continue
        f_from, f_to = tr["from_floor"], tr["to_floor"]
        xy_from = (float(tr["from_xy"][0]), float(tr["from_xy"][1]))
        xy_to = (float(tr["to_xy"][0]), float(tr["to_xy"][1]))
        if not _point_inside_footprint_bounds(xy_from, contexts[f_from], clearance):
            continue
        if not _point_inside_footprint_bounds(xy_to, contexts[f_to], clearance):
            continue
        if _point_first_hazard_hit(xy_from, contexts[f_from].hazards, clearance) is not None:
            continue
        if _point_first_hazard_hit(xy_to, contexts[f_to].hazards, clearance) is not None:
            continue
        active_transitions[(tid, f_from, f_to)] = (tr, xy_from, xy_to)
        if tr["bidirectional"]:
            active_transitions[(tid, f_to, f_from)] = (tr, xy_to, xy_from)

    parsed_wps: List[Tuple[str, float, float, float]] = []
    valid_wp_kinds = {"start", "transit", "portal_entry", "portal_exit", "goal"}
    recomputed_floors: List[str] = []
    for idx, wp in enumerate(waypoints):
        if not isinstance(wp, dict):
            errors.append(f"Waypoint[{idx}] must be a JSON object")
            continue
        seq_val = wp.get("seq")
        if type(seq_val) is not int or seq_val != idx:
            errors.append(f"Waypoint[{idx}] has invalid or non-contiguous integer seq {_sanitize_param_for_json(seq_val)!r}")
        wp_kind = wp.get("kind")
        if not isinstance(wp_kind, str) or wp_kind not in valid_wp_kinds:
            errors.append(f"Waypoint[{idx}] has invalid kind {_sanitize_param_for_json(wp_kind)!r}")
        elif idx == 0 and len(waypoints) == 1 and wp_kind != "goal":
            errors.append(f"Single-waypoint route must have kind='goal', got {wp_kind!r}")
        elif idx == 0 and len(waypoints) > 1 and wp_kind != "start":
            errors.append(f"First waypoint must have kind='start', got {wp_kind!r}")
        elif idx == len(waypoints) - 1 and wp_kind != "goal":
            errors.append(f"Last waypoint must have kind='goal', got {wp_kind!r}")
        fid = wp.get("floor_id")
        if not isinstance(fid, str) or fid not in contexts:
            errors.append(f"Waypoint[{idx}] references unknown floor_id {_sanitize_param_for_json(fid)!r}")
            continue
        fc = contexts[fid]
        wx = _safe_float(wp.get("x"))
        wy = _safe_float(wp.get("y"))
        wz = _safe_float(wp.get("z_m"))
        if wx is None or wy is None or wz is None:
            errors.append(f"Waypoint[{idx}] has non-finite coordinates")
            continue
        if Fraction(wz) != Fraction(fc.elevation_z_m):
            errors.append(f"Waypoint[{idx}] z_m ({wz}) does not match exact floor '{fid}' elevation ({fc.elevation_z_m})")
        pt = (wx, wy)
        if not _point_inside_footprint_bounds(pt, fc, clearance):
            errors.append(
                f"Waypoint[{idx}] {pt} on floor '{fid}' violates footprint bounds with clearance={clearance}m"
            )
        hit = _point_first_hazard_hit(pt, fc.hazards, clearance)
        if hit is not None:
            errors.append(
                f"Waypoint[{idx}] {pt} on floor '{fid}' violates clearance ({clearance}m) against {hit.layer} '{hit.hazard_id}'"
            )
        parsed_wps.append((fid, wx, wy, wz))
        if not recomputed_floors or recomputed_floors[-1] != fid:
            recomputed_floors.append(fid)

    if errors:
        return False, errors

    # Verify trajectory endpoints match declared start and goal endpoints exactly
    s_decl_floor, (s_decl_x, s_decl_y), _ = decl_start
    g_decl_floor, (g_decl_x, g_decl_y), _ = decl_goal
    w0_f, w0_x, w0_y, _ = parsed_wps[0]
    wn_f, wn_x, wn_y, _ = parsed_wps[-1]
    if w0_f != s_decl_floor or Fraction(w0_x) != Fraction(s_decl_x) or Fraction(w0_y) != Fraction(s_decl_y):
        return False, [
            f"First waypoint ({w0_f}, {w0_x}, {w0_y}) does not match declared parameters.start ({s_decl_floor}, {s_decl_x}, {s_decl_y})"
        ]
    if wn_f != g_decl_floor or Fraction(wn_x) != Fraction(g_decl_x) or Fraction(wn_y) != Fraction(g_decl_y):
        return False, [
            f"Last waypoint ({wn_f}, {wn_x}, {wn_y}) does not match declared parameters.goal ({g_decl_floor}, {g_decl_x}, {g_decl_y})"
        ]

    recomputed_transitions: List[str] = []
    recomputed_walk_dist = 0.0
    recomputed_horiz_dist = 0.0
    recomputed_vert_dist = 0.0
    recomputed_total_dist = 0.0
    recomputed_tr_cost = 0.0

    for s_idx, seg in enumerate(segments):
        if not isinstance(seg, dict):
            errors.append(f"Segment[{s_idx}] must be a JSON object")
            continue
        f_seq = seg.get("from_seq")
        t_seq = seg.get("to_seq")
        if type(f_seq) is not int or type(t_seq) is not int or f_seq != s_idx or t_seq != s_idx + 1:
            errors.append(
                f"Segment[{s_idx}] breaks integer waypoint continuity ({_sanitize_param_for_json(f_seq)!r}->{_sanitize_param_for_json(t_seq)!r}, expected {s_idx}->{s_idx + 1})"
            )
            continue
        seg_dist_claimed = _safe_float(seg.get("distance_m"))
        seg_cost_claimed = _safe_float(seg.get("cost_m"))
        if seg_dist_claimed is None or seg_dist_claimed < 0.0:
            errors.append(f"Segment[{s_idx}].distance_m must be a non-negative finite number")
        if seg_cost_claimed is None or seg_cost_claimed < 0.0:
            errors.append(f"Segment[{s_idx}].cost_m must be a non-negative finite number")

        u_fid, ux, uy, uz = parsed_wps[s_idx]
        v_fid, vx, vy, vz = parsed_wps[s_idx + 1]
        mode = seg.get("mode")
        if mode == "walk":
            if u_fid != v_fid or seg.get("floor_id") != u_fid:
                errors.append(f"Walk segment[{s_idx}] floor mismatch ({u_fid}->{v_fid}, seg.floor_id={seg.get('floor_id')!r})")
                continue
            if seg.get("transition_id") is not None:
                errors.append(f"Walk segment[{s_idx}] must have transition_id=None")
            fc = contexts[u_fid]
            hit = _segment_first_hazard_hit((ux, uy), (vx, vy), fc.hazards, clearance)
            if hit is not None:
                errors.append(
                    f"Walk segment[{s_idx}] ({ux},{uy})->({vx},{vy}) on floor '{u_fid}' intrudes into {hit.layer} '{hit.hazard_id}'"
                )
            d = math.hypot(vx - ux, vy - uy)
            if seg_dist_claimed is not None and abs(seg_dist_claimed - round(d, 4)) > 1e-4:
                errors.append(f"Walk segment[{s_idx}].distance_m ({seg_dist_claimed}) disagrees with geometry ({round(d, 4)})")
            if seg_cost_claimed is not None and abs(seg_cost_claimed - round(d, 4)) > 1e-4:
                errors.append(f"Walk segment[{s_idx}].cost_m ({seg_cost_claimed}) disagrees with geometry ({round(d, 4)})")
            recomputed_walk_dist += d
            recomputed_horiz_dist += d
            recomputed_total_dist += d
        elif mode in ("elevator", "stairs"):
            tid = seg.get("transition_id")
            key = (str(tid), u_fid, v_fid)
            if key not in active_transitions:
                errors.append(f"Transition segment[{s_idx}] uses unauthorized or unknown portal {key}")
                continue
            tr, exp_from_xy, exp_to_xy = active_transitions[key]
            if mode != tr["kind"]:
                errors.append(f"Transition segment[{s_idx}] mode {mode!r} does not match portal kind {tr['kind']!r}")
            if seg.get("floor_id") != f"{u_fid}->{v_fid}":
                errors.append(f"Transition segment[{s_idx}] floor_id mismatch ({seg.get('floor_id')!r})")
            if math.hypot(ux - exp_from_xy[0], uy - exp_from_xy[1]) > 1e-6 or _segment_first_hazard_hit((ux, uy), exp_from_xy, contexts[u_fid].hazards, clearance) is not None:
                errors.append(
                    f"Transition segment[{s_idx}] entry coordinate {(ux, uy)} drifted or separated from portal '{tid}' landing {exp_from_xy}"
                )
            if math.hypot(vx - exp_to_xy[0], vy - exp_to_xy[1]) > 1e-6 or _segment_first_hazard_hit((vx, vy), exp_to_xy, contexts[v_fid].hazards, clearance) is not None:
                errors.append(
                    f"Transition segment[{s_idx}] exit coordinate {(vx, vy)} drifted or separated from portal '{tid}' landing {exp_to_xy}"
                )
            recomputed_transitions.append(str(tid))
            d_xy = math.hypot(vx - ux, vy - uy)
            d_z = abs(vz - uz)
            d_3d = math.sqrt((vx - ux) ** 2 + (vy - uy) ** 2 + d_z ** 2)
            tr_cost = float(tr["traversal_cost_m"])
            if seg_dist_claimed is not None and abs(seg_dist_claimed - round(d_3d, 4)) > 1e-4:
                errors.append(f"Transition segment[{s_idx}].distance_m ({seg_dist_claimed}) disagrees with geometry ({round(d_3d, 4)})")
            if seg_cost_claimed is not None and abs(seg_cost_claimed - round(tr_cost, 4)) > 1e-4:
                errors.append(f"Transition segment[{s_idx}].cost_m ({seg_cost_claimed}) disagrees with portal cost ({round(tr_cost, 4)})")
            recomputed_horiz_dist += d_xy
            recomputed_vert_dist += d_z
            recomputed_total_dist += d_3d
            recomputed_tr_cost += tr_cost
        else:
            errors.append(f"Segment[{s_idx}] has unsupported mode {_sanitize_param_for_json(mode)!r}")

    if errors:
        return False, errors

    # Reconcile summary claims against independently recomputed verified segments
    if summary.get("safety_verified") is not True:
        errors.append("Route summary.safety_verified must be true")
    exp_nodes = summary.get("expanded_nodes")
    if type(exp_nodes) is not int or exp_nodes < 1:
        errors.append("Route summary.expanded_nodes must be a positive integer")
    if type(summary.get("waypoint_count")) is not int or summary.get("waypoint_count") != len(waypoints):
        errors.append("Route summary.waypoint_count does not match verified waypoints length")
    if summary.get("floors_traversed") != recomputed_floors:
        errors.append("Route summary.floors_traversed does not match verified waypoints")
    if summary.get("transitions_used") != recomputed_transitions:
        errors.append("Route summary.transitions_used does not match verified transition segments")

    metric_checks = (
        ("walk_distance_m", recomputed_walk_dist),
        ("horizontal_distance_m", recomputed_horiz_dist),
        ("vertical_distance_m", recomputed_vert_dist),
        ("total_distance_m", recomputed_total_dist),
        ("transition_cost_m", recomputed_tr_cost),
        ("total_cost_m", recomputed_walk_dist + recomputed_tr_cost),
    )
    for field_name, expected_val in metric_checks:
        got_val = _safe_float(summary.get(field_name))
        if got_val is None or abs(got_val - round(expected_val, 4)) > 1e-4:
            errors.append(
                f"Route summary.{field_name} ({_sanitize_param_for_json(summary.get(field_name))!r}) disagrees with verified segments ({round(expected_val, 4)})"
            )

    return len(errors) == 0, errors


def plan_semantic_route(
    doc: Dict[str, Any],
    start: Union[str, Tuple[float, float], Sequence[float]],
    goal: Union[str, Tuple[float, float], Sequence[float]],
    *,
    start_floor: Optional[str] = None,
    goal_floor: Optional[str] = None,
    grid_resolution_m: float = 0.5,
    robot_radius_m: float = 0.35,
    robot_platform: str = "quadruped",
    allow_stairs: bool = True,
    smooth: bool = True,
) -> Dict[str, Any]:
    """Plan a deterministic, footprint-safe single- or multi-floor route using admissible A* over the 9-layer semantic map."""
    def _fail(errs: List[str], warns: Optional[List[str]] = None, map_hash: Optional[str] = None) -> Dict[str, Any]:
        return {
            "schema": "guma_semantic_route/1.1.0",
            "map_id": doc.get("map_id") if isinstance(doc, dict) and isinstance(doc.get("map_id"), str) else None,
            "map_sha256": map_hash,
            "safety_scope": SAFETY_SCOPE_LABEL,
            "passed": False,
            "errors": errs,
            "warnings": warns or [],
            "parameters": {
                "start": _sanitize_param_for_json(start),
                "goal": _sanitize_param_for_json(goal),
                "start_floor": _sanitize_param_for_json(start_floor),
                "goal_floor": _sanitize_param_for_json(goal_floor),
                "grid_resolution_m": _sanitize_param_for_json(grid_resolution_m),
                "robot_radius_m": _sanitize_param_for_json(robot_radius_m),
                "robot_platform": _sanitize_param_for_json(robot_platform),
                "allow_stairs": _sanitize_param_for_json(allow_stairs),
                "smooth": _sanitize_param_for_json(smooth),
            },
            "summary": {
                "total_distance_m": 0.0,
                "walk_distance_m": 0.0,
                "horizontal_distance_m": 0.0,
                "vertical_distance_m": 0.0,
                "transition_cost_m": 0.0,
                "total_cost_m": 0.0,
                "waypoint_count": 0,
                "floors_traversed": [],
                "transitions_used": [],
                "expanded_nodes": 0,
                "safety_verified": False,
            },
            "waypoints": [],
            "segments": [],
        }

    # 1. Validate planner parameters fail-closed
    param_errors: List[str] = []
    res = _safe_float(grid_resolution_m)
    if res is None:
        param_errors.append("grid_resolution_m must be a finite number")
    elif not (MIN_GRID_RESOLUTION_M <= res <= MAX_GRID_RESOLUTION_M):
        param_errors.append(
            f"grid_resolution_m must be within [{MIN_GRID_RESOLUTION_M}, {MAX_GRID_RESOLUTION_M}] meters"
        )

    clearance = _safe_float(robot_radius_m)
    if clearance is None:
        param_errors.append("robot_radius_m must be a finite number")
    elif not (0.0 <= clearance <= MAX_ROBOT_RADIUS_M):
        param_errors.append(f"robot_radius_m must be within [0.0, {MAX_ROBOT_RADIUS_M}] meters")

    if not isinstance(robot_platform, str) or robot_platform not in VALID_ROBOT_PLATFORMS:
        param_errors.append(
            f"robot_platform must be one of {VALID_ROBOT_PLATFORMS}, got {_sanitize_param_for_json(robot_platform)!r}"
        )

    if not isinstance(allow_stairs, bool):
        param_errors.append("allow_stairs must be a boolean")
    if not isinstance(smooth, bool):
        param_errors.append("smooth must be a boolean")

    if param_errors or res is None or clearance is None:
        return _fail(param_errors)

    # 2. Validate semantic map fail-closed
    map_audit = validate_layered_map(doc)
    if not map_audit["passed"]:
        return _fail([f"Invalid semantic map: {e}" for e in map_audit["errors"]])

    map_hash = canonical_map_sha256(doc)
    contexts, floor_order, transitions = _build_floor_contexts(doc)
    warnings: List[str] = []

    # 3. Resolve start & goal endpoints and verify exact footprint bounds + continuous clearance
    s_parsed, s_err = _parse_endpoint(start, start_floor, contexts, floor_order, "start")
    g_parsed, g_err = _parse_endpoint(goal, goal_floor, contexts, floor_order, "goal")
    ep_errors = [e for e in (s_err, g_err) if e is not None]
    if ep_errors or s_parsed is None or g_parsed is None:
        return _fail(ep_errors, warnings, map_hash)

    s_floor, s_xy, s_label = s_parsed
    g_floor, g_xy, g_label = g_parsed

    for tag, fid, xy in (("start", s_floor, s_xy), ("goal", g_floor, g_xy)):
        fc = contexts[fid]
        if not _point_inside_footprint_bounds(xy, fc, clearance):
            ep_errors.append(
                f"{tag} point {xy} on floor '{fid}' violates footprint bounds_m with robot_radius_m={clearance}m"
            )
            continue
        hit = _point_first_hazard_hit(xy, fc.hazards, clearance)
        if hit is not None:
            ep_errors.append(
                f"{tag} point {xy} on floor '{fid}' violates clearance ({clearance}m) against {hit.layer} '{hit.hazard_id}'"
            )
    if ep_errors:
        return _fail(ep_errors, warnings, map_hash)

    # Exact identical start == goal fast path (strict equality only; preserves exact coordinates)
    if s_floor == g_floor and s_xy[0] == g_xy[0] and s_xy[1] == g_xy[1]:
        fc = contexts[s_floor]
        rx, ry, rz = s_xy[0], s_xy[1], fc.elevation_z_m
        wp = {
            "seq": 0,
            "floor_id": s_floor,
            "x": rx,
            "y": ry,
            "z_m": rz,
            "kind": "goal",
            "label": s_label,
            "transition_id": None,
            "semantic_zone_id": _semantic_zone_for_point((rx, ry), fc.zones),
        }
        candidate = {
            "schema": "guma_semantic_route/1.1.0",
            "map_id": doc["map_id"],
            "map_sha256": map_hash,
            "safety_scope": SAFETY_SCOPE_LABEL,
            "passed": True,
            "errors": [],
            "warnings": warnings,
            "parameters": {
                "start": s_label if (isinstance(start, str) and start in contexts[s_floor].waypoints) else [s_xy[0], s_xy[1]],
                "goal": g_label if (isinstance(goal, str) and goal in contexts[g_floor].waypoints) else [g_xy[0], g_xy[1]],
                "start_floor": s_floor,
                "goal_floor": g_floor,
                "grid_resolution_m": res,
                "robot_radius_m": clearance,
                "robot_platform": robot_platform,
                "allow_stairs": allow_stairs,
                "smooth": smooth,
            },
            "summary": {
                "total_distance_m": 0.0,
                "walk_distance_m": 0.0,
                "horizontal_distance_m": 0.0,
                "vertical_distance_m": 0.0,
                "transition_cost_m": 0.0,
                "total_cost_m": 0.0,
                "waypoint_count": 1,
                "floors_traversed": [s_floor],
                "transitions_used": [],
                "expanded_nodes": 1,
                "safety_verified": True,
            },
            "waypoints": [wp],
            "segments": [],
        }
        ok, v_errs = verify_route_against_map(doc, candidate)
        if not ok:
            return _fail([f"Post-plan safety verification failed: {e}" for e in v_errs], warnings, map_hash)
        return candidate

    # 4. Enforce upfront grid cell budget across all floors
    floor_dims: Dict[str, Tuple[int, int]] = {}
    total_cells = 0
    for fid in floor_order:
        fc = contexts[fid]
        nx = int(math.floor((fc.x_max - fc.x_min) / res)) + 1
        ny = int(math.floor((fc.y_max - fc.y_min) / res)) + 1
        total_cells += nx * ny
        floor_dims[fid] = (nx, ny)
    if total_cells > MAX_TOTAL_GRID_CELLS:
        return _fail(
            [
                f"Grid cell count ({total_cells}) exceeds safety budget ({MAX_TOTAL_GRID_CELLS}); "
                f"increase grid_resolution_m (currently {res}m)"
            ],
            warnings,
            map_hash,
        )

    # 5. Filter active cross-floor transitions
    NodeKey = Tuple[str, str, Any, int]
    special_coords: Dict[NodeKey, Tuple[float, float]] = {}
    portal_adj: Dict[NodeKey, List[Tuple[NodeKey, Fraction, str, str]]] = {}
    portal_nodes_by_floor: Dict[str, List[Tuple[str, Tuple[float, float]]]] = {fid: [] for fid in floor_order}
    portal_directed_edges: List[Tuple[str, str, Fraction]] = []

    start_key: NodeKey = (s_floor, "S", "START", 0)
    goal_key: NodeKey = (g_floor, "S", "GOAL", 0)
    special_coords[start_key] = s_xy
    special_coords[goal_key] = g_xy

    floor_specials: Dict[str, List[NodeKey]] = {fid: [] for fid in floor_order}
    floor_specials[s_floor].append(start_key)
    floor_specials[g_floor].append(goal_key)

    for tr in transitions:
        tid = tr["id"]
        kind = tr["kind"]
        if kind == "stairs" and (not allow_stairs or robot_platform == "wheeled"):
            continue
        if robot_platform not in tr["allowed_platforms"]:
            continue
        f_from, f_to = tr["from_floor"], tr["to_floor"]
        xy_from = (float(tr["from_xy"][0]), float(tr["from_xy"][1]))
        xy_to = (float(tr["to_xy"][0]), float(tr["to_xy"][1]))

        if not _point_inside_footprint_bounds(xy_from, contexts[f_from], clearance):
            warnings.append(f"Skipped transition '{tid}': from_xy violates footprint bounds ({clearance}m) on floor '{f_from}'")
            continue
        if not _point_inside_footprint_bounds(xy_to, contexts[f_to], clearance):
            warnings.append(f"Skipped transition '{tid}': to_xy violates footprint bounds ({clearance}m) on floor '{f_to}'")
            continue
        if _point_first_hazard_hit(xy_from, contexts[f_from].hazards, clearance) is not None:
            warnings.append(f"Skipped transition '{tid}': from_xy violates clearance ({clearance}m) on floor '{f_from}'")
            continue
        if _point_first_hazard_hit(xy_to, contexts[f_to].hazards, clearance) is not None:
            warnings.append(f"Skipped transition '{tid}': to_xy violates clearance ({clearance}m) on floor '{f_to}'")
            continue

        pid_from = f"P:{tid}:FROM"
        pid_to = f"P:{tid}:TO"
        k_from: NodeKey = (f_from, "S", pid_from, 0)
        k_to: NodeKey = (f_to, "S", pid_to, 0)
        special_coords[k_from] = xy_from
        special_coords[k_to] = xy_to
        floor_specials[f_from].append(k_from)
        floor_specials[f_to].append(k_to)
        portal_nodes_by_floor[f_from].append((pid_from, xy_from))
        portal_nodes_by_floor[f_to].append((pid_to, xy_to))

        cost = Fraction(float(tr["traversal_cost_m"]))
        portal_adj.setdefault(k_from, []).append((k_to, cost, kind, tid))
        portal_directed_edges.append((pid_from, pid_to, cost))
        if tr["bidirectional"]:
            portal_adj.setdefault(k_to, []).append((k_from, cost, kind, tid))
            portal_directed_edges.append((pid_to, pid_from, cost))

    portal_dist_to_goal = _compute_admissible_portal_heuristic(
        floor_order, g_floor, g_xy, portal_nodes_by_floor, portal_directed_edges
    )
    if s_floor != g_floor and not any(pid in portal_dist_to_goal for pid, _ in portal_nodes_by_floor[s_floor]):
        return _fail(
            [
                f"No permitted floor transition path connects floor '{s_floor}' to floor '{g_floor}' "
                f"(platform={robot_platform!r}, allow_stairs={allow_stairs})"
            ],
            warnings,
            map_hash,
        )

    # 6. Precompute footprint-safe grid bitmaps per floor + connect special nodes
    grid_free: Dict[str, Dict[Tuple[int, int], bool]] = {}
    special_to_grid: Dict[NodeKey, List[Tuple[NodeKey, float]]] = {}
    grid_to_special: Dict[NodeKey, List[Tuple[NodeKey, float]]] = {}
    special_to_special: Dict[NodeKey, List[Tuple[NodeKey, float]]] = {}

    def _grid_xy(fid: str, ix: int, iy: int) -> Tuple[float, float]:
        fc = contexts[fid]
        return (fc.x_min + ix * res, fc.y_min + iy * res)

    def _node_xy(key: NodeKey) -> Tuple[float, float]:
        if key[1] == "S":
            return special_coords[key]
        return _grid_xy(key[0], int(key[2]), int(key[3]))

    # Always test direct START <-> GOAL line-of-sight on same floor regardless of portal count
    if s_floor == g_floor:
        if _segment_first_hazard_hit(s_xy, g_xy, contexts[s_floor].hazards, clearance) is None:
            d_sg = math.hypot(g_xy[0] - s_xy[0], g_xy[1] - s_xy[1])
            special_to_special.setdefault(start_key, []).append((goal_key, d_sg))
            special_to_special.setdefault(goal_key, []).append((start_key, d_sg))

    for fid in floor_order:
        fc = contexts[fid]
        nx, ny = floor_dims[fid]
        fmap: Dict[Tuple[int, int], bool] = {}
        r_frac = Fraction(clearance)
        x_lo = Fraction(fc.x_min) + r_frac
        x_hi = Fraction(fc.x_max) - r_frac
        y_lo = Fraction(fc.y_min) + r_frac
        y_hi = Fraction(fc.y_max) - r_frac

        for ix in range(nx):
            gx = fc.x_min + ix * res
            x_ok = x_lo <= Fraction(gx) <= x_hi
            for iy in range(ny):
                gy = fc.y_min + iy * res
                if not x_ok or not (y_lo <= Fraction(gy) <= y_hi):
                    fmap[(ix, iy)] = False
                else:
                    fmap[(ix, iy)] = _point_first_hazard_hit((gx, gy), fc.hazards, clearance) is None
        grid_free[fid] = fmap

        sp_list = floor_specials[fid]
        if len(sp_list) <= MAX_PAIRWISE_LOS_SPECIALS:
            for i in range(len(sp_list)):
                ka = sp_list[i]
                pa = special_coords[ka]
                for j in range(i + 1, len(sp_list)):
                    kb = sp_list[j]
                    if (ka == start_key and kb == goal_key) or (ka == goal_key and kb == start_key):
                        continue
                    pb = special_coords[kb]
                    if _segment_first_hazard_hit(pa, pb, fc.hazards, clearance) is None:
                        d = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
                        special_to_special.setdefault(ka, []).append((kb, d))
                        special_to_special.setdefault(kb, []).append((ka, d))

        for ks in sp_list:
            ps = special_coords[ks]
            cix = int(round((ps[0] - fc.x_min) / res))
            ciy = int(round((ps[1] - fc.y_min) / res))
            connected = 0
            for max_r in (2, 3):
                for dx in range(-max_r, max_r + 1):
                    for dy in range(-max_r, max_r + 1):
                        if max_r == 3 and max(abs(dx), abs(dy)) < 3:
                            continue
                        ix, iy = cix + dx, ciy + dy
                        if not (0 <= ix < nx and 0 <= iy < ny):
                            continue
                        if not fmap[(ix, iy)]:
                            continue
                        pg = _grid_xy(fid, ix, iy)
                        if _segment_first_hazard_hit(ps, pg, fc.hazards, clearance) is None:
                            d = math.hypot(pg[0] - ps[0], pg[1] - ps[1])
                            gk: NodeKey = (fid, "G", ix, iy)
                            special_to_grid.setdefault(ks, []).append((gk, d))
                            grid_to_special.setdefault(gk, []).append((ks, d))
                            connected += 1
                if connected > 0:
                    break

    # 7. Exact Fraction-accumulated multi-floor A* (immune to large-cost binary64 ranking inversion)
    active_portals_with_lb: Dict[str, List[Tuple[Tuple[float, float], Fraction]]] = {
        fid: [
            (pxy, portal_dist_to_goal[pid])
            for pid, pxy in portal_nodes_by_floor[fid]
            if pid in portal_dist_to_goal
        ]
        for fid in floor_order
    }
    _H_SCALE = Fraction(999_999_999_999, 1_000_000_000_000)

    def _heuristic(key: NodeKey) -> Optional[Fraction]:
        fid = key[0]
        x, y = _node_xy(key)
        best: Optional[Fraction] = (
            Fraction(math.hypot(g_xy[0] - x, g_xy[1] - y)) * _H_SCALE if fid == g_floor else None
        )
        for (px, py), p_lb in active_portals_with_lb[fid]:
            cand = Fraction(math.hypot(px - x, py - y)) * _H_SCALE + p_lb
            if best is None or cand < best:
                best = cand
        return best

    def _tie_key(key: NodeKey) -> Tuple[int, int, str, int]:
        fc = contexts[key[0]]
        if key[1] == "S":
            return (fc.floor_idx, 0, str(key[2]), 0)
        return (fc.floor_idx, 1, f"{int(key[2]):06d}", int(key[3]))

    h_start = _heuristic(start_key)
    assert h_start is not None
    g_score: Dict[NodeKey, Fraction] = {start_key: Fraction(0)}
    came_from: Dict[NodeKey, Tuple[NodeKey, str, Optional[str], float]] = {}
    closed: set[NodeKey] = set()
    open_heap: List[Tuple[Fraction, Fraction, Tuple[int, int, str, int], NodeKey]] = [
        (h_start, Fraction(0), _tie_key(start_key), start_key)
    ]

    found = False
    expansions = 0

    while open_heap:
        _, g_curr, _, curr = heapq.heappop(open_heap)
        if curr in closed:
            continue
        if g_curr > g_score[curr]:
            continue
        closed.add(curr)
        expansions += 1
        if curr == goal_key:
            found = True
            break
        if expansions > MAX_ASTAR_EXPANSIONS:
            return _fail(
                [f"A* search exceeded max node expansion budget ({MAX_ASTAR_EXPANSIONS})"],
                warnings,
                map_hash,
            )

        fid = curr[0]
        fc = contexts[fid]
        neighbors: List[Tuple[NodeKey, Fraction, str, Optional[str]]] = []

        if curr[1] == "S":
            for nb, dist in special_to_special.get(curr, ()):
                neighbors.append((nb, Fraction(dist), "walk", None))
            for nb, dist in special_to_grid.get(curr, ()):
                neighbors.append((nb, Fraction(dist), "walk", None))
            for nb, cost_f, mode, tid in portal_adj.get(curr, ()):
                neighbors.append((nb, cost_f, mode, tid))
        else:
            ix, iy = int(curr[2]), int(curr[3])
            nx, ny = floor_dims[fid]
            fmap = grid_free[fid]
            p_curr = _grid_xy(fid, ix, iy)
            for dx, dy in _NEIGHBOR_STEPS:
                nix, niy = ix + dx, iy + dy
                if not (0 <= nix < nx and 0 <= niy < ny):
                    continue
                if not fmap[(nix, niy)]:
                    continue
                if dx != 0 and dy != 0:
                    if not fmap[(ix + dx, iy)] or not fmap[(ix, iy + dy)]:
                        continue
                p_nb = _grid_xy(fid, nix, niy)
                if _segment_first_hazard_hit(p_curr, p_nb, fc.hazards, clearance) is not None:
                    continue
                edge_dist = Fraction(math.hypot(p_nb[0] - p_curr[0], p_nb[1] - p_curr[1]))
                neighbors.append(((fid, "G", nix, niy), edge_dist, "walk", None))
            for nb, dist in grid_to_special.get(curr, ()):
                neighbors.append((nb, Fraction(dist), "walk", None))

        for nb, edge_cost, mode, tid in neighbors:
            if nb in closed:
                continue
            h_nb = _heuristic(nb)
            if h_nb is None:
                continue
            tentative_g = g_curr + edge_cost
            prev_g = g_score.get(nb)
            if prev_g is None or tentative_g < prev_g:
                g_score[nb] = tentative_g
                came_from[nb] = (curr, mode, tid, float(edge_cost))
                heapq.heappush(open_heap, (tentative_g + h_nb, tentative_g, _tie_key(nb), nb))

    if not found:
        return _fail(
            [
                f"No collision-free path found from {s_label!r} ({s_floor}) to {g_label!r} ({g_floor}) "
                f"with clearance={clearance}m, platform={robot_platform!r}, allow_stairs={allow_stairs}"
            ],
            warnings,
            map_hash,
        )

    # 8. Reconstruct multi-floor path
    rev_nodes: List[NodeKey] = [goal_key]
    rev_edges: List[Tuple[str, Optional[str], float]] = []
    cur = goal_key
    while cur != start_key:
        prev, mode, tid, cost = came_from[cur]
        rev_edges.append((mode, tid, cost))
        rev_nodes.append(prev)
        cur = prev
    raw_nodes = list(reversed(rev_nodes))
    raw_edges = list(reversed(rev_edges))

    legs: List[Tuple[str, List[Tuple[float, float]]]] = []
    tr_steps: List[Tuple[str, str, float]] = []

    cur_floor = raw_nodes[0][0]
    cur_pts: List[Tuple[float, float]] = [_node_xy(raw_nodes[0])]
    for idx_e, (mode, tid, cost) in enumerate(raw_edges):
        next_node = raw_nodes[idx_e + 1]
        if mode == "walk":
            cur_pts.append(_node_xy(next_node))
        else:
            legs.append((cur_floor, cur_pts))
            tr_steps.append((mode, str(tid), cost))
            cur_floor = next_node[0]
            cur_pts = [_node_xy(next_node)]
    legs.append((cur_floor, cur_pts))

    final_legs: List[Tuple[str, List[Tuple[float, float]]]] = []
    total_wps = 0
    for fid, pts in legs:
        if smooth:
            pts = _smooth_floor_leg(pts, contexts[fid].hazards, clearance)
        total_wps += len(pts)
        final_legs.append((fid, pts))

    if total_wps > MAX_ROUTE_WAYPOINTS:
        return _fail(
            [f"Planned route waypoint count ({total_wps}) exceeds output safety limit ({MAX_ROUTE_WAYPOINTS})"],
            warnings,
            map_hash,
        )

    # 9. Assemble structured deterministic waypoints & segments (unrounded sums, rounded once)
    waypoints: List[Dict[str, Any]] = []
    segments: List[Dict[str, Any]] = []
    walk_dist = 0.0
    horizontal_dist = 0.0
    vertical_dist = 0.0
    total_dist = 0.0
    transition_cost = 0.0
    floors_traversed: List[str] = []
    transitions_used: List[str] = []

    for leg_idx, (fid, pts) in enumerate(final_legs):
        fc = contexts[fid]
        if not floors_traversed or floors_traversed[-1] != fid:
            floors_traversed.append(fid)
        for p_idx, pt in enumerate(pts):
            seq = len(waypoints)
            is_first_overall = leg_idx == 0 and p_idx == 0
            is_last_overall = leg_idx == len(final_legs) - 1 and p_idx == len(pts) - 1
            is_portal_exit = leg_idx > 0 and p_idx == 0
            is_portal_entry = leg_idx < len(final_legs) - 1 and p_idx == len(pts) - 1

            if is_first_overall:
                kind = "start"
                label = s_label
                tid_wp = None
            elif is_last_overall:
                kind = "goal"
                label = g_label
                tid_wp = None
            elif is_portal_entry:
                kind = "portal_entry"
                tid_wp = tr_steps[leg_idx][1]
                label = tid_wp
            elif is_portal_exit:
                kind = "portal_exit"
                tid_wp = tr_steps[leg_idx - 1][1]
                label = tid_wp
            else:
                kind = "transit"
                label = f"{fid}_W{seq}"
                tid_wp = None

            rx, ry, rz = pt[0], pt[1], fc.elevation_z_m
            waypoints.append(
                {
                    "seq": seq,
                    "floor_id": fid,
                    "x": rx,
                    "y": ry,
                    "z_m": rz,
                    "kind": kind,
                    "label": label,
                    "transition_id": tid_wp,
                    "semantic_zone_id": _semantic_zone_for_point((rx, ry), fc.zones),
                }
            )
            if p_idx > 0:
                prev_wp = waypoints[seq - 1]
                d_leg = math.hypot(rx - prev_wp["x"], ry - prev_wp["y"])
                walk_dist += d_leg
                horizontal_dist += d_leg
                total_dist += d_leg
                segments.append(
                    {
                        "from_seq": seq - 1,
                        "to_seq": seq,
                        "mode": "walk",
                        "floor_id": fid,
                        "transition_id": None,
                        "distance_m": round(d_leg, 4),
                        "cost_m": round(d_leg, 4),
                    }
                )

        if leg_idx < len(tr_steps):
            t_mode, t_id, t_cost = tr_steps[leg_idx]
            transition_cost += t_cost
            transitions_used.append(t_id)
            next_fid, next_pts = final_legs[leg_idx + 1]
            entry_wp = waypoints[-1]
            exit_x, exit_y = next_pts[0][0], next_pts[0][1]
            exit_z = contexts[next_fid].elevation_z_m
            d_xy = math.hypot(exit_x - entry_wp["x"], exit_y - entry_wp["y"])
            dz = abs(exit_z - entry_wp["z_m"])
            d_3d = math.sqrt((exit_x - entry_wp["x"]) ** 2 + (exit_y - entry_wp["y"]) ** 2 + dz ** 2)
            horizontal_dist += d_xy
            vertical_dist += dz
            total_dist += d_3d
            segments.append(
                {
                    "from_seq": len(waypoints) - 1,
                    "to_seq": len(waypoints),
                    "mode": t_mode,
                    "floor_id": f"{fid}->{next_fid}",
                    "transition_id": t_id,
                    "distance_m": round(d_3d, 4),
                    "cost_m": round(t_cost, 4),
                }
            )

    total_cost = walk_dist + transition_cost
    result = {
        "schema": "guma_semantic_route/1.1.0",
        "map_id": doc["map_id"],
        "map_sha256": map_hash,
        "safety_scope": SAFETY_SCOPE_LABEL,
        "passed": True,
        "errors": [],
        "warnings": warnings,
        "parameters": {
            "start": s_label if (isinstance(start, str) and start in contexts[s_floor].waypoints) else [s_xy[0], s_xy[1]],
            "goal": g_label if (isinstance(goal, str) and goal in contexts[g_floor].waypoints) else [g_xy[0], g_xy[1]],
            "start_floor": s_floor,
            "goal_floor": g_floor,
            "grid_resolution_m": res,
            "robot_radius_m": clearance,
            "robot_platform": robot_platform,
            "allow_stairs": allow_stairs,
            "smooth": smooth,
        },
        "summary": {
            "total_distance_m": round(total_dist, 4),
            "walk_distance_m": round(walk_dist, 4),
            "horizontal_distance_m": round(horizontal_dist, 4),
            "vertical_distance_m": round(vertical_dist, 4),
            "transition_cost_m": round(transition_cost, 4),
            "total_cost_m": round(total_cost, 4),
            "waypoint_count": len(waypoints),
            "floors_traversed": floors_traversed,
            "transitions_used": transitions_used,
            "expanded_nodes": expansions,
            "safety_verified": True,
        },
        "waypoints": waypoints,
        "segments": segments,
    }

    # 10. Independent post-plan trajectory safety audit on exact emitted JSON coordinates
    ok, safety_errors = verify_route_against_map(doc, result)
    if not ok:
        return _fail([f"Post-plan safety verification failed: {e}" for e in safety_errors], warnings, map_hash)

    return result

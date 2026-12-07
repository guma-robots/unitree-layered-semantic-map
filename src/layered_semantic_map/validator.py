"""Fail-closed validator for the Open 9-Layer Semantic Map Specification (v1.0)."""

from __future__ import annotations

import math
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


def _as_finite_float(val: Any) -> Optional[float]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    f = float(val)
    return f if math.isfinite(f) else None


def _parse_xy(pt: Any) -> Optional[Tuple[float, float]]:
    if not isinstance(pt, (list, tuple)) or len(pt) < 2:
        return None
    x = _as_finite_float(pt[0])
    y = _as_finite_float(pt[1])
    if x is None or y is None:
        return None
    return (x, y)


def polygon_area(polygon: Sequence[Sequence[float]]) -> float:
    """Signed shoelace area in square meters (0.0 for degenerate polygons)."""
    if len(polygon) < 3:
        return 0.0
    acc = 0.0
    n = len(polygon)
    for i in range(n):
        x1, y1 = float(polygon[i][0]), float(polygon[i][1])
        x2, y2 = float(polygon[(i + 1) % n][0]), float(polygon[(i + 1) % n][1])
        acc += x1 * y2 - x2 * y1
    return abs(acc) * 0.5


def point_in_polygon(x: float, y: float, polygon: Sequence[Sequence[float]]) -> bool:
    """Standard ray-casting point-in-polygon test in 2D ENU coordinates (meters)."""
    if len(polygon) < 3:
        return False
    inside = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = float(polygon[i][0]), float(polygon[i][1])
        xj, yj = float(polygon[j][0]), float(polygon[j][1])
        intersects = ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi)
        if intersects:
            inside = not inside
        j = i
    return inside


def _segments_intersect(a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float], d: Tuple[float, float]) -> bool:
    def orient(p: Tuple[float, float], q: Tuple[float, float], r: Tuple[float, float]) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on_seg(p: Tuple[float, float], q: Tuple[float, float], r: Tuple[float, float]) -> bool:
        return (
            min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
            and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9
        )

    o1, o2 = orient(a, b, c), orient(a, b, d)
    o3, o4 = orient(c, d, a), orient(c, d, b)
    if (o1 > 0 and o2 < 0 or o1 < 0 and o2 > 0) and (o3 > 0 and o4 < 0 or o3 < 0 and o4 > 0):
        return True
    if abs(o1) <= 1e-9 and on_seg(a, c, b):
        return True
    if abs(o2) <= 1e-9 and on_seg(a, d, b):
        return True
    if abs(o3) <= 1e-9 and on_seg(c, a, d):
        return True
    if abs(o4) <= 1e-9 and on_seg(c, b, d):
        return True
    return False


def _segment_intersects_polygon(a: Tuple[float, float], b: Tuple[float, float], poly: Sequence[Tuple[float, float]]) -> bool:
    if point_in_polygon(a[0], a[1], poly) or point_in_polygon(b[0], b[1], poly):
        return True
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    if point_in_polygon(mid[0], mid[1], poly):
        return True
    n = len(poly)
    for i in range(n):
        if _segments_intersect(a, b, poly[i], poly[(i + 1) % n]):
            return True
    return False


def validate_layered_map(doc: Dict[str, Any]) -> Dict[str, Any]:
    """Validate all 9 semantic layers, finite geometry, non-zero-area fences, waypoints, and road edges."""
    errors: List[str] = []
    warnings: List[str] = []

    if not isinstance(doc, dict):
        return {"schema": "guma_layered_map_audit/1.0.0", "map_id": None, "passed": False, "errors": ["Root document must be a JSON object"], "warnings": [], "summary": {}}

    if doc.get("schema_version") != "guma_layered_semantic_map/1.0":
        errors.append(f"Unsupported schema_version: {doc.get('schema_version')!r}")

    map_id = doc.get("map_id")
    if not isinstance(map_id, str) or not map_id.strip():
        errors.append("Missing or empty string 'map_id'")

    if doc.get("coordinate_frame") != "ENU_RIGHT_HANDED_METERS":
        errors.append(f"Unsupported coordinate_frame: {doc.get('coordinate_frame')!r}")

    bounds = doc.get("bounds_m")
    x_min = x_max = y_min = y_max = 0.0
    if not isinstance(bounds, dict):
        errors.append("Missing or invalid bounds_m object")
    else:
        bx0 = _as_finite_float(bounds.get("x_min"))
        bx1 = _as_finite_float(bounds.get("x_max"))
        by0 = _as_finite_float(bounds.get("y_min"))
        by1 = _as_finite_float(bounds.get("y_max"))
        if None in (bx0, bx1, by0, by1):
            errors.append("bounds_m fields (x_min, x_max, y_min, y_max) must be finite numbers")
        else:
            x_min, x_max, y_min, y_max = bx0, bx1, by0, by1  # type: ignore[assignment]
            if x_min >= x_max or y_min >= y_max:
                errors.append(f"Invalid bounds_m ordering: {bounds}")

    layers = doc.get("layers")
    if not isinstance(layers, dict):
        errors.append("Top-level 'layers' must be an object containing L1..L9")
        return {"schema": "guma_layered_map_audit/1.0.0", "map_id": map_id, "passed": False, "errors": errors, "warnings": warnings, "summary": {}}

    for lname in REQUIRED_LAYERS:
        if lname not in layers:
            errors.append(f"Missing required semantic layer: {lname}")
        elif not isinstance(layers[lname], dict):
            errors.append(f"Layer '{lname}' must be a JSON object, got {type(layers[lname]).__name__}")

    if errors:
        return {"schema": "guma_layered_map_audit/1.0.0", "map_id": map_id, "passed": False, "errors": errors, "warnings": warnings, "summary": {}}

    # Validate L1 pointcloud points
    pts_raw = layers["L1_pointcloud_2d"].get("points")
    if not isinstance(pts_raw, list) or len(pts_raw) == 0:
        errors.append("L1_pointcloud_2d.points must be a non-empty list of finite [x, y] pairs")
        pts_count = 0
    else:
        pts_count = len(pts_raw)
        for idx, pt in enumerate(pts_raw):
            if _parse_xy(pt) is None:
                errors.append(f"L1_pointcloud_2d.points[{idx}] has invalid or non-finite coordinates")
                break

    # Validate L2 elevation grid & L3 floorplan alignment scalar fields
    l2_res = _as_finite_float(layers["L2_elevation_grid"].get("resolution_m"))
    if l2_res is None or l2_res <= 0.0 or _as_finite_float(layers["L2_elevation_grid"].get("flat_floor_z_m")) is None:
        errors.append("L2_elevation_grid must specify finite positive resolution_m and finite flat_floor_z_m")
    l3_scale = _as_finite_float(layers["L3_floorplan_alignment"].get("scale_m_per_px"))
    l3_yaw = _as_finite_float(layers["L3_floorplan_alignment"].get("yaw_rad"))
    if _parse_xy(layers["L3_floorplan_alignment"].get("origin_xy_m")) is None or l3_scale is None or l3_scale <= 0.0 or l3_yaw is None:
        errors.append("L3_floorplan_alignment must specify finite origin_xy_m [x, y], finite yaw_rad, and positive finite scale_m_per_px")

    # Validate L4 static obstacles (list of polygon objects with finite vertices)
    obstacles_raw = layers["L4_static_obstacles"].get("obstacles")
    if not isinstance(obstacles_raw, list):
        errors.append("L4_static_obstacles.obstacles must be a list")
    else:
        for o_idx, ob in enumerate(obstacles_raw):
            if not isinstance(ob, dict):
                errors.append(f"L4_static_obstacles.obstacles[{o_idx}] must be an object")
                continue
            poly_raw = ob.get("polygon")
            if not isinstance(poly_raw, list) or len(poly_raw) < 3 or any(_parse_xy(v) is None for v in poly_raw):
                errors.append(f"L4_static_obstacles.obstacles[{o_idx}] must have >= 3 finite polygon vertices")

    # Validate L6 semantic zones (list of polygon objects with finite vertices)
    zones_raw = layers["L6_semantic_zones"].get("zones")
    if not isinstance(zones_raw, list):
        errors.append("L6_semantic_zones.zones must be a list")
    else:
        for z_idx, zone in enumerate(zones_raw):
            if not isinstance(zone, dict):
                errors.append(f"L6_semantic_zones.zones[{z_idx}] must be an object")
                continue
            poly_raw = zone.get("polygon")
            if not isinstance(poly_raw, list) or len(poly_raw) < 3 or any(_parse_xy(v) is None for v in poly_raw):
                errors.append(f"L6_semantic_zones.zones[{z_idx}] must have >= 3 finite polygon vertices")

    # Validate L9 task annotations (list of objects)
    annotations_raw = layers["L9_task_annotations"].get("annotations")
    if not isinstance(annotations_raw, list):
        errors.append("L9_task_annotations.annotations must be a list")
    else:
        for a_idx, ann in enumerate(annotations_raw):
            if not isinstance(ann, dict):
                errors.append(f"L9_task_annotations.annotations[{a_idx}] must be an object")

    # Validate L5 electronic fences (finite vertices + non-zero polygon area)
    fences_raw = layers["L5_electronic_fences"].get("fences")
    fence_polys: List[Tuple[str, List[Tuple[float, float]]]] = []
    if not isinstance(fences_raw, list):
        errors.append("L5_electronic_fences.fences must be a list")
    else:
        for f_idx, fence in enumerate(fences_raw):
            if not isinstance(fence, dict):
                errors.append(f"L5_electronic_fences.fences[{f_idx}] must be an object")
                continue
            fid = str(fence.get("id", f"fence_{f_idx}"))
            poly_raw = fence.get("polygon", [])
            if not isinstance(poly_raw, list) or len(poly_raw) < 3:
                errors.append(f"L5_electronic_fences '{fid}' must have >= 3 polygon vertices")
                continue
            parsed_poly: List[Tuple[float, float]] = []
            bad_v = False
            for v in poly_raw:
                pv = _parse_xy(v)
                if pv is None:
                    bad_v = True
                    break
                parsed_poly.append(pv)
            if bad_v:
                errors.append(f"L5_electronic_fences '{fid}' contains non-finite vertex coordinates")
            elif polygon_area(parsed_poly) <= 1e-6:
                errors.append(f"L5_electronic_fences '{fid}' has zero/degenerate polygon area")
            else:
                fence_polys.append((fid, parsed_poly))

    # Validate L7 road graph nodes & edges (and check edges do not cross L5 keep-out fences)
    road_graph = layers["L7_road_graph"]
    nodes_raw = road_graph.get("nodes")
    edges_raw = road_graph.get("edges")
    node_coords: Dict[str, Tuple[float, float]] = {}
    if not isinstance(nodes_raw, list) or not isinstance(edges_raw, list):
        errors.append("L7_road_graph must contain list fields 'nodes' and 'edges'")
    else:
        for n_idx, n in enumerate(nodes_raw):
            if not isinstance(n, dict) or not isinstance(n.get("id"), str) or not n["id"].strip():
                errors.append(f"L7_road_graph.nodes[{n_idx}] missing valid string 'id'")
                continue
            nx, ny = _as_finite_float(n.get("x")), _as_finite_float(n.get("y"))
            if nx is None or ny is None:
                errors.append(f"L7_road_graph node '{n['id']}' has non-finite coordinates")
                continue
            if n["id"] in node_coords:
                errors.append(f"Duplicate L7_road_graph node id: {n['id']!r}")
                continue
            node_coords[n["id"]] = (nx, ny)

        for e_idx, edge in enumerate(edges_raw):
            if not isinstance(edge, dict):
                errors.append(f"L7_road_graph.edges[{e_idx}] must be an object")
                continue
            u, v = str(edge.get("from", "")), str(edge.get("to", ""))
            if u not in node_coords or v not in node_coords:
                errors.append(f"L7_road_graph edge[{e_idx}] references unknown node ({u!r} -> {v!r})")
                continue
            for fid, poly in fence_polys:
                if _segment_intersects_polygon(node_coords[u], node_coords[v], poly):
                    errors.append(f"Safety conflict: L7 road edge ({u} -> {v}) intersects L5 electronic fence '{fid}'")

    # Validate L8 waypoints (finite, inside bounds, outside keep-out fences)
    waypoints_raw = layers["L8_waypoints_docking"].get("waypoints")
    wp_count = 0
    if not isinstance(waypoints_raw, list):
        errors.append("L8_waypoints_docking.waypoints must be a list")
    else:
        wp_count = len(waypoints_raw)
        for wp in waypoints_raw:
            if not isinstance(wp, dict):
                errors.append("L8 waypoint entry must be an object")
                continue
            wid = str(wp.get("id", "unknown"))
            wx, wy = _as_finite_float(wp.get("x")), _as_finite_float(wp.get("y"))
            if wx is None or wy is None:
                errors.append(f"L8 waypoint '{wid}' has non-finite coordinates")
                continue
            if not (x_min <= wx <= x_max and y_min <= wy <= y_max):
                errors.append(f"L8 waypoint '{wid}' ({wx}, {wy}) lies outside map bounds_m")
            for fid, poly in fence_polys:
                if point_in_polygon(wx, wy, poly):
                    errors.append(f"Safety conflict: L8 waypoint '{wid}' ({wx}, {wy}) falls inside L5 electronic fence '{fid}'")

    return {
        "schema": "guma_layered_map_audit/1.0.0",
        "map_id": map_id,
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "summary": {
            "layers_present": len(REQUIRED_LAYERS),
            "pointcloud_points": pts_count,
            "electronic_fences": len(fence_polys),
            "semantic_zones": len(layers["L6_semantic_zones"].get("zones", [])) if isinstance(layers["L6_semantic_zones"].get("zones"), list) else 0,
            "road_nodes": len(node_coords),
            "road_edges": len(edges_raw) if isinstance(edges_raw, list) else 0,
            "waypoints": wp_count,
            "annotations": len(layers["L9_task_annotations"].get("annotations", [])) if isinstance(layers["L9_task_annotations"].get("annotations"), list) else 0,
        },
    }

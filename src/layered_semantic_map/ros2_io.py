"""Zero-dependency ROS 2 map_server (.pgm/.yaml), ASCII .pcd importer, and Nav2 KeepoutFilter + FollowWaypoints exporter."""

from __future__ import annotations

import math
import os
import re
import shutil
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .planner import verify_route_against_map
from .validator import (
    _MAX_L1_POINTS,
    _MAX_OBSTACLES_PER_FLOOR,
    normalize_map_floors,
    point_in_or_near_polygon,
    segment_intersects_or_near_polygon,
    validate_layered_map,
)

MAX_YAML_BYTES = 1 * 1024 * 1024
MAX_PGM_BYTES = 64 * 1024 * 1024
MAX_PCD_BYTES = 64 * 1024 * 1024
MAX_MASK_PIXELS = 4_000_000
SUPPORTED_ROS2_MAP_MODES = ("trinary", "scale")


class ROS2IOError(ValueError):
    """Raised when a ROS 2 .yaml/.pgm/.pcd input or Nav2 export fails validation."""


def _read_bounded_bytes(path: Path, max_bytes: int, label: str) -> bytes:
    p = Path(path)
    if not p.is_file():
        raise ROS2IOError(f"{label} not found: {p}")
    with p.open("rb") as fh:
        data = fh.read(max_bytes + 1)
    if len(data) > max_bytes:
        raise ROS2IOError(f"{label} exceeds {max_bytes} byte limit")
    return data


def _stage_and_commit_bytes(items: Sequence[Tuple[Path, bytes]]) -> None:
    """Stage all temp files and non-destructive backups first, then atomically replace with full BaseException rollback."""
    staged: List[Tuple[str, Path, Optional[str]]] = []
    committed: List[Tuple[Path, Optional[str]]] = []
    try:
        for dest, payload in items:
            dest_r = dest.resolve()
            dest_r.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp_name = tempfile.mkstemp(prefix=".guma_ros2_", suffix=".tmp", dir=str(dest_r.parent))
            backup_path: Optional[str] = None
            staged.append((tmp_name, dest_r, None))
            with os.fdopen(fd, "wb") as fh:
                fh.write(payload)
            if dest_r.exists():
                b_fd, b_name = tempfile.mkstemp(prefix=".guma_ros2_bak_", suffix=".bak", dir=str(dest_r.parent))
                os.close(b_fd)
                backup_path = b_name
                staged[-1] = (tmp_name, dest_r, backup_path)
                shutil.copy2(dest_r, backup_path)
        for tmp_name, dest_r, backup_path in staged:
            os.replace(tmp_name, dest_r)
            committed.append((dest_r, backup_path))
        for _, backup_path in committed:
            if backup_path is not None and os.path.exists(backup_path):
                try:
                    os.unlink(backup_path)
                except OSError:
                    pass
    except BaseException:
        preserve_backups: set[str] = set()
        for dest_r, backup_path in reversed(committed):
            try:
                if backup_path is not None and os.path.exists(backup_path):
                    os.replace(backup_path, dest_r)
                elif dest_r.exists():
                    os.unlink(dest_r)
            except OSError:
                if backup_path is not None:
                    preserve_backups.add(backup_path)
        for tmp_name, _, backup_path in staged:
            for p in (tmp_name, backup_path):
                if p is not None and p not in preserve_backups and os.path.exists(p):
                    try:
                        os.unlink(p)
                    except OSError:
                        pass
        raise


def _sanitize_ascii_comment(text: str, max_len: int = 80) -> str:
    cleaned = "".join(ch if 32 <= ord(ch) <= 126 else "_" for ch in str(text))
    return cleaned[:max_len]


def _parse_scalar_yaml(val_raw: str) -> Any:
    s = val_raw.strip()
    if not s:
        return ""
    if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
        return s[1:-1]
    if s.startswith("[") and s.endswith("]"):
        inner = s[1:-1].strip()
        if not inner:
            return []
        return [_parse_scalar_yaml(part) for part in inner.split(",")]
    low = s.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if low in ("null", "~"):
        return None
    try:
        if re.fullmatch(r"[+-]?\d+", s):
            return int(s)
        f = float(s)
        if math.isfinite(f):
            return f
    except ValueError:
        pass
    return s


def _strip_yaml_comment(raw_line: str) -> str:
    in_sq = False
    in_dq = False
    clean_chars: List[str] = []
    for ch in raw_line:
        if ch == "'" and not in_dq:
            in_sq = not in_sq
        elif ch == '"' and not in_sq:
            in_dq = not in_dq
        elif ch == "#" and not in_sq and not in_dq:
            break
        clean_chars.append(ch)
    return "".join(clean_chars)


def parse_ros2_map_yaml(yaml_path: Path) -> Dict[str, Any]:
    """Parse a standard ROS 2 map_server .yaml metadata file (inline & block sequences) without external dependencies."""
    raw_bytes = _read_bounded_bytes(Path(yaml_path), MAX_YAML_BYTES, "ROS 2 map YAML")
    try:
        text = raw_bytes.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ROS2IOError(f"ROS 2 map YAML is not valid UTF-8: {exc}") from exc

    meta: Dict[str, Any] = {}
    active_list_key: Optional[str] = None
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        stripped_comment = _strip_yaml_comment(raw_line)
        line = stripped_comment.strip()
        if not line:
            continue
        if line.startswith("- ") or line == "-":
            if active_list_key is None:
                raise ROS2IOError(f"Unexpected YAML sequence item on line {line_no}")
            meta[active_list_key].append(_parse_scalar_yaml(line[1:].strip()))
            continue
        active_list_key = None
        if ":" not in line:
            raise ROS2IOError(f"Malformed YAML line {line_no}: expected 'key: value'")
        key_raw, val_raw = line.split(":", 1)
        key = key_raw.strip()
        val_s = val_raw.strip()
        if val_s == "":
            meta[key] = []
            active_list_key = key
        else:
            meta[key] = _parse_scalar_yaml(val_s)

    for req in ("image", "resolution", "origin"):
        if req not in meta:
            raise ROS2IOError(f"ROS 2 map YAML missing required field '{req}'")
    if not isinstance(meta["image"], str) or not meta["image"].strip():
        raise ROS2IOError("ROS 2 map YAML 'image' must be a non-empty path string")
    res = meta["resolution"]
    if isinstance(res, bool) or not isinstance(res, (int, float)) or not math.isfinite(float(res)) or float(res) <= 0.0:
        raise ROS2IOError(f"ROS 2 map YAML 'resolution' must be a positive finite number (got {res!r})")
    origin = meta["origin"]
    if (
        not isinstance(origin, list)
        or len(origin) != 3
        or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in origin)
    ):
        raise ROS2IOError(f"ROS 2 map YAML 'origin' must be a 3-element finite list [x, y, yaw] (got {origin!r})")

    negate_raw = meta.get("negate", 0)
    if isinstance(negate_raw, bool):
        negate = 1 if negate_raw else 0
    elif isinstance(negate_raw, int) and negate_raw in (0, 1):
        negate = negate_raw
    else:
        raise ROS2IOError(f"ROS 2 map YAML 'negate' must be 0 or 1 (got {negate_raw!r})")

    occ_raw = meta.get("occupied_thresh", 0.65)
    free_raw = meta.get("free_thresh", 0.196)
    if isinstance(occ_raw, bool) or not isinstance(occ_raw, (int, float)) or isinstance(free_raw, bool) or not isinstance(free_raw, (int, float)):
        raise ROS2IOError("ROS 2 map YAML occupied_thresh/free_thresh must be finite numbers")
    occ_t, free_t = float(occ_raw), float(free_raw)
    if not (math.isfinite(occ_t) and math.isfinite(free_t) and 0.0 <= free_t <= occ_t <= 1.0):
        raise ROS2IOError(f"Invalid occupied_thresh ({occ_t}) / free_thresh ({free_t})")

    mode = str(meta.get("mode", "trinary")).strip().lower()
    if mode not in SUPPORTED_ROS2_MAP_MODES:
        raise ROS2IOError(f"Unsupported ROS 2 map mode {mode!r} (supported: {SUPPORTED_ROS2_MAP_MODES})")

    return {
        "image": meta["image"].strip(),
        "resolution": float(res),
        "origin": [float(origin[0]), float(origin[1]), float(origin[2])],
        "negate": negate,
        "occupied_thresh": occ_t,
        "free_thresh": free_t,
        "mode": mode,
    }


def resolve_ros2_image_path(yaml_path: Path, image_ref: str, *, allow_external_image: bool = False) -> Path:
    """Resolve a ROS 2 map YAML image reference safely within the YAML directory unless external images are opted in."""
    yp = Path(yaml_path).resolve()
    base_dir = yp.parent
    ref = Path(image_ref)
    if ref.is_absolute():
        if not allow_external_image:
            raise ROS2IOError(f"Refusing absolute image path outside map directory: {image_ref!r}")
        resolved = ref.resolve()
    else:
        resolved = (base_dir / ref).resolve()
        if not allow_external_image:
            try:
                resolved.relative_to(base_dir)
            except ValueError as exc:
                raise ROS2IOError(
                    f"Refusing map image path escaping YAML directory: {image_ref!r}"
                ) from exc
    if not resolved.is_file():
        raise ROS2IOError(f"Referenced PGM image not found: {resolved}")
    return resolved


def read_pgm_bytes(data: bytes) -> Tuple[int, int, int, List[int]]:
    """Decode binary P5 or ASCII P2 PGM image bytes into (width, height, maxval, pixels_row_major)."""
    if len(data) > MAX_PGM_BYTES:
        raise ROS2IOError(f"PGM image exceeds {MAX_PGM_BYTES} byte limit")

    n = len(data)
    pos = 0

    def _read_token() -> bytes:
        nonlocal pos
        while pos < n:
            b = data[pos]
            if b in (9, 10, 13, 32):
                pos += 1
            elif b == 35:  # '#' comment
                while pos < n and data[pos] != 10:
                    pos += 1
            else:
                break
        if pos >= n:
            raise ROS2IOError("Unexpected end of PGM header")
        start = pos
        while pos < n and data[pos] not in (9, 10, 13, 32, 35):
            pos += 1
        return data[start:pos]

    magic = _read_token()
    if magic not in (b"P5", b"P2"):
        raise ROS2IOError(f"Unsupported PGM format {magic!r} (expected binary 'P5' or ASCII 'P2')")
    try:
        width = int(_read_token())
        height = int(_read_token())
        maxval = int(_read_token())
    except ValueError as exc:
        raise ROS2IOError(f"Invalid PGM header dimensions: {exc}") from exc

    if width <= 0 or height <= 0 or width * height > MAX_MASK_PIXELS:
        raise ROS2IOError(f"PGM dimensions ({width}x{height}) out of supported range (max {MAX_MASK_PIXELS} pixels)")
    if not (1 <= maxval <= 65535):
        raise ROS2IOError(f"PGM maxval ({maxval}) out of range 1..65535")

    total_px = width * height
    if magic == b"P5":
        if pos >= n or data[pos] not in (9, 10, 13, 32):
            raise ROS2IOError("Missing whitespace separator after PGM P5 maxval")
        pos += 1
        if maxval < 256:
            if n - pos < total_px:
                raise ROS2IOError(f"Truncated PGM P5 payload: expected {total_px} bytes, got {n - pos}")
            pixels = list(data[pos : pos + total_px])
        else:
            if n - pos < total_px * 2:
                raise ROS2IOError(f"Truncated 16-bit PGM P5 payload: expected {total_px * 2} bytes, got {n - pos}")
            raw = data[pos : pos + total_px * 2]
            pixels = [(raw[2 * i] << 8) | raw[2 * i + 1] for i in range(total_px)]
        if max(pixels) > maxval:
            raise ROS2IOError(f"PGM P5 pixel value {max(pixels)} exceeds maxval {maxval}")
    else:
        tokens = []
        while len(tokens) < total_px:
            try:
                tok = _read_token()
                v = int(tok)
            except (ROS2IOError, ValueError) as exc:
                raise ROS2IOError(f"Invalid or truncated PGM P2 pixel data: {exc}") from exc
            if not (0 <= v <= maxval):
                raise ROS2IOError(f"PGM P2 pixel value {v} exceeds maxval {maxval}")
            tokens.append(v)
        pixels = tokens

    return width, height, maxval, pixels


def _merge_occupied_grid_to_obstacles(
    occ_cells: set[Tuple[int, int]],
    *,
    x0_origin: float,
    y0_origin: float,
    cell_size: float,
    yaw: float = 0.0,
    max_obstacles: int = _MAX_OBSTACLES_PER_FLOOR,
) -> List[Dict[str, Any]]:
    """
    Merge occupied 2D grid cells (col, iy) into maximal axis-aligned rectangles (rotated into world ENU if yaw != 0)
    so imported walls/pillars become real L4_static_obstacles polygons enforced by the A* planner.
    """
    if not occ_cells:
        return []

    # Build horizontal runs per row iy, then merge identical (c0, c1) spans vertically across consecutive iy
    rows_map: Dict[int, List[int]] = {}
    for c, iy in occ_cells:
        rows_map.setdefault(iy, []).append(c)

    rects: List[Tuple[int, int, int, int]] = []  # (c0, c1_excl, iy0, iy1_excl)
    active: Dict[Tuple[int, int], int] = {}  # (c0, c1_excl) -> start_iy
    sorted_ys = sorted(rows_map.keys())
    prev_y: Optional[int] = None

    for iy in sorted_ys:
        if prev_y is not None and iy != prev_y + 1:
            for (c0, c1), sy in active.items():
                rects.append((c0, c1, sy, prev_y + 1))
            active.clear()
        cols = sorted(rows_map[iy])
        runs: List[Tuple[int, int]] = []
        r0 = cols[0]
        r1 = cols[0] + 1
        for c in cols[1:]:
            if c == r1:
                r1 = c + 1
            else:
                runs.append((r0, r1))
                r0 = c
                r1 = c + 1
        runs.append((r0, r1))
        run_set = set(runs)
        for span in list(active.keys()):
            if span not in run_set:
                rects.append((span[0], span[1], active.pop(span), iy))
        for span in runs:
            if span not in active:
                active[span] = iy
        prev_y = iy
    if prev_y is not None:
        for (c0, c1), sy in active.items():
            rects.append((c0, c1, sy, prev_y + 1))

    # If rectangle count exceeds per-floor obstacle limit, coarsen cells by 2x and retry until <= max_obstacles
    if len(rects) > max_obstacles:
        coarse = {(c // 2, iy // 2) for c, iy in occ_cells}
        return _merge_occupied_grid_to_obstacles(
            coarse,
            x0_origin=x0_origin,
            y0_origin=y0_origin,
            cell_size=cell_size * 2.0,
            yaw=yaw,
            max_obstacles=max_obstacles,
        )

    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    def _to_world(lx: float, ly: float) -> List[float]:
        wx = x0_origin + lx * cos_y - ly * sin_y
        wy = y0_origin + lx * sin_y + ly * cos_y
        return [round(wx, 4), round(wy, 4)]

    obstacles: List[Dict[str, Any]] = []
    for idx, (c0, c1, iy0, iy1) in enumerate(rects, start=1):
        lx0, lx1 = c0 * cell_size, c1 * cell_size
        ly0, ly1 = iy0 * cell_size, iy1 * cell_size
        poly = [
            _to_world(lx0, ly0),
            _to_world(lx1, ly0),
            _to_world(lx1, ly1),
            _to_world(lx0, ly1),
        ]
        obstacles.append({"id": f"IMP_WALL_{idx}", "polygon": poly})
    return obstacles


def load_ros2_map_yaml_pgm(
    yaml_path: Path,
    *,
    max_points: int = 12_000,
    map_id: Optional[str] = None,
    allow_external_image: bool = False,
) -> Dict[str, Any]:
    """Import a ROS 2 map_server .yaml + .pgm occupancy grid into a validated 9-layer semantic map (with L4 obstacle walls)."""
    if not (1 <= max_points <= _MAX_L1_POINTS):
        raise ROS2IOError(f"max_points must be in [1, {_MAX_L1_POINTS}]")
    yp = Path(yaml_path).resolve()
    meta = parse_ros2_map_yaml(yp)
    pgm_path = resolve_ros2_image_path(yp, meta["image"], allow_external_image=allow_external_image)
    pgm_bytes = _read_bounded_bytes(pgm_path, MAX_PGM_BYTES, "PGM image")
    width, height, maxval, pixels = read_pgm_bytes(pgm_bytes)

    res = meta["resolution"]
    ox, oy, yaw = meta["origin"]
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    negate = meta["negate"]
    occ_thresh = meta["occupied_thresh"]

    occ_coords: List[Tuple[float, float]] = []
    occ_cells: set[Tuple[int, int]] = set()
    for row in range(height):
        iy = height - 1 - row
        ly = (iy + 0.5) * res
        row_off = row * width
        for col in range(width):
            px = pixels[row_off + col]
            occ = (px / maxval) if negate == 1 else ((maxval - px) / maxval)
            if occ >= occ_thresh:
                occ_cells.add((col, iy))
                lx = (col + 0.5) * res
                wx = ox + lx * cos_y - ly * sin_y
                wy = oy + lx * sin_y + ly * cos_y
                occ_coords.append((round(wx, 4), round(wy, 4)))

    corners_local = [(0.0, 0.0), (width * res, 0.0), (0.0, height * res), (width * res, height * res)]
    corners_world = [(ox + lx * cos_y - ly * sin_y, oy + lx * sin_y + ly * cos_y) for lx, ly in corners_local]
    x_min = round(min(c[0] for c in corners_world), 4)
    x_max = round(max(c[0] for c in corners_world), 4)
    y_min = round(min(c[1] for c in corners_world), 4)
    y_max = round(max(c[1] for c in corners_world), 4)

    if not occ_coords:
        sampled_points = [[round((x_min + x_max) / 2.0, 4), round((y_min + y_max) / 2.0, 4)]]
    elif len(occ_coords) > max_points:
        step = len(occ_coords) / float(max_points)
        sampled_points = [[occ_coords[int(i * step)][0], occ_coords[int(i * step)][1]] for i in range(max_points)]
    else:
        sampled_points = [[pt[0], pt[1]] for pt in occ_coords]

    obstacles = _merge_occupied_grid_to_obstacles(
        occ_cells, x0_origin=ox, y0_origin=oy, cell_size=res, yaw=yaw
    )
    # Seal the 4 exterior AABB corner triangles whenever the ROS 2 raster is non-axis-aligned
    # so the planner cannot route through unmapped space outside the rotated raster!
    if abs(sin_y) > 1e-6 and abs(cos_y) > 1e-6:
        # World corners in CCW order around the rotated raster: p00, pW0, pWH, p0H
        p00 = (ox, oy)
        pW0 = (ox + width * res * cos_y, oy + width * res * sin_y)
        pWH = (ox + width * res * cos_y - height * res * sin_y, oy + width * res * sin_y + height * res * cos_y)
        p0H = (ox - height * res * sin_y, oy + height * res * cos_y)
        r_pts = [p00, pW0, pWH, p0H]
        aabb_corners = [(x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max)]
        # Each AABB corner sits strictly outside the rotated rectangle between two adjacent raster vertices
        # Identify the two raster vertices lying on the two AABB edges incident to each AABB corner
        for ext_idx, (ax, ay) in enumerate(aabb_corners, start=1):
            v_on_x = min(r_pts, key=lambda p: abs(p[0] - ax))
            v_on_y = min(r_pts, key=lambda p: abs(p[1] - ay))
            if v_on_x != v_on_y:
                tri = [[round(ax, 4), round(ay, 4)], [round(v_on_x[0], 4), round(v_on_x[1], 4)], [round(v_on_y[0], 4), round(v_on_y[1], 4)]]
                area2 = abs((tri[1][0] - tri[0][0]) * (tri[2][1] - tri[0][1]) - (tri[2][0] - tri[0][0]) * (tri[1][1] - tri[0][1]))
                if area2 > 2e-6:
                    obstacles.append({"id": f"IMP_ROTATED_EXTERIOR_{ext_idx}", "polygon": tri})

    mid = map_id or re.sub(r"[^A-Za-z0-9_.-]+", "_", yp.stem).strip("_") or "ros2_imported_map"
    doc: Dict[str, Any] = {
        "schema_version": "guma_layered_semantic_map/1.0",
        "map_id": mid,
        "coordinate_frame": "ENU_RIGHT_HANDED_METERS",
        "bounds_m": {"x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max},
        "layers": {
            "L1_pointcloud_2d": {"resolution_m": res, "points": sampled_points},
            "L2_elevation_grid": {"resolution_m": max(res, 0.1), "flat_floor_z_m": 0.0},
            "L3_floorplan_alignment": {
                "origin_xy_m": [round(ox, 4), round(oy, 4)],
                "yaw_rad": round(yaw, 6),
                "scale_m_per_px": res,
            },
            "L4_static_obstacles": {"obstacles": obstacles},
            "L5_electronic_fences": {"fences": []},
            "L6_semantic_zones": {"zones": []},
            "L7_road_graph": {"nodes": [], "edges": []},
            "L8_waypoints_docking": {"waypoints": []},
            "L9_task_annotations": {"annotations": []},
        },
    }
    audit = validate_layered_map(doc)
    if not audit["passed"]:
        raise ROS2IOError(f"Imported ROS 2 map failed validation: {audit['errors']}")
    return doc


def load_pcd_ascii(
    pcd_path: Path,
    *,
    z_min: float = 0.15,
    z_max: float = 1.80,
    voxel_m: float = 0.10,
    max_points: int = 12_000,
    map_id: Optional[str] = None,
) -> Dict[str, Any]:
    """Import an ASCII PCL .pcd 3D point cloud via strict header validation, Z-height slice, and L4 obstacle merging."""
    if not (math.isfinite(z_min) and math.isfinite(z_max) and z_min < z_max):
        raise ROS2IOError(f"Invalid Z slice range: z_min={z_min}, z_max={z_max}")
    if not (math.isfinite(voxel_m) and 0.01 <= voxel_m <= 5.0):
        raise ROS2IOError(f"voxel_m must be in [0.01, 5.0] (got {voxel_m})")
    if not (1 <= max_points <= _MAX_L1_POINTS):
        raise ROS2IOError(f"max_points must be in [1, {_MAX_L1_POINTS}]")

    pp = Path(pcd_path).resolve()
    raw_bytes = _read_bounded_bytes(pp, MAX_PCD_BYTES, "PCD file")
    try:
        lines = raw_bytes.decode("utf-8").splitlines()
    except UnicodeDecodeError as exc:
        raise ROS2IOError(f"ASCII PCD file is not valid UTF-8: {exc}") from exc

    fields: List[str] = []
    sizes: List[int] = []
    types: List[str] = []
    counts: List[int] = []
    width_hdr: Optional[int] = None
    height_hdr: Optional[int] = None
    points_hdr: Optional[int] = None
    data_mode: Optional[str] = None
    data_start_idx = 0

    for idx, raw_line in enumerate(lines):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        key = parts[0].upper()
        if key == "FIELDS":
            fields = [f.lower() for f in parts[1:]]
        elif key == "SIZE":
            try:
                sizes = [int(s) for s in parts[1:]]
            except ValueError as exc:
                raise ROS2IOError(f"Invalid PCD SIZE header: {exc}") from exc
        elif key == "TYPE":
            types = [t.upper() for t in parts[1:]]
        elif key == "COUNT":
            try:
                counts = [int(c) for c in parts[1:]]
            except ValueError as exc:
                raise ROS2IOError(f"Invalid PCD COUNT header: {exc}") from exc
        elif key == "WIDTH":
            if len(parts) != 2:
                raise ROS2IOError("Malformed PCD WIDTH header")
            try:
                width_hdr = int(parts[1])
            except ValueError as exc:
                raise ROS2IOError(f"Invalid PCD WIDTH: {exc}") from exc
        elif key == "HEIGHT":
            if len(parts) != 2:
                raise ROS2IOError("Malformed PCD HEIGHT header")
            try:
                height_hdr = int(parts[1])
            except ValueError as exc:
                raise ROS2IOError(f"Invalid PCD HEIGHT: {exc}") from exc
        elif key == "POINTS":
            if len(parts) != 2:
                raise ROS2IOError("Malformed PCD POINTS header")
            try:
                points_hdr = int(parts[1])
            except ValueError as exc:
                raise ROS2IOError(f"Invalid PCD POINTS: {exc}") from exc
        elif key == "DATA":
            if len(parts) < 2:
                raise ROS2IOError("Malformed PCD DATA header")
            data_mode = parts[1].lower()
            data_start_idx = idx + 1
            break

    if data_mode != "ascii":
        raise ROS2IOError(f"Unsupported PCD DATA mode {data_mode!r} (this zero-dependency importer supports 'DATA ascii')")
    if not fields:
        raise ROS2IOError("PCD header missing FIELDS definition")
    if len(sizes) != len(fields) or any(s not in (1, 2, 4, 8) for s in sizes):
        raise ROS2IOError("PCD header missing or invalid SIZE definition")
    if len(types) != len(fields) or any(t not in ("F", "I", "U") for t in types):
        raise ROS2IOError("PCD header missing or invalid TYPE definition (expected F, I, or U)")
    if not counts:
        counts = [1] * len(fields)
    if len(counts) != len(fields):
        raise ROS2IOError("PCD FIELDS and COUNT lengths disagree")
    if points_hdr is None and (width_hdr is None or height_hdr is None):
        raise ROS2IOError("PCD header must declare POINTS or both WIDTH and HEIGHT")
    if width_hdr is not None and height_hdr is not None:
        if width_hdr <= 0 or height_hdr <= 0:
            raise ROS2IOError(f"Invalid PCD WIDTH/HEIGHT ({width_hdr}x{height_hdr})")
        if points_hdr is not None and width_hdr * height_hdr != points_hdr:
            raise ROS2IOError(f"PCD header mismatch: WIDTH*HEIGHT ({width_hdr * height_hdr}) != POINTS ({points_hdr})")
    if points_hdr is not None and points_hdr <= 0:
        raise ROS2IOError(f"PCD POINTS must be positive (got {points_hdr})")

    col_index: Dict[str, int] = {}
    col_types: List[str] = []
    col_cursor = 0
    for fname, ftype, cnt in zip(fields, types, counts):
        if cnt < 1:
            raise ROS2IOError(f"Invalid PCD field count {cnt} for {fname!r}")
        col_index[fname] = col_cursor
        col_types.extend([ftype] * cnt)
        col_cursor += cnt
    total_cols = col_cursor

    for axis in ("x", "y", "z"):
        if axis not in col_index:
            raise ROS2IOError(f"PCD missing required '{axis}' coordinate field")
    ix, iy, iz = col_index["x"], col_index["y"], col_index["z"]

    voxels: Dict[Tuple[int, int], Tuple[float, float]] = {}
    row_count = 0
    all_min_x, all_max_x = math.inf, -math.inf
    all_min_y, all_max_y = math.inf, -math.inf

    for line_no, raw_line in enumerate(lines[data_start_idx:], start=data_start_idx + 1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        toks = line.split()
        if len(toks) != total_cols:
            raise ROS2IOError(f"Malformed PCD row at line {line_no}: expected {total_cols} columns, got {len(toks)}")
        row_count += 1
        # Validate every declared column matches its PCD TYPE (F/I/U)
        for c_idx, (tok, ctype) in enumerate(zip(toks, col_types)):
            try:
                if ctype == "F":
                    float(tok)
                else:
                    iv = int(tok)
                    if ctype == "U" and iv < 0:
                        raise ValueError("negative unsigned value")
            except ValueError as exc:
                raise ROS2IOError(f"Invalid {ctype} token at PCD line {line_no} col {c_idx}: {exc}") from exc
        x = float(toks[ix])
        y = float(toks[iy])
        z = float(toks[iz])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        if abs(x) > 1e6 or abs(y) > 1e6 or abs(z) > 1e6:
            raise ROS2IOError(f"Out-of-range coordinate in PCD row at line {line_no}")
        if z_min <= z <= z_max:
            if x < all_min_x:
                all_min_x = x
            if x > all_max_x:
                all_max_x = x
            if y < all_min_y:
                all_min_y = y
            if y > all_max_y:
                all_max_y = y
            vx = int(math.floor(x / voxel_m))
            vy = int(math.floor(y / voxel_m))
            if (vx, vy) not in voxels:
                voxels[(vx, vy)] = (round(x, 4), round(y, 4))

    expected_rows = points_hdr if points_hdr is not None else (
        width_hdr * height_hdr if (width_hdr is not None and height_hdr is not None) else None
    )
    if expected_rows is not None and row_count != expected_rows:
        raise ROS2IOError(f"PCD point record count mismatch: header declared {expected_rows}, parsed {row_count}")

    if not voxels:
        raise ROS2IOError(f"No finite PCD points fell within Z slice [{z_min}, {z_max}] m")

    # Compute bounds from ALL accepted Z-slice points before applying max_points cap
    margin = max(0.5, voxel_m * 2.0)
    x_min = round(all_min_x - margin, 4)
    x_max = round(all_max_x + margin, 4)
    y_min = round(all_min_y - margin, 4)
    y_max = round(all_max_y + margin, 4)

    sorted_keys = sorted(voxels.keys())
    pts_sorted = [voxels[k] for k in sorted_keys]
    if len(pts_sorted) > max_points:
        step = len(pts_sorted) / float(max_points)
        sampled = [[pts_sorted[int(i * step)][0], pts_sorted[int(i * step)][1]] for i in range(max_points)]
    else:
        sampled = [[pt[0], pt[1]] for pt in pts_sorted]

    # Convert occupied voxels into real L4_static_obstacles polygons so A* cannot route through walls
    min_vx = min(k[0] for k in sorted_keys)
    min_vy = min(k[1] for k in sorted_keys)
    shifted_cells = {(vx - min_vx, vy - min_vy) for vx, vy in sorted_keys}
    obstacles = _merge_occupied_grid_to_obstacles(
        shifted_cells,
        x0_origin=min_vx * voxel_m,
        y0_origin=min_vy * voxel_m,
        cell_size=voxel_m,
        yaw=0.0,
    )

    mid = map_id or re.sub(r"[^A-Za-z0-9_.-]+", "_", pp.stem).strip("_") or "pcd_imported_map"
    doc: Dict[str, Any] = {
        "schema_version": "guma_layered_semantic_map/1.0",
        "map_id": mid,
        "coordinate_frame": "ENU_RIGHT_HANDED_METERS",
        "bounds_m": {"x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max},
        "layers": {
            "L1_pointcloud_2d": {"resolution_m": voxel_m, "points": sampled},
            "L2_elevation_grid": {"resolution_m": max(voxel_m, 0.1), "flat_floor_z_m": 0.0},
            "L3_floorplan_alignment": {
                "origin_xy_m": [x_min, y_min],
                "yaw_rad": 0.0,
                "scale_m_per_px": voxel_m,
            },
            "L4_static_obstacles": {"obstacles": obstacles},
            "L5_electronic_fences": {"fences": []},
            "L6_semantic_zones": {"zones": []},
            "L7_road_graph": {"nodes": [], "edges": []},
            "L8_waypoints_docking": {"waypoints": []},
            "L9_task_annotations": {"annotations": []},
        },
    }
    audit = validate_layered_map(doc)
    if not audit["passed"]:
        raise ROS2IOError(f"Imported PCD map failed validation: {audit['errors']}")
    return doc


def _cell_intersects_polygon(
    cx0: float, cy0: float, cx1: float, cy1: float, poly: Sequence[Tuple[float, float]]
) -> bool:
    """Exact square-cell vs polygon intersection (never drops narrow fences smaller than one pixel)."""
    mx, my = (cx0 + cx1) * 0.5, (cy0 + cy1) * 0.5
    if point_in_or_near_polygon((mx, my), poly, 0.0):
        return True
    for vx, vy in poly:
        if cx0 <= vx <= cx1 and cy0 <= vy <= cy1:
            return True
    # Check the 4 cell boundary edges against the polygon using exact Fraction segment intersection
    c_corners = ((cx0, cy0), (cx1, cy0), (cx1, cy1), (cx0, cy1))
    for i in range(4):
        if segment_intersects_or_near_polygon(c_corners[i], c_corners[(i + 1) % 4], poly, clearance_m=0.0):
            return True
    return False


def _build_follow_waypoints_yaml(
    waypoints: Sequence[Dict[str, Any]],
    *,
    frame_id: str = "map",
    map_id: str = "semantic_map",
    floor_id: str = "F1",
) -> str:
    safe_map = _sanitize_ascii_comment(map_id)
    safe_fl = _sanitize_ascii_comment(floor_id)
    lines = [
        "# ROS 2 Nav2 FollowWaypoints (nav2_msgs/action/FollowWaypoints) poses",
        f"# Exported by unitree-layered-semantic-map for map_id='{safe_map}', floor='{safe_fl}'",
        "poses:",
    ]
    if not waypoints:
        lines.append("  []")
        return "\n".join(lines) + "\n"

    for idx, wp in enumerate(waypoints):
        x = float(wp["x"])
        y = float(wp["y"])
        z = float(wp.get("z_m", 0.0))
        yaw = float(wp.get("yaw_rad", 0.0))
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        wid = _sanitize_ascii_comment(str(wp.get("id") or wp.get("label") or f"wp_{idx}"))
        lines.extend(
            [
                f"  # {idx}: {wid}",
                "  - header:",
                f"      frame_id: \"{frame_id}\"",
                "    pose:",
                "      position:",
                f"        x: {x:.6f}",
                f"        y: {y:.6f}",
                f"        z: {z:.6f}",
                "      orientation:",
                "        x: 0.0",
                "        y: 0.0",
                f"        z: {qz:.6f}",
                f"        w: {qw:.6f}",
            ]
        )
    return "\n".join(lines) + "\n"


def _build_nav2_filter_params_yaml(mask_yaml_path: Path) -> str:
    # Escape backslashes for YAML double-quoted string compatibility across Windows/Linux
    escaped_path = str(mask_yaml_path).replace("\\", "/").replace('"', '\\"')
    return (
        "# ROS 2 Nav2 KeepoutFilter parameters snippet\n"
        "# Reference: https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html\n"
        "# Note: Launch and lifecycle-activate both filter_mask_server and costmap_filter_info_server\n"
        "# (e.g. via nav2_lifecycle_manager with node_names: ['filter_mask_server', 'costmap_filter_info_server']).\n"
        "costmap_filter_info_server:\n"
        "  ros__parameters:\n"
        "    use_sim_time: false\n"
        "    type: 0  # 0 = KeepoutFilter\n"
        "    filter_info_topic: \"/costmap_filter_info\"\n"
        "    mask_topic: \"/keepout_filter_mask\"\n"
        "    base: 0.0\n"
        "    multiplier: 1.0\n"
        "\n"
        "filter_mask_server:\n"
        "  ros__parameters:\n"
        "    use_sim_time: false\n"
        "    frame_id: \"map\"\n"
        "    topic_name: \"/keepout_filter_mask\"\n"
        f"    yaml_filename: \"{escaped_path}\"\n"
        "\n"
        "global_costmap:\n"
        "  global_costmap:\n"
        "    ros__parameters:\n"
        "      filters: [\"keepout_filter\"]\n"
        "      keepout_filter:\n"
        "        plugin: \"nav2_costmap_2d::KeepoutFilter\"\n"
        "        enabled: true\n"
        "        filter_info_topic: \"/costmap_filter_info\"\n"
        "\n"
        "local_costmap:\n"
        "  local_costmap:\n"
        "    ros__parameters:\n"
        "      filters: [\"keepout_filter\"]\n"
        "      keepout_filter:\n"
        "        plugin: \"nav2_costmap_2d::KeepoutFilter\"\n"
        "        enabled: true\n"
        "        filter_info_topic: \"/costmap_filter_info\"\n"
    )


def export_nav2_keepout_mask(
    doc: Dict[str, Any],
    out_dir: Path,
    *,
    floor_id: Optional[str] = None,
    resolution_m: float = 0.05,
    include_obstacles: bool = False,
    route_doc: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """
    Rasterize L5 electronic fences (and optionally L4 static obstacles) using exact cell-box intersection
    to a ROS 2 Nav2 KeepoutFilter binary PGM + YAML mask, properly scoped Nav2 params YAML, and FollowWaypoints YAML.
    """
    if isinstance(resolution_m, bool) or not isinstance(resolution_m, (int, float)) or not math.isfinite(float(resolution_m)):
        raise ROS2IOError("resolution_m must be a finite positive number")
    res = float(resolution_m)
    if not (0.01 <= res <= 2.0):
        raise ROS2IOError(f"resolution_m must be in [0.01, 2.0] m/px (got {res})")

    audit = validate_layered_map(doc)
    if not audit["passed"]:
        raise ROS2IOError(f"Refusing Nav2 export for invalid semantic map: {audit['errors']}")

    if route_doc is not None:
        ok, r_errs = verify_route_against_map(doc, route_doc, require_map_hash=True)
        if not ok:
            raise ROS2IOError(f"Refusing Nav2 export with unverified route: {r_errs}")

    floors, _ = normalize_map_floors(doc)
    target_floor = None
    if floor_id is None:
        target_floor = floors[0]
    else:
        for fl in floors:
            if fl["floor_id"] == floor_id:
                target_floor = fl
                break
        if target_floor is None:
            raise ROS2IOError(f"Unknown floor_id {floor_id!r} (available: {[f['floor_id'] for f in floors]})")

    fid = target_floor["floor_id"]
    b = target_floor["bounds_m"]
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    width = max(1, int(math.ceil((x_max - x_min) / res)))
    height = max(1, int(math.ceil((y_max - y_min) / res)))
    if width * height > MAX_MASK_PIXELS:
        raise ROS2IOError(
            f"Nav2 mask dimensions {width}x{height} ({width * height} px) exceed safety limit ({MAX_MASK_PIXELS}); increase --resolution"
        )

    layers = target_floor["layers"]
    keepout_polys: List[Tuple[List[Tuple[float, float]], Tuple[float, float, float, float]]] = []
    for fence in layers["L5_electronic_fences"]["fences"]:
        pts = [(float(v[0]), float(v[1])) for v in fence["polygon"]]
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        keepout_polys.append((pts, (min(xs), max(xs), min(ys), max(ys))))
    if include_obstacles:
        for ob in layers["L4_static_obstacles"]["obstacles"]:
            pts = [(float(v[0]), float(v[1])) for v in ob["polygon"]]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            keepout_polys.append((pts, (min(xs), max(xs), min(ys), max(ys))))

    raster = bytearray([254] * (width * height))
    keepout_pixel_count = 0
    for poly, (px0, px1, py0, py1) in keepout_polys:
        c0 = max(0, int(math.floor((px0 - x_min) / res)) - 1)
        c1 = min(width - 1, int(math.floor((px1 - x_min) / res)) + 1)
        iy0 = max(0, int(math.floor((py0 - y_min) / res)) - 1)
        iy1 = min(height - 1, int(math.floor((py1 - y_min) / res)) + 1)
        poly_hits = 0
        for iy in range(iy0, iy1 + 1):
            cy0 = y_min + iy * res
            cy1 = cy0 + res
            row = height - 1 - iy
            row_off = row * width
            for col in range(c0, c1 + 1):
                cx0 = x_min + col * res
                cx1 = cx0 + res
                if _cell_intersects_polygon(cx0, cy0, cx1, cy1, poly):
                    if raster[row_off + col] != 0:
                        raster[row_off + col] = 0
                        keepout_pixel_count += 1
                    poly_hits += 1
        if poly_hits == 0:
            raise ROS2IOError("A keepout polygon produced zero mask pixels at the requested resolution")

    safe_fid = _sanitize_ascii_comment(fid)
    pgm_header = f"P5\n# GUMA unitree-layered-semantic-map Nav2 KeepoutFilter mask ({safe_fid})\n{width} {height}\n255\n".encode("ascii")
    pgm_bytes = pgm_header + bytes(raster)

    yaml_text = (
        f"image: keepout_mask.pgm\n"
        f"mode: trinary\n"
        f"resolution: {res:.6f}\n"
        f"origin: [{x_min:.6f}, {y_min:.6f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )

    l8_yaw_by_id: Dict[str, float] = {
        str(wp["id"]): float(wp["yaw_rad"])
        for wp in layers["L8_waypoints_docking"]["waypoints"]
        if isinstance(wp.get("yaw_rad"), (int, float)) and not isinstance(wp.get("yaw_rad"), bool)
    }

    if route_doc is not None:
        # Ensure the route does not have disconnected visits to the same floor (e.g. F1 -> F2 -> F1)
        visits: List[List[Dict[str, Any]]] = []
        cur_visit: List[Dict[str, Any]] = []
        for wp in route_doc["waypoints"]:
            if wp.get("floor_id") == fid:
                cur_visit.append(wp)
            elif cur_visit:
                visits.append(cur_visit)
                cur_visit = []
        if cur_visit:
            visits.append(cur_visit)
        if len(visits) > 1:
            raise ROS2IOError(
                f"Route visits floor '{fid}' across {len(visits)} disconnected segments; refusing to concatenate into one FollowWaypoints goal"
            )
        selected_wps = visits[0] if visits else []
        wp_src = [
            {
                "id": wp.get("label") or f"seq_{wp['seq']}",
                "x": wp["x"],
                "y": wp["y"],
                "z_m": wp.get("z_m", target_floor["elevation_z_m"]),
                "yaw_rad": 0.0,
            }
            for wp in selected_wps
        ]
        if len(wp_src) >= 2:
            for i in range(len(wp_src) - 1):
                dx = float(wp_src[i + 1]["x"]) - float(wp_src[i]["x"])
                dy = float(wp_src[i + 1]["y"]) - float(wp_src[i]["y"])
                if abs(dx) > 1e-9 or abs(dy) > 1e-9:
                    wp_src[i]["yaw_rad"] = math.atan2(dy, dx)
            wp_src[-1]["yaw_rad"] = wp_src[-2]["yaw_rad"]
        # Preserve explicit L8 docking heading on the final route pose when declared goal is a named waypoint with yaw_rad
        if wp_src:
            decl_goal = route_doc.get("parameters", {}).get("goal")
            goal_label = str(decl_goal) if isinstance(decl_goal, str) else str(selected_wps[-1].get("label") or "")
            if goal_label in l8_yaw_by_id:
                wp_src[-1]["yaw_rad"] = l8_yaw_by_id[goal_label]
    else:
        wp_src = [
            {
                "id": wp["id"],
                "x": wp["x"],
                "y": wp["y"],
                "z_m": target_floor["elevation_z_m"],
                "yaw_rad": float(wp.get("yaw_rad", 0.0)),
            }
            for wp in layers["L8_waypoints_docking"]["waypoints"]
        ]

    out_p = Path(out_dir).resolve()
    pgm_out = out_p / "keepout_mask.pgm"
    yaml_out = out_p / "keepout_mask.yaml"
    params_out = out_p / "nav2_keepout_filter_params.yaml"
    fw_out = out_p / "follow_waypoints.yaml"

    fw_yaml = _build_follow_waypoints_yaml(wp_src, map_id=str(doc.get("map_id", "map")), floor_id=fid)
    params_yaml = _build_nav2_filter_params_yaml(yaml_out)

    # Atomic 4-file bundle commit with full rollback on failure
    _stage_and_commit_bytes(
        [
            (pgm_out, pgm_bytes),
            (yaml_out, yaml_text.encode("utf-8")),
            (params_out, params_yaml.encode("utf-8")),
            (fw_out, fw_yaml.encode("utf-8")),
        ]
    )

    return {
        "schema": "guma_nav2_export/2.0.0",
        "passed": True,
        "map_id": doc["map_id"],
        "floor_id": fid,
        "resolution_m": res,
        "width_px": width,
        "height_px": height,
        "origin_xy_m": [x_min, y_min],
        "keepout_polygons_count": len(keepout_polys),
        "include_obstacles": include_obstacles,
        "keepout_pixels": keepout_pixel_count,
        "total_pixels": width * height,
        "waypoints_exported": len(wp_src),
        "outputs": {
            "keepout_mask_pgm": str(pgm_out),
            "keepout_mask_yaml": str(yaml_out),
            "nav2_keepout_filter_params_yaml": str(params_out),
            "follow_waypoints_yaml": str(fw_out),
        },
    }

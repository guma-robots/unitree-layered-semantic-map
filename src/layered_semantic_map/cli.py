"""CLI for validating, planning multi-floor A* routes, and exporting interactive 9-layer semantic maps."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import tempfile
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from . import __version__
from .json_io import MAX_JSON_BYTES, StrictJSONError, load_json_file_strict
from .planner import plan_semantic_route
from .ros2_io import (
    ROS2IOError,
    export_nav2_keepout_mask,
    load_pcd_ascii,
    load_ros2_map_yaml_pgm,
    parse_ros2_map_yaml,
    resolve_ros2_image_path,
)
from .validator import VALID_ROBOT_PLATFORMS, validate_layered_map
from .viewer_export import build_readonly_html_viewer
from .web_editor import serve_editor


def _dumps_strict(obj: object) -> str:
    return json.dumps(obj, indent=2, allow_nan=False)


def _print_json_error(cmd: str, message: str) -> int:
    print(_dumps_strict({"command": cmd, "passed": False, "errors": [message]}))
    return 1


def _stage_and_commit_writes(items: Sequence[Tuple[Path, str]]) -> None:
    """Stage all temp files & non-destructive backups first, then atomically replace with full rollback on BaseException."""
    staged: List[Tuple[str, Path, Optional[str]]] = []
    committed: List[Tuple[Path, Optional[str]]] = []
    try:
        for dest_resolved, text in items:
            dest_resolved.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp_name = tempfile.mkstemp(prefix=".guma_tmp_", suffix=".tmp", dir=str(dest_resolved.parent))
            backup_path: Optional[str] = None
            staged.append((tmp_name, dest_resolved, None))
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(text)
            if dest_resolved.exists():
                b_fd, b_name = tempfile.mkstemp(prefix=".guma_bak_", suffix=".bak", dir=str(dest_resolved.parent))
                os.close(b_fd)
                backup_path = b_name
                staged[-1] = (tmp_name, dest_resolved, backup_path)
                shutil.copy2(dest_resolved, backup_path)
        for tmp_name, dest_resolved, backup_path in staged:
            os.replace(tmp_name, dest_resolved)
            committed.append((dest_resolved, backup_path))
        for _, backup_path in committed:
            if backup_path is not None and os.path.exists(backup_path):
                try:
                    os.unlink(backup_path)
                except OSError:
                    pass
    except BaseException:
        for dest_resolved, backup_path in reversed(committed):
            try:
                if backup_path is not None and os.path.exists(backup_path):
                    os.replace(backup_path, dest_resolved)
                elif dest_resolved.exists():
                    os.unlink(dest_resolved)
            except OSError:
                pass
        for tmp_name, _, backup_path in staged:
            for p in (tmp_name, backup_path):
                if p is not None and os.path.exists(p):
                    try:
                        os.unlink(p)
                    except OSError:
                        pass
        raise


def _resolve_and_check_aliasing(
    outputs: Sequence[Optional[Path]],
    inputs: Sequence[Optional[Path]],
) -> Tuple[List[Optional[Path]], Optional[str]]:
    resolved_inputs = [p.resolve() for p in inputs if p is not None]
    resolved_outputs: List[Optional[Path]] = []
    seen_outs: List[Path] = []
    for out_p in outputs:
        if out_p is None:
            resolved_outputs.append(None)
            continue
        r_out = out_p.resolve()
        for r_in in resolved_inputs:
            if r_out == r_in:
                return [], f"Refusing to overwrite input path '{out_p}' with output"
        if r_out in seen_outs:
            return [], f"Refusing to write multiple outputs to the same path '{out_p}'"
        seen_outs.append(r_out)
        resolved_outputs.append(r_out)
    return resolved_outputs, None


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        prog="unitree-semantic-map",
        description="Validate, plan multi-floor A* semantic routes, and export interactive 9-layer semantic maps.",
    )
    parser.add_argument("--version", action="version", version=f"unitree-layered-semantic-map {__version__}")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_val = sub.add_parser("validate", help="Fail-closed schema, geometry, obstacle, fence, and floor-portal validation.")
    p_val.add_argument("--map", type=Path, required=True)

    p_exp = sub.add_parser("export-html", help="Generate standalone interactive HTML5 Canvas viewer.")
    p_exp.add_argument("--map", type=Path, required=True)
    p_exp.add_argument("--out", type=Path, required=True)
    p_exp.add_argument("--route", type=Path, default=None, help="Optional planned route JSON to re-verify and highlight on the map.")

    p_rt = sub.add_parser("route", help="Plan a collision-free single- or multi-floor semantic A* trajectory.")
    p_rt.add_argument("--map", type=Path, required=True)
    p_rt.add_argument("--from", dest="start", required=True, help="Start L8 waypoint ID or 'x,y' coordinates in meters.")
    p_rt.add_argument("--to", dest="goal", required=True, help="Goal L8 waypoint ID or 'x,y' coordinates in meters.")
    p_rt.add_argument("--from-floor", default=None, help="Start floor_id (required for coordinates on multi-floor maps; inferred for unique waypoint IDs).")
    p_rt.add_argument("--to-floor", default=None, help="Goal floor_id (required for coordinates on multi-floor maps; inferred for unique waypoint IDs).")
    p_rt.add_argument("--resolution", type=float, default=0.5, help="A* grid resolution in meters (default: 0.5).")
    p_rt.add_argument("--clearance", type=float, default=0.35, help="Robot radius / hazard clearance in meters (default: 0.35).")
    p_rt.add_argument(
        "--platform",
        choices=list(VALID_ROBOT_PLATFORMS),
        default="quadruped",
        help="Robot platform capability filter for floor transitions (default: quadruped).",
    )
    p_rt.add_argument("--no-stairs", action="store_true", help="Disallow stairs transitions (elevator only).")
    p_rt.add_argument("--no-smooth", action="store_true", help="Disable collision-verified line-of-sight string-pulling.")
    p_rt.add_argument("--out-json", type=Path, default=None, help="Optional path to write deterministic trajectory JSON.")
    p_rt.add_argument("--out-html", type=Path, default=None, help="Optional path to render interactive HTML5 viewer with route highlighted.")
    p_rt.add_argument("--strict", action="store_true", help="Fail closed (exit 1, write no artifacts) on any validation, planning, or warning condition.")

    p_ir = sub.add_parser("import-ros2", help="Import a ROS 2 map_server .yaml + .pgm occupancy grid into a 9-layer semantic map JSON.")
    p_ir.add_argument("--yaml", dest="yaml_path", type=Path, required=True, help="Path to ROS 2 map_server .yaml file.")
    p_ir.add_argument("--out", type=Path, required=True, help="Output 9-layer semantic map JSON path.")
    p_ir.add_argument("--max-points", type=int, default=12000, help="Max L1 occupied points to keep (default: 12000).")
    p_ir.add_argument("--map-id", default=None, help="Optional custom map_id.")

    p_ip = sub.add_parser("import-pcd", help="Import an ASCII .pcd 3D point cloud via Z-height slice into a 9-layer semantic map JSON.")
    p_ip.add_argument("--pcd", dest="pcd_path", type=Path, required=True, help="Path to ASCII .pcd file.")
    p_ip.add_argument("--out", type=Path, required=True, help="Output 9-layer semantic map JSON path.")
    p_ip.add_argument("--z-min", type=float, default=0.15, help="Lower Z slice height in meters (default: 0.15).")
    p_ip.add_argument("--z-max", type=float, default=1.80, help="Upper Z slice height in meters (default: 1.80).")
    p_ip.add_argument("--voxel", type=float, default=0.10, help="2D voxel downsampling size in meters (default: 0.10).")
    p_ip.add_argument("--max-points", type=int, default=12000, help="Max L1 points to keep (default: 12000).")
    p_ip.add_argument("--map-id", default=None, help="Optional custom map_id.")

    p_en = sub.add_parser("export-nav2", help="Export ROS 2 Nav2 KeepoutFilter mask (.pgm + .yaml + params) and FollowWaypoints YAML.")
    p_en.add_argument("--map", type=Path, required=True, help="Input 9-layer semantic map JSON.")
    p_en.add_argument("--out-dir", type=Path, required=True, help="Output directory for Nav2 files.")
    p_en.add_argument("--floor", dest="floor_id", default=None, help="Floor ID to export on multi-floor maps (default: first floor).")
    p_en.add_argument("--resolution", type=float, default=0.05, help="Keepout mask resolution in meters/pixel (default: 0.05).")
    p_en.add_argument("--include-obstacles", action="store_true", help="Also rasterize L4 static obstacles into keepout_mask.pgm.")
    p_en.add_argument("--route", type=Path, default=None, help="Optional verified route JSON to export as follow_waypoints.yaml.")

    p_ed = sub.add_parser("edit", help="Launch local interactive HTML5 Canvas 9-layer semantic map editor (supports .json, .yaml/.pgm, .pcd).")
    p_ed.add_argument("--map", type=Path, required=True, help="Path to .json map, ROS 2 .yaml map, or ASCII .pcd scan.")
    p_ed.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1).")
    p_ed.add_argument("--port", type=int, default=8765, help="Bind port (default: 8765).")
    p_ed.add_argument("--save-path", type=Path, default=None, help="Optional target .json path for Save button.")
    p_ed.add_argument("--out-dir", type=Path, default=None, help="Optional target directory for Nav2 Export button.")
    p_ed.add_argument("--z-min", type=float, default=0.15, help="Lower Z slice height when opening a .pcd file.")
    p_ed.add_argument("--z-max", type=float, default=1.80, help="Upper Z slice height when opening a .pcd file.")
    p_ed.add_argument("--voxel", type=float, default=0.10, help="2D voxel size when opening a .pcd file.")
    p_ed.add_argument("--no-open", action="store_true", help="Do not automatically open the system web browser.")

    args = parser.parse_args(argv)

    if args.cmd == "import-ros2":
        try:
            meta = parse_ros2_map_yaml(args.yaml_path)
            pgm_src = resolve_ros2_image_path(args.yaml_path, meta["image"])
        except (ROS2IOError, ValueError, OSError) as exc:
            return _print_json_error("import-ros2", str(exc))
        resolved_outs, alias_err = _resolve_and_check_aliasing([args.out], [args.yaml_path, pgm_src])
        if alias_err is not None:
            return _print_json_error("import-ros2", alias_err)
        out_p = resolved_outs[0]
        assert out_p is not None
        try:
            doc_imp = load_ros2_map_yaml_pgm(args.yaml_path, max_points=args.max_points, map_id=args.map_id)
            serialized = _dumps_strict(doc_imp) + "\n"
            if len(serialized.encode("utf-8")) > MAX_JSON_BYTES:
                return _print_json_error("import-ros2", f"Serialized map JSON exceeds {MAX_JSON_BYTES} byte limit")
            _stage_and_commit_writes([(out_p, serialized)])
            print(
                _dumps_strict(
                    {
                        "command": "import-ros2",
                        "passed": True,
                        "source_yaml": str(args.yaml_path.resolve()),
                        "output_json": str(out_p),
                        "map_id": doc_imp["map_id"],
                        "bounds_m": doc_imp["bounds_m"],
                        "pointcloud_points": len(doc_imp["layers"]["L1_pointcloud_2d"]["points"]),
                    }
                )
            )
            return 0
        except (ROS2IOError, ValueError, OSError) as exc:
            return _print_json_error("import-ros2", str(exc))

    if args.cmd == "import-pcd":
        resolved_outs, alias_err = _resolve_and_check_aliasing([args.out], [args.pcd_path])
        if alias_err is not None:
            return _print_json_error("import-pcd", alias_err)
        out_p = resolved_outs[0]
        assert out_p is not None
        try:
            doc_imp = load_pcd_ascii(
                args.pcd_path,
                z_min=args.z_min,
                z_max=args.z_max,
                voxel_m=args.voxel,
                max_points=args.max_points,
                map_id=args.map_id,
            )
            serialized = _dumps_strict(doc_imp) + "\n"
            if len(serialized.encode("utf-8")) > MAX_JSON_BYTES:
                return _print_json_error("import-pcd", f"Serialized map JSON exceeds {MAX_JSON_BYTES} byte limit")
            _stage_and_commit_writes([(out_p, serialized)])
            print(
                _dumps_strict(
                    {
                        "command": "import-pcd",
                        "passed": True,
                        "source_pcd": str(args.pcd_path.resolve()),
                        "output_json": str(out_p),
                        "map_id": doc_imp["map_id"],
                        "bounds_m": doc_imp["bounds_m"],
                        "pointcloud_points": len(doc_imp["layers"]["L1_pointcloud_2d"]["points"]),
                    }
                )
            )
            return 0
        except (ROS2IOError, ValueError, OSError) as exc:
            return _print_json_error("import-pcd", str(exc))

    if args.cmd == "edit":
        try:
            return serve_editor(
                args.map,
                host=args.host,
                port=args.port,
                save_path=args.save_path,
                export_dir=args.out_dir,
                open_browser=not args.no_open,
                z_min=args.z_min,
                z_max=args.z_max,
                voxel_m=args.voxel,
            )
        except (StrictJSONError, ROS2IOError, ValueError, OSError) as exc:
            return _print_json_error("edit", str(exc))

    try:
        doc = load_json_file_strict(args.map)
    except StrictJSONError as exc:
        return _print_json_error(args.cmd, str(exc))

    if args.cmd == "export-nav2":
        nav2_targets = [
            args.out_dir / "keepout_mask.pgm",
            args.out_dir / "keepout_mask.yaml",
            args.out_dir / "nav2_keepout_filter_params.yaml",
            args.out_dir / "follow_waypoints.yaml",
        ]
        _, alias_err = _resolve_and_check_aliasing(nav2_targets, [args.map, args.route])
        if alias_err is not None:
            return _print_json_error("export-nav2", alias_err)
        route_doc = None
        if args.route is not None:
            try:
                route_doc = load_json_file_strict(args.route)
            except StrictJSONError as exc:
                return _print_json_error("export-nav2", str(exc))
            if not isinstance(route_doc, dict):
                return _print_json_error("export-nav2", "Explicit --route file must contain a JSON object")
        try:
            res = export_nav2_keepout_mask(
                doc,
                args.out_dir,
                floor_id=args.floor_id,
                resolution_m=args.resolution,
                include_obstacles=args.include_obstacles,
                route_doc=route_doc,
            )
            print(_dumps_strict(res))
            return 0
        except (ROS2IOError, ValueError, OSError) as exc:
            return _print_json_error("export-nav2", str(exc))

    if args.cmd == "validate":
        rep = validate_layered_map(doc)
        print(_dumps_strict(rep))
        return 0 if rep["passed"] else 1

    if args.cmd == "export-html":
        resolved_outs, alias_err = _resolve_and_check_aliasing([args.out], [args.map, args.route])
        if alias_err is not None:
            return _print_json_error("export-html", alias_err)
        out_html_resolved = resolved_outs[0]
        assert out_html_resolved is not None

        route_doc = None
        if args.route is not None:
            try:
                route_doc = load_json_file_strict(args.route)
            except StrictJSONError as exc:
                return _print_json_error("export-html", str(exc))
            if not isinstance(route_doc, dict):
                return _print_json_error("export-html", "Explicit --route file must contain a JSON object, not null or primitive")
        try:
            html_text, audit = build_readonly_html_viewer(doc, route_doc=route_doc)
            _stage_and_commit_writes([(out_html_resolved, html_text)])
            res = {
                "output_html": str(out_html_resolved),
                "bytes": out_html_resolved.stat().st_size,
                "audit": audit,
                "route_embedded": route_doc is not None,
            }
        except (ValueError, OSError) as exc:
            return _print_json_error("export-html", str(exc))
        print(_dumps_strict(res))
        return 0

    # route subcommand
    resolved_outs, alias_err = _resolve_and_check_aliasing([args.out_json, args.out_html], [args.map])
    if alias_err is not None:
        return _print_json_error("route", alias_err)
    out_json_resolved, out_html_resolved = resolved_outs[0], resolved_outs[1]

    route_res = plan_semantic_route(
        doc,
        args.start,
        args.goal,
        start_floor=args.from_floor,
        goal_floor=args.to_floor,
        grid_resolution_m=args.resolution,
        robot_radius_m=args.clearance,
        robot_platform=args.platform,
        allow_stairs=not args.no_stairs,
        smooth=not args.no_smooth,
    )

    strict_failed = (
        (not route_res["passed"])
        or (args.strict and (bool(route_res.get("warnings")) or not route_res["summary"].get("safety_verified")))
    )
    if strict_failed:
        out_fail = dict(route_res)
        if route_res["passed"]:
            out_fail["passed"] = False
            out_fail["errors"] = list(route_res.get("errors", [])) + [
                "Strict mode rejected route due to non-empty warnings or unverified safety state"
            ]
        print(_dumps_strict(out_fail))
        return 1

    # Prepare ALL output payloads in memory and stage ALL temp files before committing any file
    staged_items: List[Tuple[Path, str]] = []
    try:
        if out_json_resolved is not None:
            json_text = _dumps_strict(route_res) + "\n"
            if len(json_text.encode("utf-8")) > MAX_JSON_BYTES:
                return _print_json_error("route", f"Serialized route JSON exceeds {MAX_JSON_BYTES} byte limit")
            staged_items.append((out_json_resolved, json_text))
        if out_html_resolved is not None:
            html_text, _ = build_readonly_html_viewer(doc, route_doc=route_res)
            staged_items.append((out_html_resolved, html_text))
        if staged_items:
            _stage_and_commit_writes(staged_items)
    except (ValueError, OSError) as exc:
        return _print_json_error("route", str(exc))

    output_payload = dict(route_res)
    if out_html_resolved is not None:
        output_payload["html_export"] = {
            "output_html": str(out_html_resolved),
            "bytes": out_html_resolved.stat().st_size,
            "route_embedded": True,
        }
    print(_dumps_strict(output_payload))
    return 0


if __name__ == "__main__":
    sys.exit(main())

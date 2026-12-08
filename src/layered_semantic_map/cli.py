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
from .validator import VALID_ROBOT_PLATFORMS, validate_layered_map
from .viewer_export import build_readonly_html_viewer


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

    args = parser.parse_args(argv)

    try:
        doc = load_json_file_strict(args.map)
    except StrictJSONError as exc:
        return _print_json_error(args.cmd, str(exc))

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

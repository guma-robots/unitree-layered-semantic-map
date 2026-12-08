import copy
import io
import json
import math
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from layered_semantic_map import __version__
from layered_semantic_map.cli import main as cli_main
from layered_semantic_map.json_io import StrictJSONError, loads_json_strict
from layered_semantic_map.planner import plan_semantic_route, verify_route_against_map
from layered_semantic_map.validator import (
    REQUIRED_LAYERS,
    point_in_polygon,
    polygon_area,
    segment_intersects_or_near_polygon,
    validate_layered_map,
)
from layered_semantic_map.viewer_export import build_readonly_html_viewer, export_readonly_html_viewer

SAMPLE_PATH = Path(__file__).resolve().parents[1] / "examples" / "synthetic_showroom_map_v1.json"
MULTIFLOOR_PATH = Path(__file__).resolve().parents[1] / "examples" / "synthetic_multifloor_facility_v11.json"


def _independent_seg_min_dist_to_rect(a, b, rx0, rx1, ry0, ry1, samples=200):
    """Independent dense-sampling clearance check against axis-aligned rectangle (shares no production code)."""
    min_d = math.inf
    for k in range(samples + 1):
        t = k / samples
        px = a[0] + t * (b[0] - a[0])
        py = a[1] + t * (b[1] - a[1])
        dx = max(rx0 - px, 0.0, px - rx1)
        dy = max(ry0 - py, 0.0, py - ry1)
        d = math.hypot(dx, dy)
        if d < min_d:
            min_d = d
    return min_d


class TestLayeredSemanticMap(unittest.TestCase):
    def setUp(self):
        self.sample = json.loads(SAMPLE_PATH.read_text(encoding="utf-8"))
        self.multifloor = json.loads(MULTIFLOOR_PATH.read_text(encoding="utf-8"))

    # --- Existing v1.0 regression suite (tests 01-19 preserved verbatim) ---
    def test_01_synthetic_showroom_map_passes(self):
        rep = validate_layered_map(self.sample)
        self.assertTrue(rep["passed"], rep)
        self.assertEqual(rep["summary"]["layers_present"], 9)
        self.assertEqual(rep["summary"]["electronic_fences"], 2)
        self.assertEqual(rep["summary"]["waypoints"], 6)

    def test_02_point_in_polygon_accuracy(self):
        sq = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]
        self.assertTrue(point_in_polygon(5.0, 5.0, sq))
        self.assertFalse(point_in_polygon(12.0, 5.0, sq))

    def test_03_missing_layer_fails_closed(self):
        bad = copy.deepcopy(self.sample)
        del bad["layers"]["L5_electronic_fences"]
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("L5_electronic_fences" in e for e in rep["errors"]))

    def test_04_waypoint_inside_electronic_fence_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L8_waypoints_docking"]["waypoints"].append({"id": "WP_UNSAFE", "x": 27.0, "y": 17.0, "yaw_rad": 0.0})
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("Safety conflict" in e and "WP_UNSAFE" in e for e in rep["errors"]))

    def test_05_waypoint_outside_bounds_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L8_waypoints_docking"]["waypoints"].append({"id": "WP_OOB", "x": 99.0, "y": 5.0})
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("outside map bounds_m" in e for e in rep["errors"]))

    def test_06_broken_road_graph_edge_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L7_road_graph"]["edges"].append({"from": "N_ENTRY", "to": "N_GHOST"})
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("N_GHOST" in e for e in rep["errors"]))

    def test_07_degenerate_fence_polygon_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L5_electronic_fences"]["fences"].append({"id": "F_BAD", "polygon": [[1.0, 1.0], [2.0, 2.0]]})
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("F_BAD" in e for e in rep["errors"]))

    def test_08_wrong_coordinate_frame_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["coordinate_frame"] = "PIXELS_TOP_LEFT"
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])

    def test_09_export_html_viewer_renders_all_7_toggled_layers(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "viewer.html"
            res = export_readonly_html_viewer(self.sample, out)
            self.assertTrue(out.exists())
            html_txt = out.read_text(encoding="utf-8")
            for needle in ("L4_static_obstacles", "L5_electronic_fences", "L9_task_annotations", "WP_STAGE_CENTER", "flat_z="):
                self.assertIn(needle, html_txt)
            self.assertGreater(res["bytes"], 2500)

    def test_10_cli_validate_and_export_html(self):
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli_main(["validate", "--map", str(SAMPLE_PATH)]), 0)
            with tempfile.TemporaryDirectory() as td:
                out = Path(td) / "out.html"
                self.assertEqual(cli_main(["export-html", "--map", str(SAMPLE_PATH), "--out", str(out)]), 0)
                self.assertTrue(out.exists())
                self.assertEqual(len(REQUIRED_LAYERS), 9)

    def test_11_null_elevation_layer_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L2_elevation_grid"] = None
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("L2_elevation_grid" in e for e in rep["errors"]))

    def test_12_missing_map_id_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["map_id"] = "   "
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("map_id" in e for e in rep["errors"]))

    def test_13_zero_area_collinear_fence_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L5_electronic_fences"]["fences"].append(
            {"id": "F_ZERO", "polygon": [[1.0, 1.0], [2.0, 2.0], [3.0, 3.0]]}
        )
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("zero/degenerate" in e for e in rep["errors"]))

    def test_14_malformed_string_point_returns_error_not_exception(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L1_pointcloud_2d"]["points"][0] = ["bad", 1.0]
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("L1_pointcloud_2d" in e for e in rep["errors"]))

    def test_15_road_edge_crossing_fence_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L7_road_graph"]["nodes"].append({"id": "N_NORTH_EAST", "x": 29.8, "y": 17.0})
        bad["layers"]["L7_road_graph"]["edges"].append({"from": "N_TRACK", "to": "N_NORTH_EAST"})
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("intersects L5 electronic fence" in e for e in rep["errors"]))

    def test_16_non_finite_floorplan_yaw_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L3_floorplan_alignment"]["yaw_rad"] = float("inf")
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("yaw_rad" in e for e in rep["errors"]))

    def test_17_duplicate_road_node_id_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L7_road_graph"]["nodes"].append({"id": "N_ENTRY", "x": 5.0, "y": 5.0})
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("Duplicate L7_road_graph node id" in e for e in rep["errors"]))

    def test_18_non_list_obstacles_and_annotations_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L4_static_obstacles"]["obstacles"] = {"bad": True}
        bad["layers"]["L9_task_annotations"]["annotations"] = {"bad": True}
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("L4_static_obstacles.obstacles must be a list" in e for e in rep["errors"]))
        self.assertTrue(any("L9_task_annotations.annotations must be a list" in e for e in rep["errors"]))

    def test_19_viewer_html_contains_array_isarray_guards(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "viewer_guarded.html"
            export_readonly_html_viewer(self.sample, out)
            html_txt = out.read_text(encoding="utf-8")
            self.assertIn("Array.isArray(L.L4_static_obstacles.obstacles)", html_txt)
            self.assertIn("Array.isArray(L.L9_task_annotations.annotations)", html_txt)

    # --- v1.1.0 Multi-floor schema & validator tests ---
    def test_20_version_and_multifloor_fixture_validate(self):
        self.assertEqual(__version__, "1.1.0")
        rep = validate_layered_map(self.multifloor)
        self.assertTrue(rep["passed"], rep)
        self.assertEqual(rep["schema"], "guma_layered_map_audit/1.1.0")
        self.assertEqual(rep["summary"]["floors"], 2)
        self.assertEqual(rep["summary"]["floor_transitions"], 2)
        self.assertEqual(rep["summary"]["layers_present"], 18)

    def test_21_multifloor_requires_v11_schema_version(self):
        bad = copy.deepcopy(self.multifloor)
        bad["schema_version"] = "guma_layered_semantic_map/1.0"
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("1.1" in e for e in rep["errors"]))

    def test_22_elevation_mismatch_between_floor_and_l2_rejected(self):
        bad = copy.deepcopy(self.multifloor)
        bad["floors"][1]["elevation_z_m"] = 9.9
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("elevation_z_m" in e for e in rep["errors"]))

    def test_23_transition_inside_fence_or_obstacle_rejected(self):
        bad = copy.deepcopy(self.multifloor)
        bad["floor_transitions"][0]["from_xy"] = [2.0, 17.0]
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("fence_f1_high_voltage" in e for e in rep["errors"]))
        self.assertEqual(rep["summary"]["floor_transitions"], 1)  # invalid transition not counted

    def test_24_self_intersecting_bowtie_fence_rejected(self):
        bad = copy.deepcopy(self.sample)
        bad["layers"]["L5_electronic_fences"]["fences"].append(
            {"id": "F_BOWTIE", "polygon": [[2.0, 2.0], [4.0, 4.0], [4.0, 2.0], [2.0, 4.0]]}
        )
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("F_BOWTIE" in e and "self-intersecting" in e for e in rep["errors"]))

    def test_25_transition_same_floor_or_unknown_kind_rejected(self):
        bad = copy.deepcopy(self.multifloor)
        bad["floor_transitions"][0]["to_floor"] = "F1"
        bad["floor_transitions"][1]["kind"] = "teleporter"
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("distinct floors" in e for e in rep["errors"]))
        self.assertTrue(any("invalid kind" in e for e in rep["errors"]))
        self.assertEqual(rep["summary"]["floor_transitions"], 0)

    # --- v1.1.0 Multi-floor A* semantic planner tests ---
    def test_26_single_floor_astar_routes_around_obstacle_independent_check(self):
        res = plan_semantic_route(self.sample, (8.0, 10.0), (12.0, 10.0), grid_resolution_m=0.5, robot_radius_m=0.35)
        self.assertTrue(res["passed"], res)
        self.assertTrue(res["summary"]["safety_verified"])
        self.assertGreater(res["summary"]["horizontal_distance_m"], 4.0)
        wps = res["waypoints"]
        for i in range(len(wps) - 1):
            a = (wps[i]["x"], wps[i]["y"])
            b = (wps[i + 1]["x"], wps[i + 1]["y"])
            # Independent geometry check (does not call production predicate)
            self.assertGreater(_independent_seg_min_dist_to_rect(a, b, 9.4, 10.6, 9.4, 10.6), 0.349)

    def test_27_single_floor_astar_routes_around_electronic_fence(self):
        res = plan_semantic_route(
            self.multifloor, (10.0, 14.0), (20.0, 14.0),
            start_floor="F1", goal_floor="F1", grid_resolution_m=0.5, robot_radius_m=0.35,
        )
        self.assertTrue(res["passed"], res)
        self.assertTrue(res["summary"]["safety_verified"])
        self.assertEqual(res["summary"]["floors_traversed"], ["F1"])
        self.assertGreater(res["summary"]["horizontal_distance_m"], 10.5)

    def test_28_multifloor_astar_cross_floor_elevator_route(self):
        res = plan_semantic_route(
            self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH",
            grid_resolution_m=0.5, robot_radius_m=0.35, robot_platform="quadruped",
        )
        self.assertTrue(res["passed"], res)
        self.assertTrue(res["summary"]["safety_verified"])
        self.assertEqual(res["summary"]["floors_traversed"], ["F1", "F2"])
        self.assertEqual(res["summary"]["transitions_used"], ["TR_ELEV_CORE"])
        self.assertEqual(res["waypoints"][0]["semantic_zone_id"], "zone_f1_reception")
        self.assertEqual(res["waypoints"][-1]["semantic_zone_id"], "zone_f2_sim2real_lab")
        self.assertAlmostEqual(res["summary"]["vertical_distance_m"], 4.2, places=4)

    def test_29_multifloor_stairs_vs_no_stairs_and_wheeled_policy(self):
        r_stairs = plan_semantic_route(
            self.multifloor, "WP_F1_DOCK", "WP_F2_LAB_BENCH",
            robot_platform="quadruped", allow_stairs=True,
        )
        self.assertTrue(r_stairs["passed"], r_stairs)
        self.assertEqual(r_stairs["summary"]["transitions_used"], ["TR_STAIRS_EAST"])

        r_no_stairs = plan_semantic_route(
            self.multifloor, "WP_F1_DOCK", "WP_F2_LAB_BENCH",
            robot_platform="quadruped", allow_stairs=False,
        )
        self.assertTrue(r_no_stairs["passed"], r_no_stairs)
        self.assertEqual(r_no_stairs["summary"]["transitions_used"], ["TR_ELEV_CORE"])
        self.assertGreater(r_no_stairs["summary"]["total_cost_m"], r_stairs["summary"]["total_cost_m"])

        r_wheeled = plan_semantic_route(
            self.multifloor, "WP_F1_DOCK", "WP_F2_LAB_BENCH",
            robot_platform="wheeled", allow_stairs=True,
        )
        self.assertTrue(r_wheeled["passed"], r_wheeled)
        self.assertEqual(r_wheeled["summary"]["transitions_used"], ["TR_ELEV_CORE"])

    def test_30_multifloor_unreachable_when_all_transitions_disallowed(self):
        mod = copy.deepcopy(self.multifloor)
        mod["floor_transitions"] = [t for t in mod["floor_transitions"] if t["kind"] == "stairs"]
        res = plan_semantic_route(mod, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH", allow_stairs=False)
        self.assertFalse(res["passed"])
        self.assertFalse(res["summary"]["safety_verified"])
        self.assertTrue(any("No permitted floor transition" in e for e in res["errors"]))

    def test_31_unreachable_enclosed_goal_fails_closed(self):
        mod = copy.deepcopy(self.sample)
        mod["layers"]["L7_road_graph"]["nodes"] = []
        mod["layers"]["L7_road_graph"]["edges"] = []
        mod["layers"]["L8_waypoints_docking"]["waypoints"] = [
            {"id": "WP_LEFT", "x": 3.0, "y": 5.0},
            {"id": "WP_RIGHT", "x": 25.0, "y": 5.0},
        ]
        mod["layers"]["L5_electronic_fences"]["fences"].append(
            {"id": "F_FULL_WALL", "kind": "keep_out", "polygon": [[14.0, 0.0], [16.0, 0.0], [16.0, 20.0], [14.0, 20.0]]}
        )
        res = plan_semantic_route(mod, "WP_LEFT", "WP_RIGHT")
        self.assertFalse(res["passed"])
        self.assertTrue(any("No collision-free path found" in e for e in res["errors"]))

    def test_32_start_or_goal_violating_clearance_fails_closed(self):
        res = plan_semantic_route(self.sample, (9.2, 10.0), (15.0, 5.0), robot_radius_m=0.35)
        self.assertFalse(res["passed"])
        self.assertTrue(any("violates clearance" in e for e in res["errors"]))

    def test_33_identical_start_and_goal_returns_zero_distance_verified(self):
        res = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F1_RECEPTION")
        self.assertTrue(res["passed"], res)
        self.assertEqual(res["summary"]["total_distance_m"], 0.0)
        self.assertEqual(res["summary"]["waypoint_count"], 1)
        self.assertTrue(res["summary"]["safety_verified"])

    def test_34_deterministic_repeatability(self):
        r1 = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_INSPECTION_PAD", smooth=True)
        r2 = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_INSPECTION_PAD", smooth=True)
        self.assertTrue(r1["passed"])
        self.assertEqual(json.dumps(r1, sort_keys=True), json.dumps(r2, sort_keys=True))

    def test_35_strict_json_guards_reject_duplicate_keys_nan_surrogates_and_huge_ints(self):
        with self.assertRaises(StrictJSONError):
            loads_json_strict('{"a": 1, "a": 2}')
        with self.assertRaises(StrictJSONError):
            loads_json_strict('{"x": NaN}')
        with self.assertRaises(StrictJSONError):
            loads_json_strict('{"x": Infinity}')
        with self.assertRaises(StrictJSONError):
            loads_json_strict('{"n": ' + "9" * 40 + "}")
        with self.assertRaises(StrictJSONError):
            loads_json_strict("[" * 70 + "]" * 70)
        with self.assertRaises(StrictJSONError):
            loads_json_strict('{"s": "\\ud800"}')
        with self.assertRaises(StrictJSONError):
            loads_json_strict('{"s": "\ud800"}')

    def test_36_viewer_html_xss_escaping_proto_isolation_and_route_highlighting(self):
        mod = copy.deepcopy(self.multifloor)
        mod["map_id"] = "map_</script><script>alert(1)</script>"
        mod["floors"][0]["layers"]["L9_task_annotations"]["annotations"].append(
            {"id": "ANN_PROTO", "target_waypoint": "WP_F1_RECEPTION", "note": "ok", "__proto__": {"polluted": True}}
        )
        route = plan_semantic_route(mod, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(route["passed"])
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "route_viewer.html"
            res = export_readonly_html_viewer(mod, out, route_doc=route)
            self.assertTrue(res["route_embedded"])
            html_txt = out.read_text(encoding="utf-8")
            self.assertNotIn("<script>alert(1)</script>", html_txt)
            self.assertIn("\\u003c/script\\u003e", html_txt)
            self.assertIn('type="application/json"', html_txt)
            self.assertIn("JSON.parse(", html_txt)
            self.assertIn('"__proto__"', html_txt)
            self.assertIn("TR_ELEV_CORE", html_txt)

    def test_37_viewer_rejects_failed_or_stale_mutated_map_route_doc(self):
        bad_route = plan_semantic_route(self.sample, (9.2, 10.0), (15.0, 5.0))
        self.assertFalse(bad_route["passed"])
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(ValueError):
                export_readonly_html_viewer(self.sample, Path(td) / "x.html", route_doc=bad_route)

        # Route planned on original map must be REJECTED if map is later mutated (even with same map_id!)
        good_route = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(good_route["passed"])
        mutated = copy.deepcopy(self.multifloor)
        mutated["floors"][0]["layers"]["L5_electronic_fences"]["fences"].append(
            {"id": "fence_new_blocker", "kind": "keep_out", "polygon": [[5.0, 2.5], [7.0, 2.5], [7.0, 5.5], [5.0, 5.5]]}
        )
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(ValueError):
                export_readonly_html_viewer(mutated, Path(td) / "stale.html", route_doc=good_route)

    def test_38_cli_route_strict_end_to_end_with_json_and_html(self):
        with tempfile.TemporaryDirectory() as td:
            out_json = Path(td) / "route.json"
            out_html = Path(td) / "route.html"
            with redirect_stdout(io.StringIO()):
                rc = cli_main([
                    "route",
                    "--map", str(MULTIFLOOR_PATH),
                    "--from", "WP_F1_RECEPTION",
                    "--to", "WP_F2_LAB_BENCH",
                    "--out-json", str(out_json),
                    "--out-html", str(out_html),
                    "--strict",
                ])
            self.assertEqual(rc, 0)
            self.assertTrue(out_json.exists())
            self.assertTrue(out_html.exists())
            rdata = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertTrue(rdata["passed"])
            self.assertTrue(rdata["summary"]["safety_verified"])
            self.assertEqual(rdata["summary"]["floors_traversed"], ["F1", "F2"])

    def test_39_cli_malformed_json_exits_nonzero_cleanly(self):
        with tempfile.TemporaryDirectory() as td:
            bad_file = Path(td) / "dup.json"
            bad_file.write_text('{"map_id": "a", "map_id": "b"}', encoding="utf-8")
            with redirect_stdout(io.StringIO()):
                rc = cli_main(["validate", "--map", str(bad_file)])
            self.assertEqual(rc, 1)

    def test_40_planner_rejects_out_of_range_parameters_and_grid_budget(self):
        self.assertFalse(plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", grid_resolution_m=0.01)["passed"])
        self.assertFalse(plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", robot_radius_m=-0.1)["passed"])
        self.assertFalse(plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", robot_platform="drone")["passed"])
        huge = copy.deepcopy(self.sample)
        huge["bounds_m"] = {"x_min": 0.0, "x_max": 200.0, "y_min": 0.0, "y_max": 200.0}
        r_huge = plan_semantic_route(huge, "WP_WELCOME", "WP_DOCK_A", grid_resolution_m=0.1)
        self.assertFalse(r_huge["passed"])
        self.assertTrue(any("exceeds safety budget" in e for e in r_huge["errors"]))

    # --- Codex Zero-Trust Audit Hardening Regression Tests (tests 41-54) ---
    def test_41_robot_footprint_cannot_extend_outside_floor_bounds(self):
        # Start at (0.1, 5.0) is inside [0, 30] but violates robot_radius_m=0.35 footprint clearance from x_min=0.0
        res = plan_semantic_route(self.sample, (0.1, 5.0), (5.0, 5.0), robot_radius_m=0.35)
        self.assertFalse(res["passed"])
        self.assertTrue(any("footprint bounds_m" in e for e in res["errors"]))

    def test_42_exact_fraction_segment_catches_4cm_sharp_tip_crossing_with_outside_midpoint(self):
        # Sharp non-degenerate triangle with tip at (0.0, 0.0); segment (-0.01, 0.0005) -> (0.03, 0.0005)
        # has midpoint (0.01, 0.0005) STRICTLY OUTSIDE the triangle, so only exact segment intersection catches it!
        tri = [(0.0, 0.0), (0.001, 1.0), (-0.001, 1.0)]
        self.assertGreater(polygon_area(tri), 1e-6)
        self.assertFalse(point_in_polygon(0.01, 0.0005, tri))
        self.assertTrue(segment_intersects_or_near_polygon((-0.01, 0.0005), (0.03, 0.0005), tri, clearance_m=0.0))

    def test_43_exact_unrounded_endpoint_preserved_and_exact_boundary_rejected(self):
        # pillar_west x_min=9.4; clearance=0.35 -> safe region x < 9.05.
        # Exact boundary x = 9.05 (dist == 0.35 <= clearance) MUST fail closed.
        res_b = plan_semantic_route(self.sample, (9.05, 10.0), (9.05, 10.0), robot_radius_m=0.35)
        self.assertFalse(res_b["passed"])
        # x = 9.0499996 is strictly outside clearance (dist = 0.3500004 > 0.35) and emitted unrounded
        # so it stays strictly safe and passes independent verification without rounding drift.
        res_ok = plan_semantic_route(self.sample, (9.0499996, 10.0), (9.0499996, 10.0), robot_radius_m=0.35)
        self.assertTrue(res_ok["passed"], res_ok)
        self.assertEqual(res_ok["waypoints"][0]["x"], 9.0499996)
        ok_v, errs_v = verify_route_against_map(self.sample, res_ok)
        self.assertTrue(ok_v, errs_v)

    def test_44_stairs_authorizing_wheeled_rejected_by_validator(self):
        bad = copy.deepcopy(self.multifloor)
        bad["floor_transitions"][1]["allowed_platforms"] = ["quadruped", "humanoid", "wheeled"]
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("cannot authorize 'wheeled'" in e for e in rep["errors"]))

    def test_45_same_elevation_transition_and_missing_bidirectional_rejected(self):
        bad = copy.deepcopy(self.multifloor)
        bad["floors"][1]["elevation_z_m"] = 0.0
        bad["floors"][1]["layers"]["L2_elevation_grid"]["flat_floor_z_m"] = 0.0
        del bad["floor_transitions"][0]["bidirectional"]
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("elevation difference" in e for e in rep["errors"]))
        self.assertTrue(any("boolean 'bidirectional'" in e for e in rep["errors"]))

    def test_46_one_way_portal_allows_forward_and_blocks_reverse(self):
        mod = copy.deepcopy(self.multifloor)
        mod["floor_transitions"] = [copy.deepcopy(mod["floor_transitions"][0])]
        mod["floor_transitions"][0]["bidirectional"] = False  # F1 -> F2 only
        fwd = plan_semantic_route(mod, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(fwd["passed"], fwd)
        rev = plan_semantic_route(mod, "WP_F2_LAB_BENCH", "WP_F1_RECEPTION")
        self.assertFalse(rev["passed"])
        self.assertTrue(any("No permitted floor transition" in e for e in rev["errors"]))
        # Viewer payload encodes bidirectional=false and template distinguishes ONE-WAY vs EXIT ONLY
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "oneway.html"
            export_readonly_html_viewer(mod, out, route_doc=fwd)
            htxt = out.read_text(encoding="utf-8")
            self.assertIn('"bidirectional":false', htxt)
            self.assertIn("(ONE-WAY)", htxt)
            self.assertIn("(EXIT ONLY)", htxt)

    def test_47_admissible_heuristic_finds_optimal_cheaper_portal_detour_on_goal_floor(self):
        # Construct a 2-floor map where F1 has two portals to F2:
        # P_W at (5, 5) <-> (5, 5) cost 0.5m, P_E at (25, 5) <-> (25, 5) cost 0.5m,
        # and F1 has an obstacle wall between x=14..16, while F2 is open.
        # Even if F1 direct walk from (4, 5) to (26, 5) has Euclidean 22m, if we put a tiny-cost
        # express portal (4.5, 5) -> (25.5, 5) cost=1.0m, admissible heuristic must find the 2m portal path!
        mod = copy.deepcopy(self.multifloor)
        mod["floor_transitions"] = [
            {
                "id": "TR_EXPRESS_A",
                "kind": "elevator",
                "from_floor": "F1",
                "to_floor": "F2",
                "from_xy": [4.5, 3.0],
                "to_xy": [4.5, 4.5],
                "bidirectional": True,
                "traversal_cost_m": 0.5,
                "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
            },
            {
                "id": "TR_EXPRESS_B",
                "kind": "elevator",
                "from_floor": "F2",
                "to_floor": "F1",
                "from_xy": [5.0, 4.5],
                "to_xy": [26.0, 3.0],
                "bidirectional": True,
                "traversal_cost_m": 0.5,
                "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
            },
        ]
        res = plan_semantic_route(mod, "WP_F1_RECEPTION", "WP_F1_DOCK", robot_radius_m=0.35)
        self.assertTrue(res["passed"], res)
        # Optimal cost via F2 express portals is ~4.0m vs >24m walking across F1!
        self.assertLess(res["summary"]["total_cost_m"], 6.0)
        self.assertEqual(res["summary"]["transitions_used"], ["TR_EXPRESS_A", "TR_EXPRESS_B"])

    def test_48_allowed_platforms_null_and_mixed_v11_shape_rejected(self):
        bad1 = copy.deepcopy(self.multifloor)
        bad1["floor_transitions"][0]["allowed_platforms"] = None
        self.assertFalse(validate_layered_map(bad1)["passed"])

        bad2 = copy.deepcopy(self.multifloor)
        bad2["bounds_m"] = {"x_min": 0.0, "x_max": 30.0, "y_min": 0.0, "y_max": 20.0}
        self.assertFalse(validate_layered_map(bad2)["passed"])

    def test_49_unqualified_coordinates_on_multifloor_fail_closed(self):
        res = plan_semantic_route(self.multifloor, (3.0, 3.0), (25.0, 7.0))
        self.assertFalse(res["passed"])
        self.assertTrue(any("ambiguous on multi-floor map" in e for e in res["errors"]))
        res_str = plan_semantic_route(self.multifloor, "3.0,3.0", "25.0,7.0")
        self.assertFalse(res_str["passed"])
        self.assertTrue(any("ambiguous on multi-floor map" in e for e in res_str["errors"]))

    def test_50_strict_cli_writes_no_artifacts_when_warning_triggers_strict_failure(self):
        # Put a second portal right near bounds edge so clearance=0.35 skips it with a warning while route still succeeds
        mod = copy.deepcopy(self.multifloor)
        mod["floor_transitions"].append({
            "id": "TR_PINCHED",
            "kind": "elevator",
            "from_floor": "F1",
            "to_floor": "F2",
            "from_xy": [0.1, 5.0],
            "to_xy": [0.1, 5.0],
            "bidirectional": True,
            "traversal_cost_m": 20.0,
            "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
        })
        with tempfile.TemporaryDirectory() as td:
            mpath = Path(td) / "m.json"
            mpath.write_text(json.dumps(mod), encoding="utf-8")
            out_j = Path(td) / "out.json"
            out_h = Path(td) / "out.html"
            with redirect_stdout(io.StringIO()):
                rc = cli_main([
                    "route", "--map", str(mpath),
                    "--from", "WP_F1_RECEPTION", "--to", "WP_F2_LAB_BENCH",
                    "--out-json", str(out_j), "--out-html", str(out_h), "--strict",
                ])
            self.assertEqual(rc, 1)
            self.assertFalse(out_j.exists())
            self.assertFalse(out_h.exists())

    def test_51_cli_nonfinite_arg_outputs_strict_valid_json_and_blocks_output_aliasing(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli_main([
                "route", "--map", str(SAMPLE_PATH),
                "--from", "WP_WELCOME", "--to", "WP_DOCK_A",
                "--clearance", "nan",
            ])
        self.assertEqual(rc, 1)
        # Must parse cleanly through strict JSON loader (no NaN token!)
        parsed = loads_json_strict(buf.getvalue())
        self.assertFalse(parsed["passed"])

        with tempfile.TemporaryDirectory() as td:
            same = Path(td) / "same.out"
            with redirect_stdout(io.StringIO()):
                rc_alias = cli_main([
                    "route", "--map", str(SAMPLE_PATH),
                    "--from", "WP_WELCOME", "--to", "WP_DOCK_A",
                    "--out-json", str(same), "--out-html", str(same),
                ])
            self.assertEqual(rc_alias, 1)

    def test_52_origin_shifted_polygon_area_accurate_far_from_origin(self):
        # 1.1mm x 1.1mm square (area = 1.21e-6 > 1e-6) translated near (999999, 999999)
        base = 999999.0
        sq = [(base, base), (base + 0.0011, base), (base + 0.0011, base + 0.0011), (base, base + 0.0011)]
        self.assertGreater(polygon_area(sq), 1.2e-6)

    def test_53_oversized_python_int_returns_structured_failure_not_overflowerror(self):
        big = 10 ** 400
        bad = copy.deepcopy(self.sample)
        bad["bounds_m"]["x_max"] = big
        rep = validate_layered_map(bad)
        self.assertFalse(rep["passed"])
        r_plan = plan_semantic_route(self.sample, (big, 5.0), (5.0, 5.0))
        self.assertFalse(r_plan["passed"])
        r_rad = plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", robot_radius_m=big)
        self.assertFalse(r_rad["passed"])

    def test_54_verify_route_against_map_detects_tampered_portal_coords_and_mode(self):
        good = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(good["passed"])
        ok, errs = verify_route_against_map(self.multifloor, good)
        self.assertTrue(ok, errs)

        tampered_mode = copy.deepcopy(good)
        tampered_mode["segments"][1]["mode"] = "stairs"
        ok2, _ = verify_route_against_map(self.multifloor, tampered_mode)
        self.assertFalse(ok2)

        tampered_xy = copy.deepcopy(good)
        tampered_xy["waypoints"][1]["x"] = 9.2
        ok3, _ = verify_route_against_map(self.multifloor, tampered_xy)
        self.assertFalse(ok3)

    def test_55_large_coordinate_exact_fraction_containment_and_clearance(self):
        # Exact Codex Pass-2 large-coordinate counterexamples at B = 2^29
        b = float(2 ** 29)
        tri = [(b, -4e-8), (b + 1.0, 1.0 - 4e-8), (b - 1.0, 1.0 - 4e-8)]
        self.assertTrue(point_in_polygon(b + 0.5, 0.5, tri))
        # Edge (B, 0) -> (B + 1, 2) and point (B + 0.5, 0.75): true dist = 0.111803398874989... < 0.1118034
        poly = [(b, 0.0), (b + 1.0, 2.0), (b + 2.0, 0.0)]
        self.assertTrue(segment_intersects_or_near_polygon((b + 0.5, 0.75), (b + 0.5, 0.75), poly, clearance_m=0.1118034))

    def test_56_explicit_null_route_file_and_bool_segment_indices_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            null_rt = Path(td) / "null_route.json"
            null_rt.write_text("null", encoding="utf-8")
            out_h = Path(td) / "out.html"
            with redirect_stdout(io.StringIO()):
                rc = cli_main(["export-html", "--map", str(SAMPLE_PATH), "--out", str(out_h), "--route", str(null_rt)])
            self.assertEqual(rc, 1)
            self.assertFalse(out_h.exists())

        good = plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A")
        self.assertTrue(good["passed"])
        tampered_bool = copy.deepcopy(good)
        tampered_bool["segments"][0]["from_seq"] = False
        tampered_bool["segments"][0]["to_seq"] = True
        ok, _ = verify_route_against_map(self.sample, tampered_bool)
        self.assertFalse(ok)

    def test_57_summary_reconciliation_and_non_string_road_edge_rejected(self):
        good = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(good["passed"])
        tampered_sum = copy.deepcopy(good)
        tampered_sum["summary"]["total_cost_m"] = 0.5
        ok, errs = verify_route_against_map(self.multifloor, tampered_sum)
        self.assertFalse(ok)
        self.assertTrue(any("total_cost_m" in e for e in errs))

        bad_edge = copy.deepcopy(self.sample)
        bad_edge["layers"]["L7_road_graph"]["nodes"].append({"id": "None", "x": 5.0, "y": 5.0})
        bad_edge["layers"]["L7_road_graph"]["edges"].append({"from": None, "to": "N_ENTRY"})
        rep = validate_layered_map(bad_edge)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("must be strings" in e for e in rep["errors"]))

    def test_58_huge_5000_digit_int_and_exact_footprint_overhang_rejected(self):
        huge = 10 ** 5000
        res = plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", robot_radius_m=huge)
        self.assertFalse(res["passed"])
        # Must serialize cleanly without ValueError
        self.assertIn("<oversized-int>", json.dumps(res, allow_nan=False))

        # Exact Fraction footprint bounds: x_min=1e-10, center=0.35, radius=0.35 -> overhangs by 1e-10 -> REJECT!
        mod = copy.deepcopy(self.sample)
        mod["bounds_m"]["x_min"] = 1e-10
        r_over = plan_semantic_route(mod, (0.35, 5.0), (5.0, 5.0), robot_radius_m=0.35)
        self.assertFalse(r_over["passed"])
        self.assertTrue(any("footprint bounds_m" in e for e in r_over["errors"]))

    def test_59_exact_fraction_astar_ranking_with_large_shared_portal_cost(self):
        # Put the SLIGHTLY LONGER portal FIRST so a binary64 tie (1e6 + 5e-11 == 1e6 in float64)
        # would pick the wrong portal, whereas exact Fraction g_score strictly selects TR_EXPENSIVE_SHORT!
        # ULP at 1e6 in IEEE-754 float64 is 2^-33 ~= 1.16e-10, so delta=4e-11 collapses in float64!
        mod = copy.deepcopy(self.multifloor)
        mod["floor_transitions"] = [
            {
                "id": "TR_EXPENSIVE_LONG",
                "kind": "elevator",
                "from_floor": "F1",
                "to_floor": "F2",
                "from_xy": [5.0 + 4e-11, 3.0],
                "to_xy": [25.0, 5.0],
                "bidirectional": True,
                "traversal_cost_m": 1e6,
                "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
            },
            {
                "id": "TR_EXPENSIVE_SHORT",
                "kind": "elevator",
                "from_floor": "F1",
                "to_floor": "F2",
                "from_xy": [5.0, 3.0],
                "to_xy": [25.0, 5.0],
                "bidirectional": True,
                "traversal_cost_m": 1e6,
                "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
            },
        ]
        # Verify the binary64 collapse property directly so this test is provably mutation-killing
        self.assertEqual(1e6 + 2.0 + 4e-11, 1e6 + 2.0)
        res = plan_semantic_route(mod, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH", robot_radius_m=0.35)
        self.assertTrue(res["passed"], res)
        self.assertEqual(res["summary"]["transitions_used"], ["TR_EXPENSIVE_SHORT"])

    def test_60_verify_route_rejects_unverified_flag_bad_kinds_float_seq_and_segment_cost(self):
        good = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(good["passed"])

        bad_flag = copy.deepcopy(good)
        bad_flag["summary"]["safety_verified"] = False
        self.assertFalse(verify_route_against_map(self.multifloor, bad_flag)[0])

        bad_exp = copy.deepcopy(good)
        bad_exp["summary"]["expanded_nodes"] = 0
        self.assertFalse(verify_route_against_map(self.multifloor, bad_exp)[0])

        bad_seq = copy.deepcopy(good)
        bad_seq["waypoints"][0]["seq"] = 0.0
        self.assertFalse(verify_route_against_map(self.multifloor, bad_seq)[0])

        bad_kind = copy.deepcopy(good)
        bad_kind["waypoints"][0]["kind"] = "goal"
        self.assertFalse(verify_route_against_map(self.multifloor, bad_kind)[0])

        bad_seg = copy.deepcopy(good)
        bad_seg["segments"][0]["cost_m"] = 999.0
        self.assertFalse(verify_route_against_map(self.multifloor, bad_seg)[0])

    def test_61_oversized_int_platform_and_v10_resolution_zero_compatibility(self):
        huge = 10 ** 5000
        r_plat = plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", robot_platform=huge)
        self.assertFalse(r_plat["passed"])
        self.assertIn("<oversized-int>", json.dumps(r_plat, allow_nan=False))

        r_flr = plan_semantic_route(self.sample, "WP_WELCOME", "WP_DOCK_A", start_floor=huge)
        self.assertFalse(r_flr["passed"])
        self.assertIn("<oversized-int>", json.dumps(r_flr, allow_nan=False))

        # v1.0 backwards compatibility: L1 resolution_m == 0.0 remains accepted on v1.0, rejected on v1.1
        v10_zero = copy.deepcopy(self.sample)
        v10_zero["layers"]["L1_pointcloud_2d"]["resolution_m"] = 0.0
        self.assertTrue(validate_layered_map(v10_zero)["passed"])

        v11_zero = copy.deepcopy(self.multifloor)
        v11_zero["floors"][0]["layers"]["L1_pointcloud_2d"]["resolution_m"] = 0.0
        self.assertFalse(validate_layered_map(v11_zero)["passed"])

    def test_62_exact_elevation_delta_and_hostile_tostring_label_rejected_or_safe(self):
        # Mutation-killing IEEE-754 exact Fraction(1, 2) test:
        # In binary64, 0.6 - 0.1 == 0.5 (>= 0.5!), but exact Fraction(0.6) - Fraction(0.1) < 1/2!
        self.assertEqual(0.6 - 0.1, 0.5)
        bad_elev = copy.deepcopy(self.multifloor)
        bad_elev["floors"][0]["elevation_z_m"] = 0.1
        bad_elev["floors"][0]["layers"]["L2_elevation_grid"]["flat_floor_z_m"] = 0.1
        bad_elev["floors"][1]["elevation_z_m"] = 0.6
        bad_elev["floors"][1]["layers"]["L2_elevation_grid"]["flat_floor_z_m"] = 0.6
        rep = validate_layered_map(bad_elev)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("< 0.5m" in e for e in rep["errors"]), rep["errors"])

        # Hostile dict {"toString": null} as zone label or v1.0 waypoint id must be rejected by validator
        bad_lbl = copy.deepcopy(self.sample)
        bad_lbl["layers"]["L6_semantic_zones"]["zones"][0]["label"] = {"toString": None}
        self.assertFalse(validate_layered_map(bad_lbl)["passed"])
        bad_wpid = copy.deepcopy(self.sample)
        bad_wpid["layers"]["L8_waypoints_docking"]["waypoints"][0]["id"] = {"toString": None}
        self.assertFalse(validate_layered_map(bad_wpid)["passed"])
        # Viewer HTML must use safeStr everywhere for labels and waypoint IDs
        html_out, _ = build_readonly_html_viewer(self.sample)
        self.assertIn("const safeStr =", html_out)
        self.assertIn("safeStr(w.id)", html_out)

    def test_63_pass4_hardening_budget_failclosed_v10_dup_wp_verifier_endpoints_and_kbd_rollback(self):
        # 1. Duplicate v1.0 waypoint IDs rejected
        dup_v10 = copy.deepcopy(self.sample)
        dup_v10["layers"]["L8_waypoints_docking"]["waypoints"].append({"id": "WP_WELCOME", "x": 15.0, "y": 5.0})
        self.assertFalse(validate_layered_map(dup_v10)["passed"])

        # 2. Missing v1.0 L1_pointcloud_2d.resolution_m rejected (while 0.0 remains allowed)
        no_res = copy.deepcopy(self.sample)
        del no_res["layers"]["L1_pointcloud_2d"]["resolution_m"]
        self.assertFalse(validate_layered_map(no_res)["passed"])

        # 3. Non-numeric waypoint yaw_rad rejected on v1.1
        bad_yaw = copy.deepcopy(self.multifloor)
        bad_yaw["floors"][0]["layers"]["L8_waypoints_docking"]["waypoints"][0]["yaw_rad"] = "north"
        self.assertFalse(validate_layered_map(bad_yaw)["passed"])

        # 4. 5,001-digit int in fence ID and route seq never raises ValueError
        huge = 10 ** 5000
        big_fid = copy.deepcopy(self.sample)
        big_fid["layers"]["L5_electronic_fences"]["fences"][0]["id"] = huge
        rep_fid = validate_layered_map(big_fid)
        self.assertFalse(rep_fid["passed"])

        good = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
        self.assertTrue(good["passed"])
        big_seq = copy.deepcopy(good)
        big_seq["waypoints"][0]["seq"] = huge
        ok_seq, _ = verify_route_against_map(self.multifloor, big_seq)
        self.assertFalse(ok_seq)

        # 5. Verifier rejects mismatched declared start/goal, unsupported schema, and 0.00005m elevation drift
        bad_start = copy.deepcopy(good)
        bad_start["parameters"]["start"] = "WP_F2_LAB_BENCH"
        self.assertFalse(verify_route_against_map(self.multifloor, bad_start)[0])

        bad_schema = copy.deepcopy(good)
        bad_schema["schema"] = "guma_semantic_route/9.9.9"
        self.assertFalse(verify_route_against_map(self.multifloor, bad_schema)[0])

        bad_z = copy.deepcopy(good)
        bad_z["waypoints"][0]["z_m"] = bad_z["waypoints"][0]["z_m"] + 0.00005
        self.assertFalse(verify_route_against_map(self.multifloor, bad_z)[0])

        # 6. CLI atomic rollback restores originals and leaves zero backups on KeyboardInterrupt
        from unittest.mock import patch
        from layered_semantic_map.cli import _stage_and_commit_writes

        with tempfile.TemporaryDirectory() as td:
            p1 = Path(td) / "a.json"
            p2 = Path(td) / "b.html"
            p1.write_text("orig-a", encoding="utf-8")
            p2.write_text("orig-b", encoding="utf-8")
            real_replace = __import__("os").replace
            calls = [0]

            def flaky_replace(src, dst):
                calls[0] += 1
                if calls[0] == 2:
                    raise KeyboardInterrupt("simulated ctrl-c")
                return real_replace(src, dst)

            with patch("layered_semantic_map.cli.os.replace", side_effect=flaky_replace):
                with self.assertRaises(KeyboardInterrupt):
                    _stage_and_commit_writes([(p1, "new-a"), (p2, "new-b")])
            self.assertEqual(p1.read_text(encoding="utf-8"), "orig-a")
            self.assertEqual(p2.read_text(encoding="utf-8"), "orig-b")
            self.assertEqual(sorted(p.name for p in Path(td).iterdir()), ["a.json", "b.html"])

        # 7. Geometry validation budget exceedance MUST fail closed (never silently pass)
        import layered_semantic_map.validator as vmod
        with patch.object(vmod, "_MAX_TOTAL_GEOM_CHECKS", 1):
            rep_b = validate_layered_map(self.multifloor)
            self.assertFalse(rep_b["passed"])
            self.assertTrue(any("Global geometry validation budget" in e for e in rep_b["errors"]), rep_b["errors"])


if __name__ == "__main__":
    unittest.main()

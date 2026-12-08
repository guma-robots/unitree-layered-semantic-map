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
from layered_semantic_map.ros2_io import (
    ROS2IOError,
    export_nav2_keepout_mask,
    load_pcd_ascii,
    load_ros2_map_yaml_pgm,
    parse_ros2_map_yaml,
    read_pgm_bytes,
)
from layered_semantic_map.viewer_export import build_readonly_html_viewer, export_readonly_html_viewer
from layered_semantic_map.web_editor import create_editor_server

SAMPLE_PATH = Path(__file__).resolve().parents[1] / "examples" / "synthetic_showroom_map_v1.json"
MULTIFLOOR_PATH = Path(__file__).resolve().parents[1] / "examples" / "synthetic_multifloor_facility_v11.json"
ROS2_YAML_PATH = Path(__file__).resolve().parents[1] / "examples" / "ros2_office_map.yaml"
PCD_PATH = Path(__file__).resolve().parents[1] / "examples" / "unitree_mid360_room.pcd"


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
        self.assertEqual(__version__, "2.0.0")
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

    # --- v2.0.0 Real ROS 2 PGM/YAML, ASCII PCD, Nav2 KeepoutFilter & Live Web Editor E2E Tests ---
    def test_64_import_real_ros2_pgm_yaml_fixture_and_cli(self):
        doc = load_ros2_map_yaml_pgm(ROS2_YAML_PATH)
        self.assertEqual(doc["bounds_m"], {"x_min": 0.0, "x_max": 12.0, "y_min": 0.0, "y_max": 8.0})
        self.assertGreater(len(doc["layers"]["L1_pointcloud_2d"]["points"]), 500)
        self.assertTrue(validate_layered_map(doc)["passed"])

        with tempfile.TemporaryDirectory() as td:
            out_j = Path(td) / "imported_ros2.json"
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli_main(["import-ros2", "--yaml", str(ROS2_YAML_PATH), "--out", str(out_j)])
            self.assertEqual(rc, 0, buf.getvalue())
            self.assertTrue(out_j.is_file())
            parsed = loads_json_strict(out_j.read_text(encoding="utf-8"))
            self.assertTrue(validate_layered_map(parsed)["passed"])

    def test_65_import_real_ascii_pcd_z_slice_strips_floor_ceiling_and_cli(self):
        doc = load_pcd_ascii(PCD_PATH, z_min=0.15, z_max=1.80, voxel_m=0.10)
        pts = doc["layers"]["L1_pointcloud_2d"]["points"]
        # Floor & ceiling interior points (e.g. (2.5, 2.5)) must be stripped; column at (5.0, 3.1) kept!
        self.assertTrue(validate_layered_map(doc)["passed"])
        self.assertFalse(any(abs(p[0] - 2.5) < 0.25 and abs(p[1] - 2.5) < 0.25 for p in pts))
        self.assertTrue(any(4.5 <= p[0] <= 5.5 and 3.0 <= p[1] <= 4.0 for p in pts))

        with tempfile.TemporaryDirectory() as td:
            out_j = Path(td) / "imported_pcd.json"
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli_main(["import-pcd", "--pcd", str(PCD_PATH), "--out", str(out_j), "--z-min", "0.15", "--z-max", "1.80"])
            self.assertEqual(rc, 0, buf.getvalue())
            self.assertTrue(out_j.is_file())

    def test_66_export_nav2_keepout_mask_pixel_accurate_ros2_yflip_and_follow_waypoints(self):
        # Verify exact pixel-by-pixel Nav2 KeepoutFilter rasterization & ROS 2 Y-axis convention
        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td) / "nav2_out"
            rt = plan_semantic_route(self.multifloor, "WP_F1_RECEPTION", "WP_F2_LAB_BENCH")
            self.assertTrue(rt["passed"])
            res = export_nav2_keepout_mask(self.multifloor, out_dir, floor_id="F1", resolution_m=0.10, route_doc=rt)
            self.assertTrue(res["passed"])
            self.assertGreater(res["keepout_pixels"], 0)

            pgm_path = Path(res["outputs"]["keepout_mask_pgm"])
            yaml_path = Path(res["outputs"]["keepout_mask_yaml"])
            params_path = Path(res["outputs"]["nav2_keepout_filter_params_yaml"])
            fw_path = Path(res["outputs"]["follow_waypoints_yaml"])
            for p in (pgm_path, yaml_path, params_path, fw_path):
                self.assertTrue(p.is_file(), p)

            # Parse exported YAML + PGM back through our ROS 2 decoder and inspect exact world coordinates!
            meta = parse_ros2_map_yaml(yaml_path)
            w, h, maxval, pixels = read_pgm_bytes(pgm_path.read_bytes())
            self.assertEqual(w, res["width_px"])
            self.assertEqual(h, res["height_px"])
            self.assertEqual(maxval, 255)
            ox, oy, _ = meta["origin"]
            r = meta["resolution"]

            def sample_world_px(wx, wy):
                col = int((wx - ox) / r)
                iy = int((wy - oy) / r)
                row = h - 1 - iy
                return pixels[row * w + col]

            # Point strictly inside F1 L5 electronic fence (centroid of first fence) MUST be 0 (lethal keepout)!
            f0_poly = self.multifloor["floors"][0]["layers"]["L5_electronic_fences"]["fences"][0]["polygon"]
            fcx = sum(v[0] for v in f0_poly) / len(f0_poly)
            fcy = sum(v[1] for v in f0_poly) / len(f0_poly)
            self.assertEqual(sample_world_px(fcx, fcy), 0)
            # Point at WP_F1_RECEPTION (safe open space) MUST be 254 (free white)!
            wp0 = self.multifloor["floors"][0]["layers"]["L8_waypoints_docking"]["waypoints"][0]
            self.assertEqual(sample_world_px(wp0["x"], wp0["y"]), 254)

            # Verify FollowWaypoints YAML & Nav2 params content
            fw_txt = fw_path.read_text(encoding="utf-8")
            self.assertIn('frame_id: "map"', fw_txt)
            self.assertIn("orientation:", fw_txt)
            params_txt = params_path.read_text(encoding="utf-8")
            self.assertIn("nav2_costmap_2d::KeepoutFilter", params_txt)
            self.assertIn("keepout_mask.yaml", params_txt)

    def test_67_cli_export_nav2_and_include_obstacles_increases_keepout_pixels(self):
        with tempfile.TemporaryDirectory() as td:
            d1 = Path(td) / "fences_only"
            d2 = Path(td) / "fences_plus_obs"
            b1, b2 = io.StringIO(), io.StringIO()
            with redirect_stdout(b1):
                rc1 = cli_main(["export-nav2", "--map", str(SAMPLE_PATH), "--out-dir", str(d1), "--resolution", "0.1"])
            with redirect_stdout(b2):
                rc2 = cli_main(["export-nav2", "--map", str(SAMPLE_PATH), "--out-dir", str(d2), "--resolution", "0.1", "--include-obstacles"])
            self.assertEqual(rc1, 0, b1.getvalue())
            self.assertEqual(rc2, 0, b2.getvalue())
            r1 = loads_json_strict(b1.getvalue())
            r2 = loads_json_strict(b2.getvalue())
            self.assertGreater(r2["keepout_pixels"], r1["keepout_pixels"])

    def test_68_live_localhost_web_editor_end_to_end_draw_route_save_export_and_csrf(self):
        import threading
        import urllib.error
        import urllib.request

        with tempfile.TemporaryDirectory() as td:
            # Copy ROS 2 YAML + PGM into temp dir and open directly in the Web Editor!
            td_p = Path(td)
            (td_p / "ros2_office_map.pgm").write_bytes((ROS2_YAML_PATH.parent / "ros2_office_map.pgm").read_bytes())
            tmp_yaml = td_p / "ros2_office_map.yaml"
            tmp_yaml.write_text(ROS2_YAML_PATH.read_text(encoding="utf-8"), encoding="utf-8")
            exp_dir = td_p / "nav2_out"

            srv = create_editor_server(tmp_yaml, host="127.0.0.1", port=0, export_dir=exp_dir)
            port = srv.server_address[1]
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            base = f"http://127.0.0.1:{port}"
            try:
                # 1. GET / returns interactive HTML5 Canvas editor
                with opener.open(f"{base}/", timeout=5) as r:
                    self.assertEqual(r.status, 200)
                    html = r.read().decode("utf-8")
                    self.assertIn("GUMA 9-Layer Map Studio", html)
                    self.assertIn("Export Nav2 Keepout", html)

                # 2. GET /api/map returns imported ROS 2 map doc
                with opener.open(f"{base}/api/map", timeout=5) as r:
                    mdata = json.loads(r.read().decode("utf-8"))
                    self.assertTrue(mdata["passed"])
                    doc = mdata["doc"]

                # 3. POST /api/save WITHOUT CSRF token MUST be rejected 403 Forbidden!
                req_no_tok = urllib.request.Request(
                    f"{base}/api/save",
                    data=json.dumps({"doc": doc}).encode("utf-8"),
                    method="POST",
                    headers={"Content-Type": "application/json"},
                )
                with self.assertRaises(urllib.error.HTTPError) as ctx_err:
                    opener.open(req_no_tok, timeout=5)
                self.assertEqual(ctx_err.exception.code, 403)

                # 4. Simulate user drawing an L5 Keepout Fence at x=3.5..4.2, y=2.5..5.5 (west room) + 2 L8 waypoints
                # traversing THROUGH the imported partition doorway (x=5.8..6.0, open at y=3.0..5.0) around both fence & walls!
                doc["layers"]["L5_electronic_fences"]["fences"].append({
                    "id": "USER_DRAWN_KEEPOUT",
                    "kind": "keepout",
                    "polygon": [[3.5, 2.5], [4.2, 2.5], [4.2, 5.5], [3.5, 5.5]],
                })
                doc["layers"]["L8_waypoints_docking"]["waypoints"].extend([
                    {"id": "WP_WEST", "x": 1.5, "y": 4.0, "yaw_rad": 0.0},
                    {"id": "WP_EAST", "x": 10.0, "y": 4.0, "yaw_rad": 1.5708},
                ])

                hdrs = {"Content-Type": "application/json", "X-GUMA-Editor-Token": srv.csrf_token}

                # 5. POST /api/route plans live collision-free A* route around USER_DRAWN_KEEPOUT AND imported L4 walls!
                req_rt = urllib.request.Request(
                    f"{base}/api/route",
                    data=json.dumps({"doc": doc, "start": "WP_WEST", "goal": "WP_EAST", "robot_radius_m": 0.35}).encode("utf-8"),
                    method="POST",
                    headers=hdrs,
                )
                with opener.open(req_rt, timeout=10) as r:
                    rt_data = json.loads(r.read().decode("utf-8"))
                    self.assertTrue(rt_data["passed"], rt_data)
                    self.assertTrue(rt_data["summary"]["safety_verified"])

                # 6. POST /api/save persists semantic map JSON atomically
                req_sv = urllib.request.Request(
                    f"{base}/api/save",
                    data=json.dumps({"doc": doc}).encode("utf-8"),
                    method="POST",
                    headers=hdrs,
                )
                with opener.open(req_sv, timeout=5) as r:
                    sv_data = json.loads(r.read().decode("utf-8"))
                    self.assertTrue(sv_data["passed"])
                    self.assertTrue(Path(sv_data["save_path"]).is_file())

                # 7. POST /api/export/nav2 exports Nav2 keepout_mask.pgm containing USER_DRAWN_KEEPOUT == 0!
                req_ex = urllib.request.Request(
                    f"{base}/api/export/nav2",
                    data=json.dumps({"doc": doc, "resolution_m": 0.10, "route_doc": rt_data}).encode("utf-8"),
                    method="POST",
                    headers=hdrs,
                )
                with opener.open(req_ex, timeout=10) as r:
                    ex_data = json.loads(r.read().decode("utf-8"))
                    self.assertTrue(ex_data["passed"])
                    w, h, _, px = read_pgm_bytes(Path(ex_data["outputs"]["keepout_mask_pgm"]).read_bytes())
                    # Center of USER_DRAWN_KEEPOUT is (3.85, 4.0) -> col=38, iy=40, row=h-1-40 MUST be 0 (lethal)!
                    self.assertEqual(px[(h - 1 - 40) * w + 38], 0)
                    # Open space (1.5, 4.0) -> col=15, iy=40 MUST be 254 (free)!
                    self.assertEqual(px[(h - 1 - 40) * w + 15], 254)
                    # Verify final pose preserved explicit docking yaw_rad=1.5708 (sin(pi/4) ~= 0.7071)!
                    fw_txt = Path(ex_data["outputs"]["follow_waypoints_yaml"]).read_text(encoding="utf-8")
                    self.assertIn("z: 0.7071", fw_txt)
            finally:
                srv.shutdown()
                srv.server_close()
                t.join(timeout=3)

    def test_69_ros2_io_malformed_inputs_fail_closed(self):
        with self.assertRaises(ROS2IOError):
            read_pgm_bytes(b"P6\n2 2\n255\n000000000000")
        with tempfile.TemporaryDirectory() as td:
            bin_pcd = Path(td) / "bin.pcd"
            bin_pcd.write_text("VERSION 0.7\nFIELDS x y z\nDATA binary\n1234", encoding="utf-8")
            with self.assertRaises(ROS2IOError):
                load_pcd_ascii(bin_pcd)
            bad_yaml = Path(td) / "bad.yaml"
            bad_yaml.write_text("image: x.pgm\nresolution: -0.05\norigin: [0,0,0]\n", encoding="utf-8")
            with self.assertRaises(ROS2IOError):
                parse_ros2_map_yaml(bad_yaml)

    def test_70_v200_pass1_hardening_imported_walls_narrow_fence_dns_rebinding_and_js_syntax(self):
        import re as _re
        import shutil as _shutil
        import subprocess as _sub
        import threading
        import urllib.error
        import urllib.request

        # 1. Imported ROS 2 walls become L4_static_obstacles so A* MUST route through doorway y=3..5, never across wall y=1!
        ros_doc = load_ros2_map_yaml_pgm(ROS2_YAML_PATH)
        self.assertGreater(len(ros_doc["layers"]["L4_static_obstacles"]["obstacles"]), 0)
        rt = plan_semantic_route(ros_doc, (4.0, 1.5), (7.5, 1.5), robot_radius_m=0.30, grid_resolution_m=0.25)
        self.assertTrue(rt["passed"], rt)
        # Straight line from (4.0, 1.5) to (7.5, 1.5) is 3.5m; detouring through doorway y=3.0..5.0 must exceed 5.5m!
        self.assertGreater(rt["summary"]["total_distance_m"], 5.5)

        # 2. Narrow 2 cm fence at 10 cm resolution MUST NOT vanish (exact cell-box intersection)!
        narrow = copy.deepcopy(self.sample)
        narrow["layers"]["L5_electronic_fences"]["fences"] = [{
            "id": "NARROW_2CM",
            "kind": "keepout",
            "polygon": [[2.01, 2.01], [2.03, 2.01], [2.03, 2.09], [2.01, 2.09]],
        }]
        with tempfile.TemporaryDirectory() as td:
            res_n = export_nav2_keepout_mask(narrow, Path(td), resolution_m=0.10)
            self.assertGreater(res_n["keepout_pixels"], 0)
            params_txt = Path(res_n["outputs"]["nav2_keepout_filter_params_yaml"]).read_text(encoding="utf-8")
            self.assertIn("global_costmap:", params_txt)
            self.assertIn('filters: ["keepout_filter"]', params_txt)

        # 3. Disconnected F1 -> F2 -> F1 route export for floor F1 MUST fail closed!
        mod_mf = copy.deepcopy(self.multifloor)
        mod_mf["floor_transitions"] = [
            {
                "id": "TR_EX_A", "kind": "elevator", "from_floor": "F1", "to_floor": "F2",
                "from_xy": [4.5, 3.0], "to_xy": [4.5, 4.5], "bidirectional": True,
                "traversal_cost_m": 0.5, "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
            },
            {
                "id": "TR_EX_B", "kind": "elevator", "from_floor": "F2", "to_floor": "F1",
                "from_xy": [5.0, 4.5], "to_xy": [26.0, 3.0], "bidirectional": True,
                "traversal_cost_m": 0.5, "allowed_platforms": ["quadruped", "humanoid", "wheeled"],
            },
        ]
        rt_bounce = plan_semantic_route(mod_mf, "WP_F1_RECEPTION", "WP_F1_DOCK", robot_radius_m=0.35)
        self.assertTrue(rt_bounce["passed"])
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(ROS2IOError):
                export_nav2_keepout_mask(mod_mf, Path(td), floor_id="F1", route_doc=rt_bounce)

        # 4. P5 > maxval, unsupported YAML mode='raw', parent path escape, PCD POINTS mismatch, block YAML origin
        with self.assertRaises(ROS2IOError):
            read_pgm_bytes(b"P5\n2 1\n100\n\xff\x00")
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            raw_y = td_p / "raw.yaml"
            raw_y.write_text("image: a.pgm\nmode: raw\nresolution: 0.05\norigin:\n  - 0.0\n  - 0.0\n  - 0.0\n", encoding="utf-8")
            with self.assertRaises(ROS2IOError):
                parse_ros2_map_yaml(raw_y)
            blk_y = td_p / "blk.yaml"
            blk_y.write_text("image: ../escape.pgm\nmode: trinary\nresolution: 0.05\norigin:\n  - 1.0\n  - 2.0\n  - 0.0\n", encoding="utf-8")
            meta_blk = parse_ros2_map_yaml(blk_y)
            self.assertEqual(meta_blk["origin"], [1.0, 2.0, 0.0])
            with self.assertRaises(ROS2IOError):
                load_ros2_map_yaml_pgm(blk_y)
            bad_pcd = td_p / "bad_cnt.pcd"
            bad_pcd.write_text("VERSION 0.7\nFIELDS x y z\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 1 1\n", encoding="utf-8")
            with self.assertRaises(ROS2IOError):
                load_pcd_ascii(bad_pcd)

        # 5. Non-loopback host rejected, DNS rebinding Host header rejected 403, and rendered JS passes node --check!
        with self.assertRaises(ValueError):
            create_editor_server(SAMPLE_PATH, host="0.0.0.0", port=0)
        srv = create_editor_server(SAMPLE_PATH, host="127.0.0.1", port=0)
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        try:
            # Verify rendered editor JS has ZERO syntax errors!
            html = srv.editor_html.decode("utf-8")
            m_js = _re.search(r"<script>\s*(.*?)\s*</script>", html, _re.S)
            self.assertIsNotNone(m_js)
            assert m_js is not None
            js_code = m_js.group(1)
            self.assertNotIn("FAILED:\n", js_code)
            if _shutil.which("node"):
                with tempfile.TemporaryDirectory() as td_js:
                    js_file = Path(td_js) / "editor.js"
                    js_file.write_text(js_code, encoding="utf-8")
                    chk = _sub.run(["node", "--check", str(js_file)], capture_output=True, text=True, timeout=10)
                    self.assertEqual(chk.returncode, 0, chk.stderr)

            # DNS rebinding attempt with evil Host header MUST return 403!
            req_rebind = urllib.request.Request(f"http://127.0.0.1:{port}/api/map", headers={"Host": "evil.attacker:80"})
            with self.assertRaises(urllib.error.HTTPError) as ctx_rb:
                opener.open(req_rebind, timeout=5)
            self.assertEqual(ctx_rb.exception.code, 403)

            # Array-valued start_floor returns structured 400 JSON instead of dropping connection
            req_bad_sf = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/route",
                data=json.dumps({"doc": self.sample, "start": "WP_WELCOME", "goal": "WP_DOCK_A", "start_floor": ["F1"]}).encode("utf-8"),
                method="POST",
                headers={"Content-Type": "application/json", "X-GUMA-Editor-Token": srv.csrf_token},
            )
            with self.assertRaises(urllib.error.HTTPError) as ctx_sf:
                opener.open(req_bad_sf, timeout=5)
            self.assertEqual(ctx_sf.exception.code, 400)
        finally:
            srv.shutdown()
            srv.server_close()
            t.join(timeout=3)

    def test_71_v200_pass2_hardening_rotated_exterior_min_edge_cell_nonascii_csrf_and_pcd_types(self):
        import threading
        import urllib.error
        import urllib.request
        from layered_semantic_map.web_editor import SemanticMapEditorServer

        # 1. Rotated 45-deg ROS 2 map seals exterior AABB triangles so (-3, 1) outside raster is NOT routable!
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            (td_p / "rot.pgm").write_text("P2\n10 10\n255\n" + (" ".join(["254"] * 10) + "\n") * 10, encoding="ascii")
            (td_p / "rot.yaml").write_text(
                "image: rot.pgm\nmode: trinary\nresolution: 0.5\norigin: [0.0, 0.0, 0.7853981633974483]\n",
                encoding="utf-8",
            )
            rot_doc = load_ros2_map_yaml_pgm(td_p / "rot.yaml")
            r_ext = plan_semantic_route(rot_doc, (-3.0, 1.0), (-2.0, 1.0), robot_radius_m=0.35)
            self.assertFalse(r_ext["passed"])

        # 2. Fence touching minimum X edge x=2.0 at res=0.125 MUST also mark column 15 (touching closed cell box)!
        edge_doc = copy.deepcopy(self.sample)
        edge_doc["layers"]["L5_electronic_fences"]["fences"] = [{
            "id": "EDGE_TOUCH", "kind": "keepout",
            "polygon": [[2.0, 2.0], [2.02, 2.0], [2.02, 2.5], [2.0, 2.5]],
        }]
        with tempfile.TemporaryDirectory() as td:
            res_e = export_nav2_keepout_mask(edge_doc, Path(td), resolution_m=0.125)
            w, h, _, px = read_pgm_bytes(Path(res_e["outputs"]["keepout_mask_pgm"]).read_bytes())
            iy = int(2.25 / 0.125)
            self.assertEqual(px[(h - 1 - iy) * w + 15], 0)
            self.assertEqual(px[(h - 1 - iy) * w + 16], 0)

        # 3. Malformed PCD with non-numeric intensity column rejected
        with tempfile.TemporaryDirectory() as td:
            bad_pcd = Path(td) / "bad_col.pcd"
            bad_pcd.write_text(
                "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1.0 1.0 1.0 nope\n",
                encoding="utf-8",
            )
            with self.assertRaises(ROS2IOError):
                load_pcd_ascii(bad_pcd)

        # 4. Direct SemanticMapEditorServer non-loopback rejected + non-ASCII CSRF token returns clean 403
        with self.assertRaises(ValueError):
            SemanticMapEditorServer(
                ("0.0.0.0", 0),
                source_path=SAMPLE_PATH,
                save_path=SAMPLE_PATH,
                export_dir=SAMPLE_PATH.parent,
                initial_doc=self.sample,
            )
        srv = create_editor_server(SAMPLE_PATH, host="127.0.0.1", port=0)
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        try:
            req_na = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/validate",
                data=json.dumps({"doc": self.sample}).encode("utf-8"),
                method="POST",
                headers={"Content-Type": "application/json", "X-GUMA-Editor-Token": "bad-\xe9-token"},
            )
            with self.assertRaises(urllib.error.HTTPError) as ctx_na:
                opener.open(req_na, timeout=5)
            self.assertEqual(ctx_na.exception.code, 403)
        finally:
            srv.shutdown()
            srv.server_close()
            t.join(timeout=3)


if __name__ == "__main__":
    unittest.main()

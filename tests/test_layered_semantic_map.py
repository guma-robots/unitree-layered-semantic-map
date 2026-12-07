import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from layered_semantic_map.cli import main as cli_main
from layered_semantic_map.validator import REQUIRED_LAYERS, point_in_polygon, validate_layered_map
from layered_semantic_map.viewer_export import export_readonly_html_viewer

SAMPLE_PATH = Path(__file__).resolve().parents[1] / "examples" / "synthetic_showroom_map_v1.json"


class TestLayeredSemanticMap(unittest.TestCase):
    def setUp(self):
        self.sample = json.loads(SAMPLE_PATH.read_text(encoding="utf-8"))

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
        self.assertEqual(cli_main(["validate", "--map", str(SAMPLE_PATH)]), 0)
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "out.html"
            self.assertEqual(cli_main(["export-html", "--map", str(SAMPLE_PATH), "--out", str(out)]), 0)
            self.assertTrue(out.exists())
            self.assertEqual(len(REQUIRED_LAYERS), 9)

    # --- Regression tests from independent security audit ---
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


if __name__ == "__main__":
    unittest.main()

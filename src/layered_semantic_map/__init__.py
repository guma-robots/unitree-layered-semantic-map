"""Open 9-Layer Semantic Map Editor, ROS 2 Nav2 / PCD I/O, Multi-Floor A* Planner & Viewer."""

__version__ = "2.0.0"

from .json_io import StrictJSONError, load_json_file_strict, loads_json_strict
from .planner import plan_semantic_route, verify_route_against_map
from .ros2_io import (
    ROS2IOError,
    export_nav2_keepout_mask,
    load_pcd_ascii,
    load_ros2_map_yaml_pgm,
    parse_ros2_map_yaml,
    read_pgm_bytes,
)
from .validator import (
    REQUIRED_LAYERS,
    SUPPORTED_SCHEMA_VERSIONS,
    VALID_ROBOT_PLATFORMS,
    VALID_TRANSITION_KINDS,
    canonical_map_sha256,
    normalize_map_floors,
    point_in_polygon,
    polygon_area,
    validate_layered_map,
)
from .viewer_export import build_readonly_html_viewer, export_readonly_html_viewer
from .web_editor import SemanticMapEditorServer, create_editor_server, load_editable_map, serve_editor

__all__ = [
    "__version__",
    "REQUIRED_LAYERS",
    "SUPPORTED_SCHEMA_VERSIONS",
    "VALID_ROBOT_PLATFORMS",
    "VALID_TRANSITION_KINDS",
    "StrictJSONError",
    "ROS2IOError",
    "load_json_file_strict",
    "loads_json_strict",
    "canonical_map_sha256",
    "normalize_map_floors",
    "point_in_polygon",
    "polygon_area",
    "validate_layered_map",
    "plan_semantic_route",
    "verify_route_against_map",
    "build_readonly_html_viewer",
    "export_readonly_html_viewer",
    "parse_ros2_map_yaml",
    "read_pgm_bytes",
    "load_ros2_map_yaml_pgm",
    "load_pcd_ascii",
    "export_nav2_keepout_mask",
    "SemanticMapEditorServer",
    "create_editor_server",
    "load_editable_map",
    "serve_editor",
]

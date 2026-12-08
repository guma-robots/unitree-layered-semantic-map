"""Open 9-Layer Semantic Map Validator, Multi-Floor A* Planner & Interactive Viewer."""

__version__ = "1.1.0"

from .json_io import StrictJSONError, load_json_file_strict, loads_json_strict
from .planner import plan_semantic_route, verify_route_against_map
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
from .viewer_export import export_readonly_html_viewer

__all__ = [
    "__version__",
    "REQUIRED_LAYERS",
    "SUPPORTED_SCHEMA_VERSIONS",
    "VALID_ROBOT_PLATFORMS",
    "VALID_TRANSITION_KINDS",
    "StrictJSONError",
    "load_json_file_strict",
    "loads_json_strict",
    "canonical_map_sha256",
    "normalize_map_floors",
    "point_in_polygon",
    "polygon_area",
    "validate_layered_map",
    "plan_semantic_route",
    "verify_route_against_map",
    "export_readonly_html_viewer",
]

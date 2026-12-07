"""CLI for validating and exporting read-only 9-layer semantic maps."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

from .validator import validate_layered_map
from .viewer_export import export_readonly_html_viewer


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Validate or export an Open 9-Layer Semantic Map.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_val = sub.add_parser("validate", help="Fail-closed schema and safety validation.")
    p_val.add_argument("--map", type=Path, required=True)

    p_exp = sub.add_parser("export-html", help="Generate standalone read-only HTML5 viewer.")
    p_exp.add_argument("--map", type=Path, required=True)
    p_exp.add_argument("--out", type=Path, required=True)

    args = parser.parse_args(argv)
    doc = json.loads(args.map.read_text(encoding="utf-8"))
    if args.cmd == "validate":
        rep = validate_layered_map(doc)
        print(json.dumps(rep, indent=2))
        return 0 if rep["passed"] else 1

    res = export_readonly_html_viewer(doc, args.out)
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())

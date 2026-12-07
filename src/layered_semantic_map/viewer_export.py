"""Zero-dependency self-contained HTML5 Canvas multi-layer read-only viewer generator."""

from __future__ import annotations

import html
import json
from pathlib import Path
from typing import Any, Dict

from .validator import validate_layered_map


def export_readonly_html_viewer(map_doc: Dict[str, Any], out_html: Path) -> Dict[str, Any]:
    """Validate map_doc fail-closed and write a standalone offline HTML5 viewer rendering all 7 visual overlays + L2/L3 metadata."""
    audit = validate_layered_map(map_doc)
    if not audit["passed"]:
        raise ValueError(f"Refusing to render invalid layered semantic map: {audit['errors']}")

    title = html.escape(str(map_doc.get("map_id", "Layered Semantic Map")))
    l2 = map_doc["layers"]["L2_elevation_grid"]
    l3 = map_doc["layers"]["L3_floorplan_alignment"]
    meta_badge = html.escape(
        f"L2 flat_z={l2.get('flat_floor_z_m')}m (res={l2.get('resolution_m')}m) | "
        f"L3 origin={l3.get('origin_xy_m')} scale={l3.get('scale_m_per_px')}m/px"
    )
    payload_json = json.dumps(map_doc, separators=(",", ":")).replace("</", "<\/")

    html_doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>{title} — Open 9-Layer Semantic Map Viewer</title>
  <style>
    body {{ margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #0f172a; color: #e2e8f0; display: flex; flex-direction: column; height: 100vh; }}
    header {{ padding: 12px 18px; background: #1e293b; border-bottom: 1px solid #334155; display: flex; justify-content: space-between; align-items: center; gap: 12px; flex-wrap: wrap; }}
    .meta {{ font-size: 12px; color: #94a3b8; }}
    .controls {{ display: flex; gap: 10px; flex-wrap: wrap; font-size: 13px; }}
    label {{ display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }}
    main {{ flex: 1; position: relative; overflow: hidden; }}
    canvas {{ width: 100%; height: 100%; display: block; }}
    footer {{ padding: 8px 18px; font-size: 12px; color: #94a3b8; background: #1e293b; border-top: 1px solid #334155; }}
    a {{ color: #38bdf8; }}
  </style>
</head>
<body>
  <header>
    <div>
      <strong>{title} (Read-Only 9-Layer Semantic Map Viewer)</strong>
      <div class="meta">{meta_badge}</div>
    </div>
    <div class="controls" id="toggles"></div>
  </header>
  <main><canvas id="mapCanvas"></canvas></main>
  <footer>
    Open 9-Layer Semantic Map Viewer (Apache-2.0) by <strong>GUMA Robots</strong> &middot;
    Explore the live browser demo:
    <a href="https://www.lllrobots.com/studio-demo/?lang=en&amp;utm_source=github&amp;utm_medium=map_viewer&amp;utm_campaign=unitree-layered-semantic-map">GUMA Robots Studio 3D Sandbox</a>.
  </footer>
  <script>
    const MAP_DATA = {payload_json};
    const LAYERS = [
      ["L1_pointcloud_2d", "L1 PointCloud", true],
      ["L4_static_obstacles", "L4 Obstacles", true],
      ["L5_electronic_fences", "L5 Safety Fences", true],
      ["L6_semantic_zones", "L6 Semantic Zones", true],
      ["L7_road_graph", "L7 Road Graph", true],
      ["L8_waypoints_docking", "L8 Waypoints", true],
      ["L9_task_annotations", "L9 Annotations", true]
    ];
    const state = Object.fromEntries(LAYERS.map(([k, _, v]) => [k, v]));
    const toggles = document.getElementById("toggles");
    LAYERS.forEach(([key, label, def]) => {{
      const el = document.createElement("label");
      el.innerHTML = `<input type="checkbox" ${{def ? "checked" : ""}} data-layer="${{key}}" />${{label}}`;
      el.querySelector("input").addEventListener("change", (e) => {{ state[key] = e.target.checked; render(); }});
      toggles.appendChild(el);
    }});
    const canvas = document.getElementById("mapCanvas");
    const ctx = canvas.getContext("2d");
    function render() {{
      canvas.width = canvas.clientWidth || 1000;
      canvas.height = canvas.clientHeight || 640;
      const b = MAP_DATA.bounds_m;
      const pad = 40;
      const sx = (canvas.width - 2 * pad) / (b.x_max - b.x_min);
      const sy = (canvas.height - 2 * pad) / (b.y_max - b.y_min);
      const s = Math.min(sx, sy);
      const toX = (x) => pad + (x - b.x_min) * s;
      const toY = (y) => canvas.height - pad - (y - b.y_min) * s;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      const L = MAP_DATA.layers;
      if (state.L6_semantic_zones && Array.isArray(L.L6_semantic_zones.zones)) {{
        L.L6_semantic_zones.zones.forEach((z) => {{
          if (!z || !Array.isArray(z.polygon) || z.polygon.length < 3) return;
          ctx.fillStyle = "rgba(56, 189, 248, 0.14)";
          ctx.strokeStyle = "#38bdf8";
          ctx.lineWidth = 1;
          ctx.beginPath();
          z.polygon.forEach(([x, y], i) => i ? ctx.lineTo(toX(x), toY(y)) : ctx.moveTo(toX(x), toY(y)));
          ctx.closePath(); ctx.fill(); ctx.stroke();
        }});
      }}
      if (state.L4_static_obstacles && Array.isArray(L.L4_static_obstacles.obstacles)) {{
        L.L4_static_obstacles.obstacles.forEach((ob) => {{
          if (!ob || !Array.isArray(ob.polygon) || ob.polygon.length < 3) return;
          ctx.fillStyle = "rgba(148, 163, 184, 0.45)";
          ctx.strokeStyle = "#cbd5e1";
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ob.polygon.forEach(([x, y], i) => i ? ctx.lineTo(toX(x), toY(y)) : ctx.moveTo(toX(x), toY(y)));
          ctx.closePath(); ctx.fill(); ctx.stroke();
        }});
      }}
      if (state.L5_electronic_fences && Array.isArray(L.L5_electronic_fences.fences)) {{
        L.L5_electronic_fences.fences.forEach((f) => {{
          if (!f || !Array.isArray(f.polygon) || f.polygon.length < 3) return;
          ctx.fillStyle = "rgba(239, 68, 68, 0.22)";
          ctx.strokeStyle = "#ef4444";
          ctx.lineWidth = 2;
          ctx.beginPath();
          f.polygon.forEach(([x, y], i) => i ? ctx.lineTo(toX(x), toY(y)) : ctx.moveTo(toX(x), toY(y)));
          ctx.closePath(); ctx.fill(); ctx.stroke();
        }});
      }}
      if (state.L1_pointcloud_2d && Array.isArray(L.L1_pointcloud_2d.points)) {{
        ctx.fillStyle = "#94a3b8";
        L.L1_pointcloud_2d.points.forEach(([x, y]) => ctx.fillRect(toX(x) - 1, toY(y) - 1, 2, 2));
      }}
      if (state.L7_road_graph && Array.isArray(L.L7_road_graph.nodes) && Array.isArray(L.L7_road_graph.edges)) {{
        const nmap = Object.fromEntries(L.L7_road_graph.nodes.map((n) => [n.id, n]));
        ctx.strokeStyle = "#34d399"; ctx.lineWidth = 2;
        L.L7_road_graph.edges.forEach((e) => {{
          const a = nmap[e.from], c = nmap[e.to];
          if (a && c) {{ ctx.beginPath(); ctx.moveTo(toX(a.x), toY(a.y)); ctx.lineTo(toX(c.x), toY(c.y)); ctx.stroke(); }}
        }});
      }}
      const wpList = Array.isArray(L.L8_waypoints_docking.waypoints) ? L.L8_waypoints_docking.waypoints : [];
      const wmap = Object.fromEntries(wpList.map((w) => [w.id, w]));
      if (state.L8_waypoints_docking) {{
        wpList.forEach((w) => {{
          ctx.fillStyle = "#fbbf24";
          ctx.beginPath(); ctx.arc(toX(w.x), toY(w.y), 5, 0, Math.PI * 2); ctx.fill();
          ctx.fillStyle = "#f8fafc"; ctx.font = "12px monospace"; ctx.fillText(w.id, toX(w.x) + 7, toY(w.y) + 4);
        }});
      }}
      if (state.L9_task_annotations && Array.isArray(L.L9_task_annotations.annotations)) {{
        ctx.fillStyle = "#c084fc"; ctx.font = "11px sans-serif";
        L.L9_task_annotations.annotations.forEach((a) => {{
          const w = a && wmap[a.target_waypoint];
          if (w) {{ ctx.fillText("[" + a.id + "] " + a.note, toX(w.x) + 7, toY(w.y) + 18); }}
        }});
      }}
    }}
    window.addEventListener("resize", render);
    render();
  </script>
</body>
</html>
"""
    out_html = Path(out_html)
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")
    return {"output_html": str(out_html), "bytes": out_html.stat().st_size, "audit": audit}

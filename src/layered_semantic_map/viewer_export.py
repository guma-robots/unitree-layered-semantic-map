"""Zero-dependency self-contained HTML5 Canvas multi-floor & A* route interactive viewer generator."""

from __future__ import annotations

import html
import json
import os
import tempfile
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

from .planner import verify_route_against_map
from .validator import normalize_map_floors, validate_layered_map


def _safe_json_for_script_tag(obj: Any) -> str:
    """Serialize JSON safely for <script type="application/json"> (neutralizes HTML/script breakouts; parsed via JSON.parse)."""
    raw = json.dumps(obj, separators=(",", ":"), allow_nan=False)
    return (
        raw.replace("&", "\\u0026")
        .replace("<", "\\u003c")
        .replace(">", "\\u003e")
        .replace("\u2028", "\\u2028")
        .replace("\u2029", "\\u2029")
    )


def _atomic_write_text(path: Path, text: str) -> None:
    resolved = Path(path).resolve()
    resolved.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".guma_tmp_", suffix=".tmp", dir=str(resolved.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        os.replace(tmp_name, resolved)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def build_readonly_html_viewer(
    map_doc: Dict[str, Any],
    route_doc: Optional[Dict[str, Any]] = None,
) -> Tuple[str, Dict[str, Any]]:
    """
    Validate map_doc (and independently re-verify optional route_doc against map_doc) fail-closed
    and return (html_document, audit_dict) without performing disk I/O.

    Note: The generated standalone HTML embeds normalized floor layers (L1-L9), floor transitions,
    and the optional verified route JSON inside a local application/json data block so the file
    works offline. Do not distribute HTML exports generated from confidential facility maps.
    """
    audit = validate_layered_map(map_doc)
    if not audit["passed"]:
        raise ValueError(f"Refusing to render invalid layered semantic map: {audit['errors']}")

    if route_doc is not None:
        ok, route_errors = verify_route_against_map(map_doc, route_doc, require_map_hash=True)
        if not ok:
            raise ValueError(f"Refusing to render unverified or mismatched route: {route_errors}")

    floors, transitions = normalize_map_floors(map_doc)
    first_floor = floors[0]
    l2 = first_floor["layers"]["L2_elevation_grid"]
    l3 = first_floor["layers"]["L3_floorplan_alignment"]

    title = html.escape(str(map_doc.get("map_id", "Layered Semantic Map")))
    meta_badge = html.escape(
        f"Floors={len(floors)} | Portals={len(transitions)} | "
        f"L2 flat_z={l2.get('flat_floor_z_m')}m (res={l2.get('resolution_m')}m) | "
        f"L3 origin={l3.get('origin_xy_m')} scale={l3.get('scale_m_per_px')}m/px"
    )

    viewer_payload = {
        "map_id": map_doc.get("map_id"),
        "schema_version": map_doc.get("schema_version"),
        "floors": floors,
        "floor_transitions": transitions,
        "route": route_doc,
    }
    payload_json = _safe_json_for_script_tag(viewer_payload)

    html_doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>{title} — Open 9-Layer Semantic Map Viewer</title>
  <style>
    * {{ box-sizing: border-box; }}
    body {{ margin: 0; font-family: system-ui, -apple-system, Segoe UI, sans-serif; background: #0b1120; color: #e2e8f0; display: flex; flex-direction: column; height: 100vh; }}
    header {{ padding: 10px 16px; background: #1e293b; border-bottom: 1px solid #334155; display: flex; justify-content: space-between; align-items: center; gap: 12px; flex-wrap: wrap; }}
    .title-row {{ display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }}
    .badge {{ font-size: 11px; padding: 2px 8px; border-radius: 999px; background: #0f766e; color: #ccfbf1; font-weight: 600; }}
    .meta {{ font-size: 12px; color: #94a3b8; margin-top: 2px; }}
    .toolbar {{ padding: 8px 16px; background: #111827; border-bottom: 1px solid #1f2937; display: flex; justify-content: space-between; align-items: center; gap: 12px; flex-wrap: wrap; }}
    .floor-tabs {{ display: flex; gap: 6px; flex-wrap: wrap; }}
    .floor-btn {{ background: #1e293b; color: #cbd5e1; border: 1px solid #334155; border-radius: 6px; padding: 5px 10px; font-size: 12px; cursor: pointer; font-weight: 600; }}
    .floor-btn.active {{ background: #0284c7; border-color: #38bdf8; color: #f8fafc; }}
    .floor-btn.has-route {{ box-shadow: inset 0 -2px 0 #22d3ee; }}
    .controls {{ display: flex; gap: 10px; flex-wrap: wrap; font-size: 12px; }}
    label {{ display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }}
    .workspace {{ flex: 1; display: flex; min-height: 0; overflow: hidden; }}
    main {{ flex: 1; position: relative; overflow: hidden; }}
    canvas {{ width: 100%; height: 100%; display: block; }}
    aside {{ width: 320px; background: #111827; border-left: 1px solid #334155; padding: 12px; overflow-y: auto; font-size: 12px; display: none; }}
    aside.visible {{ display: block; }}
    .panel-title {{ font-size: 13px; font-weight: 700; color: #38bdf8; margin: 0 0 8px 0; }}
    .kpi-grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin-bottom: 10px; }}
    .kpi {{ background: #1e293b; border: 1px solid #334155; border-radius: 6px; padding: 6px 8px; }}
    .kpi-label {{ color: #94a3b8; font-size: 10px; text-transform: uppercase; }}
    .kpi-val {{ color: #f8fafc; font-size: 13px; font-weight: 700; margin-top: 2px; }}
    .wp-list {{ list-style: none; padding: 0; margin: 8px 0 0 0; display: flex; flex-direction: column; gap: 4px; }}
    .wp-item {{ background: #1e293b; border: 1px solid #334155; border-radius: 5px; padding: 5px 7px; cursor: pointer; }}
    .wp-item:hover {{ border-color: #38bdf8; }}
    .wp-item.portal {{ border-left: 3px solid #f59e0b; }}
    .wp-item.endpoint {{ border-left: 3px solid #22d3ee; }}
    footer {{ padding: 8px 16px; font-size: 12px; color: #94a3b8; background: #1e293b; border-top: 1px solid #334155; }}
    a {{ color: #38bdf8; }}
  </style>
</head>
<body>
  <header>
    <div>
      <div class="title-row">
        <strong>{title} (Open 9-Layer Semantic Map Viewer v1.1)</strong>
        <span class="badge" id="routeBadge" style="display:none;">Offline 2D/Portal Route Verified</span>
      </div>
      <div class="meta" id="metaBadge">{meta_badge}</div>
    </div>
    <div class="controls" id="toggles"></div>
  </header>
  <div class="toolbar">
    <div class="floor-tabs" id="floorTabs"></div>
    <div class="meta" id="floorStatus"></div>
  </div>
  <div class="workspace">
    <main><canvas id="mapCanvas"></canvas></main>
    <aside id="routePanel"></aside>
  </div>
  <footer>
    Open 9-Layer Semantic Map Viewer (Apache-2.0) by <strong>GUMA Robots</strong> &middot;
    Self-contained offline export (embeds normalized floor layers, portals, and optional route JSON locally).
    Explore the live browser demo:
    <a href="https://www.lllrobots.com/studio-demo/?lang=en&amp;utm_source=github&amp;utm_medium=map_viewer&amp;utm_campaign=unitree-layered-semantic-map">GUMA Robots Studio 3D Sandbox</a>.
  </footer>
  <script id="guma-viewer-data" type="application/json">{payload_json}</script>
  <script>
    const safeStr = (v) => (typeof v === "string" || typeof v === "number" || typeof v === "boolean") ? String(v) : "";
    const VIEWER_DATA = JSON.parse(document.getElementById("guma-viewer-data").textContent);
    const FLOORS = Array.isArray(VIEWER_DATA.floors) ? VIEWER_DATA.floors : [];
    const TRANSITIONS = Array.isArray(VIEWER_DATA.floor_transitions) ? VIEWER_DATA.floor_transitions : [];
    const ROUTE_DATA = VIEWER_DATA.route && typeof VIEWER_DATA.route === "object" ? VIEWER_DATA.route : null;

    const LAYERS = [
      ["L1_pointcloud_2d", "L1 PointCloud", true],
      ["L4_static_obstacles", "L4 Obstacles", true],
      ["L5_electronic_fences", "L5 Safety Fences", true],
      ["L6_semantic_zones", "L6 Semantic Zones", true],
      ["L7_road_graph", "L7 Road Graph", true],
      ["L8_waypoints_docking", "L8 Waypoints", true],
      ["L9_task_annotations", "L9 Annotations", true],
      ["FLOOR_PORTALS", "Floor Portals", true],
      ["PLANNED_ROUTE", "A* Route", true]
    ];
    const state = Object.create(null);
    LAYERS.forEach(([k, _, v]) => {{ state[k] = v; }});

    let activeFloorIdx = 0;
    if (ROUTE_DATA && Array.isArray(ROUTE_DATA.waypoints) && ROUTE_DATA.waypoints.length > 0) {{
      const startFid = ROUTE_DATA.waypoints[0].floor_id;
      const foundIdx = FLOORS.findIndex((f) => f.floor_id === startFid);
      if (foundIdx >= 0) activeFloorIdx = foundIdx;
    }}

    const toggles = document.getElementById("toggles");
    LAYERS.forEach(([key, labelText, def]) => {{
      const el = document.createElement("label");
      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = def;
      cb.setAttribute("data-layer", key);
      cb.addEventListener("change", (e) => {{ state[key] = e.target.checked; render(); }});
      el.appendChild(cb);
      el.appendChild(document.createTextNode(labelText));
      toggles.appendChild(el);
    }});

    const routeFloors = new Set(
      ROUTE_DATA && ROUTE_DATA.summary && Array.isArray(ROUTE_DATA.summary.floors_traversed)
        ? ROUTE_DATA.summary.floors_traversed
        : []
    );

    const floorTabs = document.getElementById("floorTabs");
    function renderFloorTabs() {{
      floorTabs.textContent = "";
      FLOORS.forEach((fl, idx) => {{
        const btn = document.createElement("button");
        btn.type = "button";
        btn.className = "floor-btn" + (idx === activeFloorIdx ? " active" : "") + (routeFloors.has(fl.floor_id) ? " has-route" : "");
        btn.textContent = `${{String(fl.floor_id)}} (${{String(fl.name)}}, z=${{String(fl.elevation_z_m)}}m)`;
        btn.addEventListener("click", () => {{
          activeFloorIdx = idx;
          renderFloorTabs();
          render();
        }});
        floorTabs.appendChild(btn);
      }});
    }}

    function renderRoutePanel() {{
      const panel = document.getElementById("routePanel");
      const badge = document.getElementById("routeBadge");
      if (!ROUTE_DATA || ROUTE_DATA.passed !== true || !Array.isArray(ROUTE_DATA.waypoints)) {{
        panel.classList.remove("visible");
        badge.style.display = "none";
        return;
      }}
      badge.style.display = "inline-block";
      panel.classList.add("visible");
      panel.textContent = "";

      const h = document.createElement("div");
      h.className = "panel-title";
      h.textContent = "Planned Multi-Floor A* Trajectory";
      panel.appendChild(h);

      const s = ROUTE_DATA.summary && typeof ROUTE_DATA.summary === "object" ? ROUTE_DATA.summary : {{}};
      const p = ROUTE_DATA.parameters && typeof ROUTE_DATA.parameters === "object" ? ROUTE_DATA.parameters : {{}};
      const fList = Array.isArray(s.floors_traversed) ? s.floors_traversed : [];
      const tList = Array.isArray(s.transitions_used) ? s.transitions_used : [];
      const kpis = [
        ["Total Cost", `${{String(s.total_cost_m ?? 0)}} m`],
        ["Walk / 3D", `${{String(s.walk_distance_m ?? 0)}} / ${{String(s.total_distance_m ?? 0)}} m`],
        ["Waypoints", String(s.waypoint_count ?? ROUTE_DATA.waypoints.length)],
        ["Clearance", `${{String(p.robot_radius_m ?? 0)}} m`],
        ["Floors", fList.join(" -> ")],
        ["Portals", tList.length ? tList.join(", ") : "None"]
      ];
      const grid = document.createElement("div");
      grid.className = "kpi-grid";
      kpis.forEach(([kLabel, kVal]) => {{
        const box = document.createElement("div");
        box.className = "kpi";
        const kl = document.createElement("div");
        kl.className = "kpi-label";
        kl.textContent = kLabel;
        const kv = document.createElement("div");
        kv.className = "kpi-val";
        kv.textContent = kVal;
        box.appendChild(kl);
        box.appendChild(kv);
        grid.appendChild(box);
      }});
      panel.appendChild(grid);

      const ul = document.createElement("ul");
      ul.className = "wp-list";
      ROUTE_DATA.waypoints.forEach((wp) => {{
        if (!wp || typeof wp !== "object") return;
        const kindStr = typeof wp.kind === "string" ? wp.kind : "transit";
        const li = document.createElement("li");
        const isPortal = kindStr === "portal_entry" || kindStr === "portal_exit";
        const isEnd = kindStr === "start" || kindStr === "goal";
        li.className = "wp-item" + (isPortal ? " portal" : isEnd ? " endpoint" : "");
        const zoneTxt = typeof wp.semantic_zone_id === "string" && wp.semantic_zone_id ? ` [${{wp.semantic_zone_id}}]` : "";
        li.textContent = `#${{String(wp.seq)}} ${{String(wp.floor_id)}} ${{kindStr.toUpperCase()}} (${{String(wp.x)}}, ${{String(wp.y)}})${{zoneTxt}}`;
        li.addEventListener("click", () => {{
          const targetIdx = FLOORS.findIndex((f) => f.floor_id === wp.floor_id);
          if (targetIdx >= 0) {{
            activeFloorIdx = targetIdx;
            renderFloorTabs();
            render();
          }}
        }});
        ul.appendChild(li);
      }});
      panel.appendChild(ul);
    }}

    const canvas = document.getElementById("mapCanvas");
    const ctx = canvas.getContext("2d");

    function drawArrow(x1, y1, x2, y2) {{
      const dx = x2 - x1, dy = y2 - y1;
      const len = Math.hypot(dx, dy);
      if (!Number.isFinite(len) || len < 16) return;
      const mx = (x1 + x2) * 0.5, my = (y1 + y2) * 0.5;
      const ang = Math.atan2(dy, dx);
      const sz = 7;
      ctx.beginPath();
      ctx.moveTo(mx + Math.cos(ang) * sz, my + Math.sin(ang) * sz);
      ctx.lineTo(mx + Math.cos(ang + 2.5) * sz, my + Math.sin(ang + 2.5) * sz);
      ctx.lineTo(mx + Math.cos(ang - 2.5) * sz, my + Math.sin(ang - 2.5) * sz);
      ctx.closePath();
      ctx.fill();
    }}

    function render() {{
      if (FLOORS.length === 0) return;
      const fl = FLOORS[activeFloorIdx];
      const L = fl.layers;
      const l2 = L.L2_elevation_grid || {{}};
      const b = fl.bounds_m;
      document.getElementById("floorStatus").textContent =
        `Active Floor: ${{String(fl.floor_id)}} | flat_z=${{String(l2.flat_floor_z_m)}}m | bounds=[${{String(b.x_min)}},${{String(b.x_max)}}] x [${{String(b.y_min)}},${{String(b.y_max)}}]m`;

      canvas.width = canvas.clientWidth || 1000;
      canvas.height = canvas.clientHeight || 640;
      const pad = 42;
      const spanX = b.x_max - b.x_min;
      const spanY = b.y_max - b.y_min;
      if (!Number.isFinite(spanX) || !Number.isFinite(spanY) || spanX <= 0 || spanY <= 0) return;
      const sx = (canvas.width - 2 * pad) / spanX;
      const sy = (canvas.height - 2 * pad) / spanY;
      const s = Math.min(sx, sy);
      if (!Number.isFinite(s) || s <= 0) return;
      const toX = (x) => pad + (x - b.x_min) * s;
      const toY = (y) => canvas.height - pad - (y - b.y_min) * s;

      ctx.clearRect(0, 0, canvas.width, canvas.height);

      ctx.strokeStyle = "#334155";
      ctx.lineWidth = 1;
      ctx.strokeRect(toX(b.x_min), toY(b.y_max), spanX * s, spanY * s);

      if (state.L6_semantic_zones && Array.isArray(L.L6_semantic_zones.zones)) {{
        L.L6_semantic_zones.zones.forEach((z) => {{
          if (!z || !Array.isArray(z.polygon) || z.polygon.length < 3) return;
          ctx.fillStyle = "rgba(56, 189, 248, 0.12)";
          ctx.strokeStyle = "#38bdf8";
          ctx.lineWidth = 1;
          ctx.beginPath();
          z.polygon.forEach(([x, y], i) => i ? ctx.lineTo(toX(x), toY(y)) : ctx.moveTo(toX(x), toY(y)));
          ctx.closePath(); ctx.fill(); ctx.stroke();
          if (typeof z.label === "string" && z.label) {{
            const cx = z.polygon.reduce((a, p) => a + p[0], 0) / z.polygon.length;
            const cy = z.polygon.reduce((a, p) => a + p[1], 0) / z.polygon.length;
            ctx.fillStyle = "rgba(186, 230, 253, 0.75)";
            ctx.font = "11px sans-serif";
            ctx.fillText(safeStr(z.label), toX(cx) - 28, toY(cy));
          }}
        }});
      }}
      if (state.L4_static_obstacles && Array.isArray(L.L4_static_obstacles.obstacles)) {{
        L.L4_static_obstacles.obstacles.forEach((ob) => {{
          if (!ob || !Array.isArray(ob.polygon) || ob.polygon.length < 3) return;
          ctx.fillStyle = "rgba(148, 163, 184, 0.48)";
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
          ctx.fillStyle = "rgba(239, 68, 68, 0.24)";
          ctx.strokeStyle = "#ef4444";
          ctx.lineWidth = 2;
          ctx.beginPath();
          f.polygon.forEach(([x, y], i) => i ? ctx.lineTo(toX(x), toY(y)) : ctx.moveTo(toX(x), toY(y)));
          ctx.closePath(); ctx.fill(); ctx.stroke();
        }});
      }}
      if (state.L1_pointcloud_2d && Array.isArray(L.L1_pointcloud_2d.points)) {{
        ctx.fillStyle = "#64748b";
        L.L1_pointcloud_2d.points.forEach(([x, y]) => {{
          const px = toX(x), py = toY(y);
          if (Number.isFinite(px) && Number.isFinite(py)) ctx.fillRect(px - 1, py - 1, 2, 2);
        }});
      }}
      if (state.L7_road_graph && Array.isArray(L.L7_road_graph.nodes) && Array.isArray(L.L7_road_graph.edges)) {{
        const nmap = Object.create(null);
        L.L7_road_graph.nodes.forEach((n) => {{ if (n && typeof n.id === "string") nmap[n.id] = n; }});
        ctx.strokeStyle = "rgba(52, 211, 153, 0.55)"; ctx.lineWidth = 1.5;
        L.L7_road_graph.edges.forEach((e) => {{
          if (!e || typeof e.from !== "string" || typeof e.to !== "string") return;
          const a = nmap[e.from], c = nmap[e.to];
          if (a && c) {{ ctx.beginPath(); ctx.moveTo(toX(a.x), toY(a.y)); ctx.lineTo(toX(c.x), toY(c.y)); ctx.stroke(); }}
        }});
      }}
      if (state.FLOOR_PORTALS && TRANSITIONS.length > 0) {{
        TRANSITIONS.forEach((tr) => {{
          const drawPortal = (xy, labelText) => {{
            const px = toX(xy[0]), py = toY(xy[1]);
            if (!Number.isFinite(px) || !Number.isFinite(py)) return;
            ctx.fillStyle = tr.kind === "elevator" ? "#f59e0b" : "#a855f7";
            ctx.strokeStyle = "#fef3c7";
            ctx.lineWidth = 2;
            ctx.beginPath();
            ctx.rect(px - 7, py - 7, 14, 14);
            ctx.fill(); ctx.stroke();
            ctx.fillStyle = "#fde68a";
            ctx.font = "bold 11px monospace";
            ctx.fillText(labelText, px + 10, py + 4);
          }};
          const kUp = safeStr(tr.kind).toUpperCase();
          if (tr.from_floor === fl.floor_id) {{
            const suffix = tr.bidirectional ? `<->${{safeStr(tr.to_floor)}}` : `->${{safeStr(tr.to_floor)}} (ONE-WAY)`;
            drawPortal(tr.from_xy, `${{kUp}}:${{safeStr(tr.id)}}${{suffix}}`);
          }}
          if (tr.to_floor === fl.floor_id) {{
            const suffix = tr.bidirectional ? `<->${{safeStr(tr.from_floor)}}` : `<-${{safeStr(tr.from_floor)}} (EXIT ONLY)`;
            drawPortal(tr.to_xy, `${{kUp}}:${{safeStr(tr.id)}}${{suffix}}`);
          }}
        }});
      }}

      const wpList = Array.isArray(L.L8_waypoints_docking.waypoints) ? L.L8_waypoints_docking.waypoints : [];
      const wmap = Object.create(null);
      wpList.forEach((w) => {{ if (w && typeof w.id === "string") wmap[w.id] = w; }});
      if (state.L8_waypoints_docking) {{
        wpList.forEach((w) => {{
          const px = toX(w.x), py = toY(w.y);
          if (!Number.isFinite(px) || !Number.isFinite(py)) return;
          ctx.fillStyle = "#fbbf24";
          ctx.beginPath(); ctx.arc(px, py, 4.5, 0, Math.PI * 2); ctx.fill();
          ctx.fillStyle = "#f8fafc"; ctx.font = "11px monospace"; ctx.fillText(safeStr(w.id), px + 7, py + 4);
        }});
      }}
      if (state.L9_task_annotations && Array.isArray(L.L9_task_annotations.annotations)) {{
        ctx.fillStyle = "#c084fc"; ctx.font = "11px sans-serif";
        L.L9_task_annotations.annotations.forEach((a) => {{
          const w = a && typeof a.target_waypoint === "string" && wmap[a.target_waypoint];
          if (w) {{ ctx.fillText("[" + safeStr(a.id) + "] " + safeStr(a.note), toX(w.x) + 7, toY(w.y) + 17); }}
        }});
      }}

      if (state.PLANNED_ROUTE && ROUTE_DATA && ROUTE_DATA.passed === true && Array.isArray(ROUTE_DATA.waypoints)) {{
        const rWps = ROUTE_DATA.waypoints;
        const rSegs = Array.isArray(ROUTE_DATA.segments) ? ROUTE_DATA.segments : [];
        ctx.save();
        ctx.strokeStyle = "#22d3ee";
        ctx.fillStyle = "#22d3ee";
        ctx.lineWidth = 4;
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        rSegs.forEach((seg) => {{
          if (!seg || seg.mode !== "walk" || seg.floor_id !== fl.floor_id) return;
          if (!Number.isInteger(seg.from_seq) || !Number.isInteger(seg.to_seq)) return;
          const u = rWps[seg.from_seq], v = rWps[seg.to_seq];
          if (!u || !v) return;
          const x1 = toX(u.x), y1 = toY(u.y), x2 = toX(v.x), y2 = toY(v.y);
          if (![x1, y1, x2, y2].every(Number.isFinite)) return;
          ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
          drawArrow(x1, y1, x2, y2);
        }});
        rWps.forEach((wp) => {{
          if (!wp || wp.floor_id !== fl.floor_id) return;
          const px = toX(wp.x), py = toY(wp.y);
          if (!Number.isFinite(px) || !Number.isFinite(py)) return;
          const isStart = wp.kind === "start";
          const isGoal = wp.kind === "goal";
          const isPortal = wp.kind === "portal_entry" || wp.kind === "portal_exit";
          ctx.fillStyle = isStart ? "#10b981" : isGoal ? "#f43f5e" : isPortal ? "#f59e0b" : "#22d3ee";
          ctx.strokeStyle = "#0b1120";
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.arc(px, py, isStart || isGoal ? 8 : isPortal ? 7 : 4, 0, Math.PI * 2);
          ctx.fill(); ctx.stroke();
          if (isStart || isGoal) {{
            ctx.fillStyle = "#ffffff";
            ctx.font = "bold 11px monospace";
            ctx.fillText(isStart ? "S" : "G", px - 3.5, py + 4);
          }}
        }});
        ctx.restore();
      }}
    }}

    renderFloorTabs();
    renderRoutePanel();
    window.addEventListener("resize", render);
    render();
  </script>
</body>
</html>
"""
    return html_doc, audit


def export_readonly_html_viewer(
    map_doc: Dict[str, Any],
    out_html: Path,
    route_doc: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Validate map_doc (and optional route_doc) fail-closed and write a standalone interactive HTML5 viewer atomically."""
    html_doc, audit = build_readonly_html_viewer(map_doc, route_doc=route_doc)
    out_path = Path(out_html).resolve()
    _atomic_write_text(out_path, html_doc)
    return {"output_html": str(out_path), "bytes": out_path.stat().st_size, "audit": audit, "route_embedded": route_doc is not None}

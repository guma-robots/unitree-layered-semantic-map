"""Zero-dependency local interactive HTML5 Canvas 9-Layer Semantic Map Editor & Live A* / Nav2 Exporter."""

from __future__ import annotations

import hmac
import json
import os
import secrets
import socket
import tempfile
import threading
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

from . import __version__
from .json_io import MAX_JSON_BYTES, StrictJSONError, load_json_file_strict, loads_json_strict
from .planner import plan_semantic_route
from .ros2_io import ROS2IOError, export_nav2_keepout_mask, load_pcd_ascii, load_ros2_map_yaml_pgm
from .validator import validate_layered_map


_LOOPBACK_HOSTS = frozenset({"127.0.0.1", "localhost", "::1"})


def _atomic_write_text(dest: Path, text: str) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".guma_edit_", suffix=".tmp", dir=str(dest.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        os.replace(tmp, dest)
    except BaseException:
        if os.path.exists(tmp):
            try:
                os.unlink(tmp)
            except OSError:
                pass
        raise


def load_editable_map(
    source_path: Path,
    *,
    z_min: float = 0.15,
    z_max: float = 1.80,
    voxel_m: float = 0.10,
) -> Tuple[Dict[str, Any], Path]:
    """Load a .json semantic map, ROS 2 .yaml/.pgm map, or ASCII .pcd scan and return (doc, default_save_json_path)."""
    src = Path(source_path).resolve()
    suf = src.suffix.lower()
    if suf in (".yaml", ".yml"):
        doc = load_ros2_map_yaml_pgm(src)
        save_path = src.with_name(f"{src.stem}_semantic.json")
        return doc, save_path
    if suf == ".pcd":
        doc = load_pcd_ascii(src, z_min=z_min, z_max=z_max, voxel_m=voxel_m)
        save_path = src.with_name(f"{src.stem}_semantic.json")
        return doc, save_path
    doc = load_json_file_strict(src)
    if not isinstance(doc, dict):
        raise ValueError("Semantic map JSON root must be an object")
    audit = validate_layered_map(doc)
    if not audit["passed"]:
        raise ValueError(f"Invalid semantic map: {audit['errors']}")
    return doc, src


def _render_editor_html(csrf_token: str, source_name: str, save_name: str, export_dir_name: str) -> str:
    boot_json = json.dumps(
        {
            "token": csrf_token,
            "version": __version__,
            "source_name": source_name,
            "save_name": save_name,
            "export_dir_name": export_dir_name,
        },
        separators=(",", ":"),
    ).replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>GUMA 9-Layer Semantic Map Studio Editor v{__version__}</title>
  <style>
    * {{ box-sizing: border-box; }}
    body {{ margin: 0; font-family: system-ui, -apple-system, Segoe UI, sans-serif; background: #0b1120; color: #e2e8f0; display: flex; height: 100vh; overflow: hidden; }}
    #sidebar {{ width: 340px; background: #111827; border-right: 1px solid #1f2937; padding: 14px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }}
    #main {{ flex: 1; display: flex; flex-direction: column; position: relative; min-width: 0; }}
    #topbar {{ background: #0f172a; border-bottom: 1px solid #1f2937; padding: 8px 14px; display: flex; flex-wrap: wrap; align-items: center; gap: 8px; font-size: 12px; }}
    canvas {{ flex: 1; width: 100%; height: 100%; display: block; background: #020617; cursor: crosshair; }}
    h1 {{ font-size: 15px; margin: 0; color: #38bdf8; }}
    .sub {{ font-size: 11px; color: #94a3b8; line-height: 1.4; }}
    .card {{ background: #1e293b; border: 1px solid #334155; border-radius: 8px; padding: 10px; }}
    .card h2 {{ font-size: 12px; text-transform: uppercase; letter-spacing: 0.05em; color: #94a3b8; margin: 0 0 8px 0; }}
    .btn-grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }}
    button {{ background: #0f172a; color: #e2e8f0; border: 1px solid #475569; border-radius: 6px; padding: 6px 8px; font-size: 12px; cursor: pointer; text-align: center; }}
    button:hover {{ border-color: #38bdf8; }}
    button.active {{ background: #0284c7; border-color: #38bdf8; color: #fff; font-weight: 600; }}
    button.primary {{ background: #059669; border-color: #10b981; color: #fff; font-weight: 600; }}
    button.warn {{ background: #b45309; border-color: #f59e0b; color: #fff; font-weight: 600; }}
    button.danger {{ background: #991b1b; border-color: #ef4444; color: #fff; }}
    .row {{ display: flex; gap: 6px; align-items: center; margin-bottom: 6px; font-size: 12px; }}
    input[type="text"], input[type="number"], select {{ background: #0f172a; color: #f8fafc; border: 1px solid #334155; border-radius: 5px; padding: 4px 6px; font-size: 12px; width: 100%; }}
    label.chk {{ display: flex; align-items: center; gap: 6px; font-size: 12px; margin: 3px 0; cursor: pointer; }}
    .tab-row {{ display: flex; flex-wrap: wrap; gap: 6px; }}
    #console {{ font-family: ui-monospace, SFMono-Regular, Consolas, monospace; font-size: 11px; background: #020617; border: 1px solid #1e293b; border-radius: 6px; padding: 8px; max-height: 165px; overflow-y: auto; white-space: pre-wrap; color: #cbd5e1; }}
    .pill {{ padding: 2px 7px; border-radius: 999px; font-size: 11px; background: #1e293b; border: 1px solid #334155; }}
    .ok {{ color: #34d399; }} .err {{ color: #f87171; }}
  </style>
</head>
<body>
  <aside id="sidebar">
    <div>
      <h1>GUMA 9-Layer Map Studio</h1>
      <div class="sub" id="meta-sub">Loading map...</div>
    </div>

    <div class="card" id="floor-card" style="display:none;">
      <h2>Floors</h2>
      <div class="tab-row" id="floor-tabs"></div>
    </div>

    <div class="card">
      <h2>Drawing &amp; Edit Tools</h2>
      <div class="btn-grid" id="tool-btns">
        <button data-tool="pan" class="active">Pan / Inspect</button>
        <button data-tool="fence">Draw L5 Fence</button>
        <button data-tool="obstacle">Draw L4 Obstacle</button>
        <button data-tool="zone">Draw L6 Zone</button>
        <button data-tool="waypoint">Place L8 Waypoint</button>
        <button data-tool="route_pick">Pick Route S/G</button>
      </div>
      <div class="row" style="margin-top:8px;">
        <input type="text" id="feature-label" placeholder="Optional label / waypoint ID" />
      </div>
      <div class="btn-grid">
        <button id="btn-finish-poly" class="primary">Finish Polygon</button>
        <button id="btn-cancel-poly">Cancel Draft</button>
        <button id="btn-undo" class="danger">Undo Last Edit</button>
        <button id="btn-fit">Reset View</button>
      </div>
    </div>

    <div class="card">
      <h2>Live Multi-Floor A* Planner</h2>
      <div class="row">
        <label style="width:52px;">Start</label>
        <input type="text" id="rt-start" placeholder="WP_ID or x,y" />
      </div>
      <div class="row">
        <label style="width:52px;">Goal</label>
        <input type="text" id="rt-goal" placeholder="WP_ID or x,y" />
      </div>
      <div class="row">
        <select id="rt-platform">
          <option value="quadruped">quadruped (Go2/B2/As2)</option>
          <option value="humanoid">humanoid (G1/H2-X/R1)</option>
          <option value="wheeled">wheeled (Go2-W/As2-W)</option>
        </select>
        <input type="number" id="rt-clearance" value="0.35" step="0.05" min="0" max="2" style="width:78px;" title="Robot radius (m)" />
      </div>
      <label class="chk"><input type="checkbox" id="rt-nostairs" /> Elevator only (--no-stairs)</label>
      <div class="btn-grid" style="margin-top:6px;">
        <button id="btn-route" class="primary">Plan Live A*</button>
        <button id="btn-clear-route">Clear Route</button>
      </div>
    </div>

    <div class="card">
      <h2>Save &amp; ROS 2 Nav2 Export</h2>
      <div class="row">
        <label style="width:86px;">Mask res (m)</label>
        <input type="number" id="nav2-res" value="0.05" step="0.01" min="0.01" max="1.0" />
      </div>
      <label class="chk"><input type="checkbox" id="nav2-inc-obs" /> Include L4 obstacles in keepout mask</label>
      <div class="btn-grid" style="margin-top:6px;">
        <button id="btn-validate">Validate Map</button>
        <button id="btn-save" class="primary">Save JSON</button>
      </div>
      <button id="btn-export-nav2" class="warn" style="width:100%;margin-top:6px;">Export Nav2 Keepout (.pgm/.yaml) + Waypoints</button>
    </div>

    <div class="card">
      <h2>Layer Visibility</h2>
      <div id="layer-toggles"></div>
    </div>

    <div id="console">Ready.</div>
  </aside>

  <main id="main">
    <div id="topbar">
      <span class="pill" id="mode-pill">Tool: Pan / Inspect</span>
      <span class="pill" id="cursor-pill">Cursor: (0.00, 0.00) m</span>
      <span class="pill" id="stats-pill">Loading...</span>
    </div>
    <canvas id="canvas"></canvas>
  </main>

  <script id="guma-editor-boot" type="application/json">{boot_json}</script>
  <script>
    const BOOT = JSON.parse(document.getElementById("guma-editor-boot").textContent);
    const canvas = document.getElementById("canvas");
    const ctx = canvas.getContext("2d");
    const logEl = document.getElementById("console");
    const modePill = document.getElementById("mode-pill");
    const cursorPill = document.getElementById("cursor-pill");
    const statsPill = document.getElementById("stats-pill");

    const safeStr = (v) => (typeof v === "string" ? v : (typeof v === "number" || typeof v === "boolean" ? String(v) : ""));
    function logMsg(msg, isErr) {{
      logEl.textContent = msg;
      logEl.className = isErr ? "err" : "ok";
    }}

    let MAP_DOC = null;
    let MAP_REV = 0;
    let ACTIVE_FLOOR_IDX = 0;
    let CURRENT_ROUTE = null;
    let TOOL = "pan";
    let DRAFT_PTS = [];
    let PICK_STAGE = 0;
    let UNDO_STACK = [];
    let VIEW = {{ scale: 25, ox: 40, oy: 40 }};
    let DRAGGING = false;
    let DRAG_LAST = [0, 0];

    const VIS = {{
      L1: true, L4: true, L5: true, L6: true, L7: true, L8: true, PORTALS: true, ROUTE: true
    }};
    const LAYER_META = [
      ["L1", "L1 Point Cloud / Occupancy"],
      ["L4", "L4 Static Obstacles"],
      ["L5", "L5 Electronic Keepout Fences"],
      ["L6", "L6 Semantic Zones"],
      ["L7", "L7 Road Graph"],
      ["L8", "L8 Waypoints"],
      ["PORTALS", "Cross-Floor Portals"],
      ["ROUTE", "Planned A* Route"],
    ];

    const togglesHost = document.getElementById("layer-toggles");
    LAYER_META.forEach(([k, lbl]) => {{
      const lab = document.createElement("label");
      lab.className = "chk";
      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = VIS[k];
      cb.onchange = () => {{ VIS[k] = cb.checked; render(); }};
      lab.appendChild(cb);
      lab.appendChild(document.createTextNode(" " + lbl));
      togglesHost.appendChild(lab);
    }});

    function getFloors() {{
      if (!MAP_DOC) return [];
      if (Array.isArray(MAP_DOC.floors)) return MAP_DOC.floors;
      return [{{
        floor_id: "F1",
        name: safeStr(MAP_DOC.map_id || "Floor 1"),
        elevation_z_m: (MAP_DOC.layers && MAP_DOC.layers.L2_elevation_grid && MAP_DOC.layers.L2_elevation_grid.flat_floor_z_m) || 0,
        bounds_m: MAP_DOC.bounds_m,
        layers: MAP_DOC.layers,
      }}];
    }}

    function currentFloor() {{
      const fls = getFloors();
      if (ACTIVE_FLOOR_IDX >= fls.length) ACTIVE_FLOOR_IDX = 0;
      return fls[ACTIVE_FLOOR_IDX];
    }}

    function pushUndo() {{
      UNDO_STACK.push(JSON.stringify(MAP_DOC));
      if (UNDO_STACK.length > 40) UNDO_STACK.shift();
    }}

    function fitView() {{
      const fl = currentFloor();
      if (!fl) return;
      const b = fl.bounds_m;
      const w = canvas.clientWidth || 800;
      const h = canvas.clientHeight || 600;
      const spanX = Math.max(1e-3, b.x_max - b.x_min);
      const spanY = Math.max(1e-3, b.y_max - b.y_min);
      const pad = 48;
      VIEW.scale = Math.min((w - pad * 2) / spanX, (h - pad * 2) / spanY);
      VIEW.ox = (w - spanX * VIEW.scale) / 2 - b.x_min * VIEW.scale;
      VIEW.oy = (h + spanY * VIEW.scale) / 2 + b.y_min * VIEW.scale;
      render();
    }}

    function worldToScreen(wx, wy) {{
      return [VIEW.ox + wx * VIEW.scale, VIEW.oy - wy * VIEW.scale];
    }}
    function screenToWorld(sx, sy) {{
      return [(sx - VIEW.ox) / VIEW.scale, (VIEW.oy - sy) / VIEW.scale];
    }}

    function renderFloorTabs() {{
      const fls = getFloors();
      const card = document.getElementById("floor-card");
      const host = document.getElementById("floor-tabs");
      host.textContent = "";
      if (fls.length <= 1) {{ card.style.display = "none"; return; }}
      card.style.display = "block";
      fls.forEach((fl, idx) => {{
        const b = document.createElement("button");
        b.textContent = safeStr(fl.floor_id) + " (z=" + safeStr(fl.elevation_z_m) + "m)";
        if (idx === ACTIVE_FLOOR_IDX) b.className = "active";
        b.onclick = () => {{ ACTIVE_FLOOR_IDX = idx; DRAFT_PTS = []; renderFloorTabs(); fitView(); }};
        host.appendChild(b);
      }});
    }}

    function updateStats() {{
      const fl = currentFloor();
      if (!fl) return;
      const L = fl.layers;
      const nObs = (L.L4_static_obstacles.obstacles || []).length;
      const nFen = (L.L5_electronic_fences.fences || []).length;
      const nZon = (L.L6_semantic_zones.zones || []).length;
      const nWps = (L.L8_waypoints_docking.waypoints || []).length;
      statsPill.textContent = `${{safeStr(fl.floor_id)}} | L4:${{nObs}} L5:${{nFen}} L6:${{nZon}} L8:${{nWps}}`;
    }}

    function drawPoly(pts, fill, stroke, dash) {{
      if (!Array.isArray(pts) || pts.length < 3) return;
      ctx.save();
      ctx.beginPath();
      pts.forEach((p, idx) => {{
        const [sx, sy] = worldToScreen(p[0], p[1]);
        if (idx === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      }});
      ctx.closePath();
      ctx.fillStyle = fill; ctx.fill();
      ctx.strokeStyle = stroke; ctx.lineWidth = 2;
      if (dash) ctx.setLineDash(dash);
      ctx.stroke();
      ctx.restore();
    }}

    function render() {{
      const dpr = window.devicePixelRatio || 1;
      const w = canvas.clientWidth || 800;
      const h = canvas.clientHeight || 600;
      if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {{
        canvas.width = Math.floor(w * dpr);
        canvas.height = Math.floor(h * dpr);
      }}
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      const fl = currentFloor();
      if (!fl) return;
      updateStats();
      const b = fl.bounds_m;
      const L = fl.layers;

      // Bounds box
      const [bx0, by1] = worldToScreen(b.x_min, b.y_min);
      const [bx1, by0] = worldToScreen(b.x_max, b.y_max);
      ctx.strokeStyle = "#334155";
      ctx.lineWidth = 1.5;
      ctx.strokeRect(bx0, by0, bx1 - bx0, by1 - by0);

      // L6 Semantic Zones
      if (VIS.L6) {{
        (L.L6_semantic_zones.zones || []).forEach((z) => {{
          drawPoly(z.polygon, "rgba(16,185,129,0.16)", "#10b981");
          if (z.polygon && z.polygon.length) {{
            const cx = z.polygon.reduce((a, p) => a + p[0], 0) / z.polygon.length;
            const cy = z.polygon.reduce((a, p) => a + p[1], 0) / z.polygon.length;
            const [sx, sy] = worldToScreen(cx, cy);
            ctx.fillStyle = "#6ee7b7"; ctx.font = "11px sans-serif";
            ctx.fillText(safeStr(z.label || z.id), sx - 20, sy);
          }}
        }});
      }}

      // L1 Point cloud / occupancy pixels
      if (VIS.L1) {{
        ctx.fillStyle = "rgba(148,163,184,0.85)";
        const pts = L.L1_pointcloud_2d.points || [];
        const r = Math.max(1.5, Math.min(3.5, VIEW.scale * 0.04));
        for (let i = 0; i < pts.length; i++) {{
          const [sx, sy] = worldToScreen(pts[i][0], pts[i][1]);
          ctx.fillRect(sx - r / 2, sy - r / 2, r, r);
        }}
      }}

      // L4 Static Obstacles
      if (VIS.L4) {{
        (L.L4_static_obstacles.obstacles || []).forEach((o) => {{
          drawPoly(o.polygon, "rgba(100,116,139,0.55)", "#cbd5e1");
        }});
      }}

      // L5 Electronic Keepout Fences
      if (VIS.L5) {{
        (L.L5_electronic_fences.fences || []).forEach((f) => {{
          drawPoly(f.polygon, "rgba(239,68,68,0.28)", "#ef4444", [6, 4]);
        }});
      }}

      // L7 Road Graph
      if (VIS.L7 && L.L7_road_graph) {{
        const nmap = Object.create(null);
        (L.L7_road_graph.nodes || []).forEach((n) => {{ if (n && typeof n.id === "string") nmap[n.id] = n; }});
        ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 1.5;
        (L.L7_road_graph.edges || []).forEach((e) => {{
          const a = nmap[e.from], c = nmap[e.to];
          if (a && c) {{
            const [x1, y1] = worldToScreen(a.x, a.y);
            const [x2, y2] = worldToScreen(c.x, c.y);
            ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
          }}
        }});
      }}

      // Cross-floor portals
      if (VIS.PORTALS && Array.isArray(MAP_DOC.floor_transitions)) {{
        MAP_DOC.floor_transitions.forEach((tr) => {{
          const drawP = (xy, txt) => {{
            const [sx, sy] = worldToScreen(xy[0], xy[1]);
            ctx.fillStyle = tr.kind === "elevator" ? "#f59e0b" : "#a855f7";
            ctx.fillRect(sx - 6, sy - 6, 12, 12);
            ctx.fillStyle = "#fde68a"; ctx.font = "bold 11px monospace";
            ctx.fillText(txt, sx + 9, sy + 4);
          }};
          if (tr.from_floor === fl.floor_id) drawP(tr.from_xy, safeStr(tr.id) + "->" + safeStr(tr.to_floor));
          if (tr.to_floor === fl.floor_id) drawP(tr.to_xy, safeStr(tr.id) + "<-" + safeStr(tr.from_floor));
        }});
      }}

      // L8 Waypoints
      if (VIS.L8) {{
        (L.L8_waypoints_docking.waypoints || []).forEach((wp) => {{
          const [sx, sy] = worldToScreen(wp.x, wp.y);
          ctx.fillStyle = "#fbbf24";
          ctx.beginPath(); ctx.arc(sx, sy, 5, 0, Math.PI * 2); ctx.fill();
          ctx.fillStyle = "#f8fafc"; ctx.font = "11px monospace";
          ctx.fillText(safeStr(wp.id), sx + 8, sy + 4);
        }});
      }}

      // Planned Route
      if (VIS.ROUTE && CURRENT_ROUTE && CURRENT_ROUTE.passed && Array.isArray(CURRENT_ROUTE.waypoints)) {{
        const wps = CURRENT_ROUTE.waypoints;
        const segs = CURRENT_ROUTE.segments || [];
        ctx.save();
        ctx.strokeStyle = "#22d3ee"; ctx.lineWidth = 4; ctx.lineCap = "round";
        segs.forEach((s) => {{
          if (s.mode !== "walk" || s.floor_id !== fl.floor_id) return;
          const u = wps[s.from_seq], v = wps[s.to_seq];
          if (!u || !v) return;
          const [x1, y1] = worldToScreen(u.x, u.y);
          const [x2, y2] = worldToScreen(v.x, v.y);
          ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
        }});
        wps.forEach((wp) => {{
          if (wp.floor_id !== fl.floor_id) return;
          const [sx, sy] = worldToScreen(wp.x, wp.y);
          ctx.fillStyle = wp.kind === "start" ? "#10b981" : (wp.kind === "goal" ? "#f43f5e" : "#22d3ee");
          ctx.beginPath(); ctx.arc(sx, sy, (wp.kind === "start" || wp.kind === "goal") ? 7 : 4, 0, Math.PI * 2); ctx.fill();
        }});
        ctx.restore();
      }}

      // Active polygon draft
      if (DRAFT_PTS.length > 0) {{
        ctx.save();
        ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 2; ctx.setLineDash([4, 4]);
        ctx.beginPath();
        DRAFT_PTS.forEach((p, idx) => {{
          const [sx, sy] = worldToScreen(p[0], p[1]);
          if (idx === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
        }});
        ctx.stroke();
        DRAFT_PTS.forEach((p) => {{
          const [sx, sy] = worldToScreen(p[0], p[1]);
          ctx.fillStyle = "#38bdf8"; ctx.beginPath(); ctx.arc(sx, sy, 4, 0, Math.PI * 2); ctx.fill();
        }});
        ctx.restore();
      }}
    }}

    function finishPolygon() {{
      if (DRAFT_PTS.length < 3) {{ logMsg("Need at least 3 vertices to close a polygon.", true); return; }}
      const fl = currentFloor();
      pushUndo();
      const customLbl = document.getElementById("feature-label").value.trim();
      const rounded = DRAFT_PTS.map((p) => [Number(p[0].toFixed(4)), Number(p[1].toFixed(4))]);
      if (TOOL === "fence") {{
        const list = fl.layers.L5_electronic_fences.fences;
        const id = customLbl || ("FENCE_" + (list.length + 1));
        list.push({{ id, kind: "keepout", polygon: rounded }});
        logMsg("Added L5 keepout fence '" + id + "' (" + rounded.length + " vertices).", false);
      }} else if (TOOL === "obstacle") {{
        const list = fl.layers.L4_static_obstacles.obstacles;
        const id = customLbl || ("OBS_" + (list.length + 1));
        list.push({{ id, polygon: rounded }});
        logMsg("Added L4 static obstacle '" + id + "' (" + rounded.length + " vertices).", false);
      }} else if (TOOL === "zone") {{
        const list = fl.layers.L6_semantic_zones.zones;
        const id = customLbl || ("ZONE_" + (list.length + 1));
        list.push({{ id, label: customLbl || id, polygon: rounded }});
        logMsg("Added L6 semantic zone '" + id + "' (" + rounded.length + " vertices).", false);
      }}
      DRAFT_PTS = [];
      CURRENT_ROUTE = null;
      MAP_REV += 1;
      render();
    }}

    document.querySelectorAll("#tool-btns button").forEach((btn) => {{
      btn.onclick = () => {{
        TOOL = btn.dataset.tool;
        DRAFT_PTS = [];
        document.querySelectorAll("#tool-btns button").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        modePill.textContent = "Tool: " + btn.textContent;
        render();
      }};
    }});

    canvas.addEventListener("mousedown", (e) => {{
      const rect = canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
      if (TOOL === "pan") {{
        DRAGGING = true; DRAG_LAST = [sx, sy]; return;
      }}
      const [wx, wy] = screenToWorld(sx, sy);
      const rx = Number(wx.toFixed(3)), ry = Number(wy.toFixed(3));
      if (TOOL === "fence" || TOOL === "obstacle" || TOOL === "zone") {{
        if (e.detail >= 2) return;
        if (DRAFT_PTS.length > 0) {{
          const prev = DRAFT_PTS[DRAFT_PTS.length - 1];
          if (Math.hypot(rx - prev[0], ry - prev[1]) < 1e-4) return;
        }}
        DRAFT_PTS.push([rx, ry]);
        render();
      }} else if (TOOL === "waypoint") {{
        const fl = currentFloor();
        pushUndo();
        const list = fl.layers.L8_waypoints_docking.waypoints;
        const customLbl = document.getElementById("feature-label").value.trim().replace(/,/g, "_");
        const id = customLbl || ("WP_" + safeStr(fl.floor_id) + "_" + (list.length + 1));
        list.push({{ id, x: rx, y: ry, yaw_rad: 0.0 }});
        CURRENT_ROUTE = null;
        MAP_REV += 1;
        logMsg("Placed L8 waypoint '" + id + "' at (" + rx + ", " + ry + ").", false);
        render();
      }} else if (TOOL === "route_pick") {{
        if (PICK_STAGE === 0) {{
          document.getElementById("rt-start").value = rx + "," + ry;
          PICK_STAGE = 1;
          logMsg("Picked route START=(" + rx + ", " + ry + "). Click GOAL next.", false);
        }} else {{
          document.getElementById("rt-goal").value = rx + "," + ry;
          PICK_STAGE = 0;
          logMsg("Picked route GOAL=(" + rx + ", " + ry + "). Click 'Plan Live A*'.", false);
        }}
      }}
    }});

    canvas.addEventListener("dblclick", () => {{
      if (TOOL === "fence" || TOOL === "obstacle" || TOOL === "zone") finishPolygon();
    }});
    window.addEventListener("mousemove", (e) => {{
      const rect = canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
      if (sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height) {{
        const [wx, wy] = screenToWorld(sx, sy);
        cursorPill.textContent = "Cursor: (" + wx.toFixed(2) + ", " + wy.toFixed(2) + ") m";
      }}
      if (DRAGGING) {{
        VIEW.ox += (sx - DRAG_LAST[0]);
        VIEW.oy += (sy - DRAG_LAST[1]);
        DRAG_LAST = [sx, sy];
        render();
      }}
    }});
    window.addEventListener("mouseup", () => {{ DRAGGING = false; }});
    canvas.addEventListener("wheel", (e) => {{
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
      const [wx, wy] = screenToWorld(sx, sy);
      const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
      VIEW.scale = Math.max(2, Math.min(400, VIEW.scale * factor));
      VIEW.ox = sx - wx * VIEW.scale;
      VIEW.oy = sy + wy * VIEW.scale;
      render();
    }}, {{ passive: false }});

    window.addEventListener("keydown", (e) => {{
      if (e.key === "Enter" && DRAFT_PTS.length >= 3) finishPolygon();
      if (e.key === "Escape") {{ DRAFT_PTS = []; render(); }}
    }});

    document.getElementById("btn-finish-poly").onclick = finishPolygon;
    document.getElementById("btn-cancel-poly").onclick = () => {{ DRAFT_PTS = []; render(); }};
    document.getElementById("btn-undo").onclick = () => {{
      if (!UNDO_STACK.length) {{ logMsg("Nothing to undo.", true); return; }}
      MAP_DOC = JSON.parse(UNDO_STACK.pop());
      CURRENT_ROUTE = null;
      MAP_REV += 1;
      renderFloorTabs();
      render();
      logMsg("Undid last edit.", false);
    }};
    document.getElementById("btn-fit").onclick = fitView;
    document.getElementById("btn-clear-route").onclick = () => {{ CURRENT_ROUTE = null; render(); }};

    async function apiPost(path, payload) {{
      const resp = await fetch(path, {{
        method: "POST",
        headers: {{ "Content-Type": "application/json", "X-GUMA-Editor-Token": BOOT.token }},
        body: JSON.stringify(payload),
      }});
      const data = await resp.json();
      return {{ status: resp.status, data }};
    }}

    document.getElementById("btn-validate").onclick = async () => {{
      const {{ data }} = await apiPost("/api/validate", {{ doc: MAP_DOC }});
      logMsg(data.passed ? "VALID MAP: 0 errors." : "VALIDATION FAILED:\\n" + (data.errors || []).join("\\n"), !data.passed);
    }};

    document.getElementById("btn-route").onclick = async () => {{
      const fl = currentFloor();
      const start = document.getElementById("rt-start").value.trim();
      const goal = document.getElementById("rt-goal").value.trim();
      if (!start || !goal) {{ logMsg("Enter Start & Goal (waypoint ID or x,y) or use 'Pick Route S/G'.", true); return; }}
      const isMulti = Array.isArray(MAP_DOC.floors) && MAP_DOC.floors.length > 1;
      const rawCl = parseFloat(document.getElementById("rt-clearance").value);
      const reqRev = MAP_REV;
      const payload = {{
        doc: MAP_DOC,
        start,
        goal,
        start_floor: (isMulti && start.includes(",")) ? fl.floor_id : null,
        goal_floor: (isMulti && goal.includes(",")) ? fl.floor_id : null,
        robot_platform: document.getElementById("rt-platform").value,
        robot_radius_m: Number.isFinite(rawCl) ? rawCl : 0.35,
        allow_stairs: !document.getElementById("rt-nostairs").checked,
      }};
      const {{ data }} = await apiPost("/api/route", payload);
      if (reqRev !== MAP_REV) return;
      if (data.passed) {{
        CURRENT_ROUTE = data;
        render();
        const s = data.summary;
        logMsg(`ROUTE OK: dist=${{s.total_distance_m}}m cost=${{s.total_cost_m}}m floors=${{(s.floors_traversed || []).join("->")}}`, false);
      }} else {{
        CURRENT_ROUTE = null;
        render();
        logMsg("ROUTE FAILED:\\n" + (data.errors || []).join("\\n"), true);
      }}
    }};

    document.getElementById("btn-save").onclick = async () => {{
      const {{ data }} = await apiPost("/api/save", {{ doc: MAP_DOC }});
      logMsg(data.passed ? ("SAVED: " + safeStr(data.save_path)) : ("SAVE REJECTED:\\n" + (data.errors || []).join("\\n")), !data.passed);
    }};

    document.getElementById("btn-export-nav2").onclick = async () => {{
      const fl = currentFloor();
      const rawRes = parseFloat(document.getElementById("nav2-res").value);
      const {{ data }} = await apiPost("/api/export/nav2", {{
        doc: MAP_DOC,
        floor_id: fl.floor_id,
        resolution_m: Number.isFinite(rawRes) ? rawRes : 0.05,
        include_obstacles: document.getElementById("nav2-inc-obs").checked,
        route_doc: (CURRENT_ROUTE && CURRENT_ROUTE.passed) ? CURRENT_ROUTE : null,
      }});
      if (data.passed) {{
        logMsg(`NAV2 EXPORT OK (${{data.width_px}}x${{data.height_px}}px, keepout=${{data.keepout_pixels}}px):\\n` +
          Object.values(data.outputs || {{}}).join("\\n"), false);
      }} else {{
        logMsg("NAV2 EXPORT FAILED:\\n" + (data.errors || []).join("\\n"), true);
      }}
    }};

    async function boot() {{
      const resp = await fetch("/api/map");
      const data = await resp.json();
      MAP_DOC = data.doc;
      document.getElementById("meta-sub").textContent = "Source: " + safeStr(BOOT.source_name) + " -> Save: " + safeStr(BOOT.save_name);
      const fl = currentFloor();
      const wps = (fl && fl.layers && fl.layers.L8_waypoints_docking && fl.layers.L8_waypoints_docking.waypoints) || [];
      if (wps.length >= 2) {{
        document.getElementById("rt-start").value = safeStr(wps[0].id);
        document.getElementById("rt-goal").value = safeStr(wps[wps.length - 1].id);
      }}
      renderFloorTabs();
      fitView();
      logMsg("Loaded '" + safeStr(MAP_DOC.map_id) + "'. Draw L5 fences or click 'Plan Live A*'.", false);
    }}
    window.addEventListener("resize", render);
    boot();
  </script>
</body>
</html>
"""


class SemanticMapEditorServer(ThreadingHTTPServer):
    allow_reuse_address = True

    def __init__(
        self,
        server_address: Tuple[str, int],
        *,
        source_path: Path,
        save_path: Path,
        export_dir: Path,
        initial_doc: Dict[str, Any],
        protected_paths: Optional[Tuple[Path, ...]] = None,
    ) -> None:
        bind_host = str(server_address[0]).strip().lower()
        if bind_host not in _LOOPBACK_HOSTS:
            raise ValueError(
                f"Refusing non-loopback bind host {bind_host!r}; editor must bind to loopback (127.0.0.1, localhost, or ::1)"
            )
        self.address_family = socket.AF_INET6 if ":" in bind_host else socket.AF_INET
        self.source_path = source_path.resolve()
        self.save_path = save_path.resolve()
        self.export_dir = export_dir.resolve()
        self.protected_paths = tuple(p.resolve() for p in (protected_paths or (self.source_path, self.save_path)))
        self.current_doc: Dict[str, Any] = initial_doc
        self.csrf_token = secrets.token_urlsafe(24)
        self.state_lock = threading.Lock()
        self.editor_html = _render_editor_html(
            self.csrf_token,
            self.source_path.name,
            self.save_path.name,
            str(self.export_dir),
        ).encode("utf-8")
        super().__init__(server_address, _EditorRequestHandler)
        bound_port = self.server_address[1]
        self.allowed_hosts = frozenset(
            {
                f"127.0.0.1:{bound_port}",
                f"localhost:{bound_port}",
                f"[::1]:{bound_port}",
            }
        )
        self.allowed_origins = frozenset({f"http://{h}" for h in self.allowed_hosts})


class _EditorRequestHandler(BaseHTTPRequestHandler):
    server: SemanticMapEditorServer  # type: ignore[assignment]

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _send_json(self, status: int, obj: Any) -> None:
        raw = json.dumps(obj, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _check_host_and_origin(self) -> Optional[str]:
        host_hdr = (self.headers.get("Host") or "").strip().lower()
        if host_hdr not in self.server.allowed_hosts:
            return f"Forbidden: invalid Host header {host_hdr!r}"
        origin_hdr = (self.headers.get("Origin") or "").strip().lower()
        if origin_hdr and origin_hdr not in self.server.allowed_origins:
            return f"Forbidden: invalid Origin header {origin_hdr!r}"
        return None

    def _read_post_json(self) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
        host_err = self._check_host_and_origin()
        if host_err is not None:
            return None, host_err
        got_tok = self.headers.get("X-GUMA-Editor-Token", "")
        if not hmac.compare_digest(got_tok.encode("utf-8"), self.server.csrf_token.encode("utf-8")):
            return None, "Forbidden: missing or invalid X-GUMA-Editor-Token"
        cl_raw = self.headers.get("Content-Length", "")
        try:
            cl = int(cl_raw)
        except ValueError:
            return None, "Missing or invalid Content-Length header"
        if cl < 0 or cl > MAX_JSON_BYTES:
            return None, f"Request body exceeds {MAX_JSON_BYTES} byte limit"
        body_bytes = self.rfile.read(cl)
        try:
            parsed = loads_json_strict(body_bytes.decode("utf-8"))
        except (UnicodeDecodeError, StrictJSONError) as exc:
            return None, str(exc)
        if not isinstance(parsed, dict):
            return None, "Request JSON payload must be an object"
        return parsed, None

    def do_GET(self) -> None:  # noqa: N802
        host_err = self._check_host_and_origin()
        if host_err is not None:
            self._send_json(HTTPStatus.FORBIDDEN, {"passed": False, "errors": [host_err]})
            return
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(self.server.editor_html)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(self.server.editor_html)
            return
        if path == "/api/map":
            with self.server.state_lock:
                doc_snap = self.server.current_doc
                audit = validate_layered_map(doc_snap)
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "passed": audit["passed"],
                        "source_path": str(self.server.source_path),
                        "save_path": str(self.server.save_path),
                        "export_dir": str(self.server.export_dir),
                        "doc": doc_snap,
                        "audit": audit,
                    },
                )
            return
        self._send_json(HTTPStatus.NOT_FOUND, {"passed": False, "errors": [f"Unknown endpoint: {path}"]})

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        payload, err = self._read_post_json()
        if err is not None:
            status = HTTPStatus.FORBIDDEN if err.startswith("Forbidden:") else HTTPStatus.BAD_REQUEST
            self._send_json(status, {"passed": False, "errors": [err]})
            return
        assert payload is not None

        if path == "/api/validate":
            doc = payload.get("doc")
            rep = validate_layered_map(doc) if isinstance(doc, dict) else {"passed": False, "errors": ["Missing 'doc' object"]}
            self._send_json(HTTPStatus.OK if rep.get("passed") else HTTPStatus.UNPROCESSABLE_ENTITY, rep)
            return

        if path == "/api/route":
            doc = payload.get("doc")
            if not isinstance(doc, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"passed": False, "errors": ["Missing 'doc' object"]})
                return
            sf = payload.get("start_floor")
            gf = payload.get("goal_floor")
            if sf is not None and not isinstance(sf, str):
                self._send_json(HTTPStatus.BAD_REQUEST, {"passed": False, "errors": ["start_floor must be a string or null"]})
                return
            if gf is not None and not isinstance(gf, str):
                self._send_json(HTTPStatus.BAD_REQUEST, {"passed": False, "errors": ["goal_floor must be a string or null"]})
                return
            allow_s = payload.get("allow_stairs", True)
            smooth_v = payload.get("smooth", True)
            if not isinstance(allow_s, bool) or not isinstance(smooth_v, bool):
                self._send_json(HTTPStatus.BAD_REQUEST, {"passed": False, "errors": ["allow_stairs and smooth must be booleans"]})
                return
            res = plan_semantic_route(
                doc,
                payload.get("start", ""),
                payload.get("goal", ""),
                start_floor=sf,
                goal_floor=gf,
                grid_resolution_m=payload.get("grid_resolution_m", 0.5),
                robot_radius_m=payload.get("robot_radius_m", 0.35),
                robot_platform=payload.get("robot_platform", "quadruped"),
                allow_stairs=allow_s,
                smooth=smooth_v,
            )
            self._send_json(HTTPStatus.OK if res["passed"] else HTTPStatus.UNPROCESSABLE_ENTITY, res)
            return

        if path == "/api/save":
            doc = payload.get("doc")
            if not isinstance(doc, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"passed": False, "errors": ["Missing 'doc' object"]})
                return
            audit = validate_layered_map(doc)
            if not audit["passed"]:
                self._send_json(HTTPStatus.UNPROCESSABLE_ENTITY, {"passed": False, "errors": audit["errors"]})
                return
            serialized = json.dumps(doc, indent=2, allow_nan=False) + "\n"
            if len(serialized.encode("utf-8")) > MAX_JSON_BYTES:
                self._send_json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {"passed": False, "errors": ["Serialized map exceeds limit"]})
                return
            try:
                with self.server.state_lock:
                    _atomic_write_text(self.server.save_path, serialized)
                    self.server.current_doc = doc
            except OSError as exc:
                self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"passed": False, "errors": [f"Save failed: {exc}"]})
                return
            self._send_json(
                HTTPStatus.OK,
                {
                    "passed": True,
                    "save_path": str(self.server.save_path),
                    "bytes": len(serialized.encode("utf-8")),
                    "audit": audit,
                },
            )
            return

        if path == "/api/export/nav2":
            doc = payload.get("doc")
            if not isinstance(doc, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"passed": False, "errors": ["Missing 'doc' object"]})
                return
            dest_files = {
                (self.server.export_dir / name).resolve()
                for name in ("keepout_mask.pgm", "keepout_mask.yaml", "nav2_keepout_filter_params.yaml", "follow_waypoints.yaml")
            }
            collisions = [str(p) for p in self.server.protected_paths if p in dest_files]
            if collisions:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {"passed": False, "errors": [f"Refusing Nav2 export overwriting source/save file: {collisions}"]},
                )
                return
            try:
                with self.server.state_lock:
                    res = export_nav2_keepout_mask(
                        doc,
                        self.server.export_dir,
                        floor_id=payload.get("floor_id"),
                        resolution_m=payload.get("resolution_m", 0.05),
                        include_obstacles=bool(payload.get("include_obstacles", False)),
                        route_doc=payload.get("route_doc"),
                    )
            except (ROS2IOError, ValueError, OSError) as exc:
                self._send_json(HTTPStatus.UNPROCESSABLE_ENTITY, {"passed": False, "errors": [str(exc)]})
                return
            self._send_json(HTTPStatus.OK, res)
            return

        self._send_json(HTTPStatus.NOT_FOUND, {"passed": False, "errors": [f"Unknown endpoint: {path}"]})


def create_editor_server(
    map_path: Path,
    *,
    host: str = "127.0.0.1",
    port: int = 8765,
    save_path: Optional[Path] = None,
    export_dir: Optional[Path] = None,
    z_min: float = 0.15,
    z_max: float = 1.80,
    voxel_m: float = 0.10,
) -> SemanticMapEditorServer:
    if host.strip().lower() not in _LOOPBACK_HOSTS:
        raise ValueError(f"Refusing non-loopback bind host {host!r}; editor must bind to loopback (127.0.0.1, localhost, or ::1)")
    src_r = Path(map_path).resolve()
    doc, default_save = load_editable_map(src_r, z_min=z_min, z_max=z_max, voxel_m=voxel_m)
    resolved_save = save_path.resolve() if save_path is not None else default_save
    if src_r.suffix.lower() in (".yaml", ".yml", ".pcd") and resolved_save == src_r:
        raise ValueError(f"Refusing to set --save-path equal to non-JSON source file '{src_r}'")
    protected = [src_r, resolved_save]
    if src_r.suffix.lower() in (".yaml", ".yml"):
        from .ros2_io import parse_ros2_map_yaml, resolve_ros2_image_path
        meta = parse_ros2_map_yaml(src_r)
        pgm_r = resolve_ros2_image_path(src_r, meta["image"])
        protected.append(pgm_r)
        if resolved_save == pgm_r:
            raise ValueError(f"Refusing to set --save-path equal to source PGM image '{resolved_save}'")
    resolved_export = export_dir.resolve() if export_dir is not None else (resolved_save.parent / "nav2_export")
    return SemanticMapEditorServer(
        (host, port),
        source_path=src_r,
        save_path=resolved_save,
        export_dir=resolved_export,
        initial_doc=doc,
        protected_paths=tuple(protected),
    )


def serve_editor(
    map_path: Path,
    *,
    host: str = "127.0.0.1",
    port: int = 8765,
    save_path: Optional[Path] = None,
    export_dir: Optional[Path] = None,
    open_browser: bool = True,
    z_min: float = 0.15,
    z_max: float = 1.80,
    voxel_m: float = 0.10,
) -> int:
    srv = create_editor_server(
        map_path,
        host=host,
        port=port,
        save_path=save_path,
        export_dir=export_dir,
        z_min=z_min,
        z_max=z_max,
        voxel_m=voxel_m,
    )
    actual_port = srv.server_address[1]
    host_disp = f"[{host}]" if ":" in host else host
    url = f"http://{host_disp}:{actual_port}/"
    print(
        json.dumps(
            {
                "command": "edit",
                "url": url,
                "source": str(srv.source_path),
                "save_path": str(srv.save_path),
                "export_dir": str(srv.export_dir),
                "status": "listening",
            },
            indent=2,
        ),
        flush=True,
    )
    if open_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0

<!-- JIFUBAO_TOP_DESK:START -->
> **Direct Hardware & Engineering Desk**: WhatsApp [**`+86 199 0379 9558`**](https://wa.me/8619903799558) | [**Direct Quote & Email Desk**](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map) | CN `400-160-6010` / Used `400-110-1606`
> **New Unitree Export & Event Rental (EXW-DDP, custom quote)**: [**goomrobot.com Wholesale Quote**](https://goomrobot.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map) | [**Event Rental**](https://goomrobot.com/en/services/robot-rental.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map) *(H1-2/H2/H2-X research & static display only; stage choreography uses G1/R1)*
> **48-Pt Inspected Used Unitree Export**: [**JiFuBao (`robotandpet.com`) 48-Pt Video Inspection**](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map) | [**Unitree Stock Guide**](https://robotandpet.com/guides/brand-unitree.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map)
> **Custom Dev & Shanghai Showroom**: [**3D Semantic Map & Showroom Nav Dev**](https://www.lllrobots.com/studio.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map) | [**Book Shanghai Showroom Visit**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top_r62&utm_campaign=unitree-layered-semantic-map)

| Quick Spec | Verified Engineering Scope |
|---|---|
| **Target Hardware** | Unitree G1 / Go2 / B2 *(Go2 AIR/PRO lack low-level SDK2; B2/B2-W standard IP67 != B2-Ex)* |
| **Core Stack** | JSON L0-L6 hierarchy + Nav2 YAML export |
| **Local Verification** | `python3 -m unittest discover -s tests` |
<!-- JIFUBAO_TOP_DESK:END -->

<div align="center">

<a href="https://github.com/guma-robots/guma-unitree-devkit">
  <img src="https://img.shields.io/badge/%E2%AD%90_Part_of-GUMA_Unitree_Toolkit_(guma--unitree--devkit)-F59E0B?style=for-the-badge" alt="Part of GUMA Unitree Toolkit">
</a>

<h1>Unitree Layered Semantic Map (<code>v2.0.0</code>)</h1>

<p><strong>Interactive browser 9-layer semantic map editor, ROS 2 <code>.pgm/.yaml</code> &amp; <code>.pcd</code> importer, Nav2 <code>KeepoutFilter</code> mask exporter, and multi-floor A* router — zero external dependencies.</strong></p>

<p>
  <span>🌎 <strong>English</strong></span> |
  <a href="README_zh.md">🇨🇳 简体中文</a>
</p>

<p>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="License"></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python"></a>
  <img src="https://img.shields.io/badge/ROS_2-Nav2_KeepoutFilter_%2B_PCD-16A34A?style=flat-square" alt="ROS 2 Nav2 KeepoutFilter">
  <img src="https://img.shields.io/badge/Unitree-G1%20%7C%20H2--X%20%7C%20Go2%20%7C%20As2--W%20%7C%20B2-0F172A?style=flat-square" alt="Unitree Robots">
  <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-All--in--One_CLI-7C3AED?style=flat-square" alt="GUMA Unitree Toolkit"></a>
</p>

<p>
  <a href="#-live-demos"><strong>Live Demos</strong></a> ·
  <a href="#-quickstart-30-seconds"><strong>Quickstart</strong></a> ·
  <a href="#-whats-new-in-v200"><strong>What's New in v2.0.0</strong></a> ·
  <a href="#-9-layer-semantic-map--multi-floor-a"><strong>9-Layer Map &amp; A*</strong></a> ·
  <a href="#-hardware--data-safety-note"><strong>Safety</strong></a>
</p>

</div>

---


<!-- R46_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_studio_nav_mapping_loop.webp" alt="9-layer semantic SLAM loop 2026"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-layered-semantic-map">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_substation_sim_patrol.webp" alt="Substation patrol semantic navigation 2026"><br><sub><strong>Live Fleet &amp; 48-Pt Used Check</strong> · <a href="https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-layered-semantic-map">JiFuBao 48-Pt Audit</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>git clone https://github.com/guma-robots/unitree-layered-semantic-map.git && cd unitree-layered-semantic-map && python3 -m unittest discover -s tests</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-layered-semantic-map"><strong>Open DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-layered-semantic-map"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-layered-semantic-map"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-layered-semantic-map"><strong>JiFuBao Used Catalog</strong></a></p>
</div>
<!-- R46_2026_VISUAL_HERO:END -->
## 🎬 Live Demos

> Click any preview below to watch the full **1080p HD clip**.

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_semantic_map_studio_1080p.mp4">
        <img src="https://www.lllrobots.com/assets/github-media/gif_semantic_map_studio.gif" width="100%" alt="9-Layer 3D Semantic Map and Live Route Planning">
      </a><br>
      <strong>9-Layer Semantic Map &amp; Live Routing</strong><br>
      <sub>Point clouds, keep-out fences, semantic zones &amp; waypoint paths (click for 1080p)</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_box_carrying_1080p.mp4">
        <img src="https://www.lllrobots.com/assets/github-media/gif_g1_box_carrying.gif" width="100%" alt="Unitree G1 Autonomous Indoor Box Carrying Navigation">
      </a><br>
      <strong>Unitree G1 Indoor Autonomous Navigation</strong><br>
      <sub>End-to-end semantic zone transit &amp; autonomous material handling on real G1 hardware (click for 1080p)</sub>
    </td>
  </tr>
</table>

---

## ⚡ Quickstart (30 Seconds)

Runs out of the box on **Python 3.10+ pure standard library** — no Node.js, no React build, no ROS install required on your workstation:

```bash
# 1. Install the CLI
pip install -e .

# 2. Open the bundled synthetic ROS 2 map_server .yaml/.pgm fixture (or ASCII .pcd / .json) in your browser editor:
#    Draw L5 keepout fences, L4 obstacles, L6 rooms, L8 waypoints -> Plan Live A* -> Export Nav2 mask!
unitree-semantic-map edit --map examples/ros2_office_map.yaml

# 3. Or run headless ROS 2 / PCD import & Nav2 KeepoutFilter export straight from the terminal:
unitree-semantic-map import-ros2 --yaml examples/ros2_office_map.yaml --out lab_semantic.json
unitree-semantic-map import-pcd  --pcd  examples/unitree_mid360_room.pcd --z-min 0.15 --z-max 1.80 --out mid360_map.json
unitree-semantic-map export-nav2 --map examples/synthetic_multifloor_facility_v11.json --floor F1 --out-dir ./nav2_out
```

Plan a collision-free multi-floor A* route (`F1 -> elevator/stairs -> F2`) and export both a standalone offline HTML5 viewer and ROS 2 `FollowWaypoints` YAML:

```bash
unitree-semantic-map route \
  --map examples/synthetic_multifloor_facility_v11.json \
  --from WP_F1_RECEPTION \
  --to WP_F2_LAB_BENCH \
  --platform quadruped \
  --out-json route_demo.json \
  --out-html route_viewer_demo.html \
  --strict

# Export F1 segment of the verified route + L5 fences straight into ROS 2 Nav2:
unitree-semantic-map export-nav2 \
  --map examples/synthetic_multifloor_facility_v11.json \
  --floor F1 \
  --route route_demo.json \
  --out-dir ./nav2_out
```

---

## ✨ What's New in `v2.0.0`

| Feature | Command / Module | What It Solves |
| :--- | :--- | :--- |
| **Interactive Browser Map Editor** | `unitree-semantic-map edit --map ...` (`web_editor.py`) | Local `http.server` + single-file HTML5 Canvas editor (bound to `127.0.0.1` with CSRF token). Pan/zoom, mouse-draw `L5` keepout fences / `L4` obstacles / `L6` semantic zones / `L8` waypoints, run live multi-floor A*, save JSON, and export Nav2 files in one click. |
| **ROS 2 `.pgm` + `.yaml` Importer** | `unitree-semantic-map import-ros2` (`ros2_io.py`) | Imports binary `P5` and ASCII `P2` ROS 2 `map_server` occupancy grids (respecting `origin [x, y, yaw]`, `negate`, `occupied_thresh`, and ROS 2 Y-flip) directly into editable 9-layer semantic maps. |
| **ASCII `.pcd` 3D LiDAR Importer** | `unitree-semantic-map import-pcd` (`ros2_io.py`) | Slices 3D point clouds (e.g., Unitree Livox Mid-360 scans) within `[--z-min, --z-max]` to strip floor/ceiling and voxel-downsamples walls/columns into a 2D navigation map. |
| **ROS 2 Nav2 Exporter** | `unitree-semantic-map export-nav2` (`ros2_io.py`) | Rasterizes `L5` electronic fences (and optional `--include-obstacles`) using exact cell-box intersection to `keepout_mask.pgm` (`0`=keepout, `254`=free) + `keepout_mask.yaml` + properly scoped `nav2_keepout_filter_params.yaml` (launch & lifecycle-activate `filter_mask_server` + `costmap_filter_info_server`) + `follow_waypoints.yaml` (`PoseStamped` with quaternions). |
| **Synthetic ROS 2 & PCD Examples** | `examples/ros2_office_map.{pgm,yaml}`, `examples/unitree_mid360_room.pcd` | Ready-to-run synthetic fixtures in standard ROS 2 `map_server` PGM/YAML and PCL v0.7 ASCII `.pcd` formats shipped in the checkout and sdist. |

---

## 🗺️ 9-Layer Semantic Map & Multi-Floor A*

Every floor follows a clean **9-layer JSON format (`v1.0` single-floor & `v1.1` multi-floor)** so SLAM maps, keepout fences, semantic rooms, and patrol waypoints stay portable across Unitree humanoids and quadrupeds:

| Layers | What They Store | Built-In Capabilities |
| :--- | :--- | :--- |
| **`L1`–`L2`** | 2D SLAM point cloud / occupancy & floor elevation | `.pgm/.yaml` & `.pcd` import, Canvas overlay, multi-story elevation alignment (`>= 0.5 m` per floor) |
| **`L3`–`L4`** | Floorplan transform & static obstacles | Right-handed ENU meters (`ENU_RIGHT_HANDED_METERS`), exact polygon & footprint clearance (`robot_radius_m`) |
| **`L5`–`L6`** | Electronic keepout fences & semantic zones | Hard keepout A* routing, ROS 2 Nav2 `KeepoutFilter` `.pgm` export, labeled room polygons |
| **`L7`–`L9`** | Navigation road graph, waypoints & task notes | Named waypoint routing, `elevator` / `stairs` cross-floor portals (`--no-stairs` & wheeled-on-stairs exclusion), `FollowWaypoints` YAML & offline HTML5 viewer |

---

## 🏗️ System Architecture

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="100%" alt="GUMA Robots Unitree Open-Source Stack Architecture">
</p>

- **Offline 2D Multi-Floor Scope & Target Unitree Workflows**: This open-source package operates purely offline on 2D floor polygons (`ENU_RIGHT_HANDED_METERS`) with scalar floor elevations (`elevation_z_m`) and generic locomotion platform classes (`humanoid`, `quadruped`, `wheeled`) — with no onboard SDK2 hardware drivers or model-specific kinematic checks. It produces standard ROS 2 Nav2 masks/waypoints and verified semantic routes for Unitree humanoid & quadruped workflows (`Unitree G1 EDU`, `H2-X`, `R1`, `Go2 EDU`, `Go2-W`, `As2-W`, `B2`, `B2-Ex`; note that `Unitree As2 AIR / PRO` consumer tiers do not support SDK2 secondary development).
- **Backward-Compatible CLI**: Both `unitree-semantic-map` and `layered-map-cli` commands are installed and support `v1.0` single-floor and `v1.1` multi-floor schemas.

---

## ⚠️ Hardware & Data Safety Note

- Route verification (`safety_verified: true`) checks offline 2D robot-footprint clearance against declared `L4`/`L5` polygons, floor bounds, and transition rules — it does not model 3D headroom, stair riser slopes, elevator door interlocks, or live dynamic obstacles. Always run onboard localization, live obstacle avoidance, and an independent hardware E-stop during physical deployment.
- Exported HTML5 viewers embed the normalized map layers and route JSON locally for offline viewing — do not share HTML exports generated from confidential facility maps. The interactive web editor binds to `127.0.0.1` by default and requires a per-session CSRF token on all write endpoints.

<details>
<summary><strong>Development &amp; Testing</strong></summary>

```bash
# Validate both v1.0 single-floor and v1.1 multi-floor fixtures
unitree-semantic-map validate --map examples/synthetic_showroom_map_v1.json
unitree-semantic-map validate --map examples/synthetic_multifloor_facility_v11.json

# Run the full offline + localhost HTTP E2E test suite
PYTHONPATH=src python3 -IB -W error -m unittest discover -s tests -v
```

- **JSON Schemas**: [`schema/layered_semantic_map_v1.schema.json`](schema/layered_semantic_map_v1.schema.json) and [`schema/layered_semantic_map_v1_1.schema.json`](schema/layered_semantic_map_v1_1.schema.json).
- **Related Repositories**: See the all-in-one [**GUMA Unitree Toolkit (`guma-unitree-devkit`)**](https://github.com/guma-robots/guma-unitree-devkit) and [**Quadruped Inspection Mission (`unitree-quadruped-inspection-mission`)**](https://github.com/guma-robots/unitree-quadruped-inspection-mission).

</details>

## License & Maintainers

Licensed under the **Apache License 2.0** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)).  
Maintained by [GUMA Robots](https://www.lllrobots.com/).

<!-- GUMA-DOCS-CROSSLINK:BEGIN -->
## Field Troubleshooting & Open-Source Companion Docs

- **G1 EDU SDK2 DDS Timeout & Silent `rt/lowstate` Fixes**: https://guma-robots.github.io/docs/g1-edu-sdk2-dds-timeout/
- **Go2 Wi-Fi/AP vs Wired Ethernet SDK2 Routing Conflicts**: https://guma-robots.github.io/docs/go2-wifi-ap-vs-ethernet-sdk2/
- **ROS 2 & CycloneDDS 6-Trap Error Reference**: https://guma-robots.github.io/docs/cyclonedds-errors/
- **48-Point Pre-Owned Unitree Inspection (`NJ-01..NJ-48`)**: https://guma-robots.github.io/docs/48-point-used-inspection/
- **Interactive Developer Hub**: https://guma-robots.github.io/
- **Hugging Face Sim2Real Preflight Bench**: https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench
- **Hardware Quote / Lab Support**: https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_crosslink&utm_campaign=unitree-layered-semantic-map
<!-- GUMA-DOCS-CROSSLINK:END -->

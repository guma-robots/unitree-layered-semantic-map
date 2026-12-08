<div align="center">

<a href="https://github.com/guma-robots/guma-unitree-devkit">
  <img src="https://img.shields.io/badge/%E2%AD%90_Part_of-GUMA_Unitree_Toolkit_(guma--unitree--devkit)-F59E0B?style=for-the-badge" alt="Part of GUMA Unitree Toolkit">
</a>

<h1>Unitree Layered Semantic Map</h1>

<p><strong>9-layer multi-floor semantic maps, A* path planning &amp; interactive HTML5 viewer for Unitree humanoid &amp; quadruped workflows.</strong></p>

<p>
  <span>🌎 <strong>English</strong></span> |
  <a href="README_zh.md">🇨🇳 简体中文</a>
</p>

<p>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="License"></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python"></a>
  <img src="https://img.shields.io/badge/Unitree-G1%20%7C%20H2--X%20%7C%20Go2%20%7C%20As2--W%20%7C%20B2-0F172A?style=flat-square" alt="Unitree Robots">
  <a href="https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map"><img src="https://img.shields.io/badge/3D_Sandbox-Try_Free_Online-16A34A?style=flat-square" alt="3D Sandbox"></a>
  <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-All--in--One_CLI-7C3AED?style=flat-square" alt="GUMA Unitree Toolkit"></a>
</p>

<p>
  <a href="#-live-demos"><strong>Live Demos</strong></a> ·
  <a href="#-quickstart-30-seconds"><strong>Quickstart</strong></a> ·
  <a href="#-9-layer-semantic-map--multi-floor-a"><strong>9-Layer Map &amp; A*</strong></a> ·
  <a href="#-system-architecture"><strong>Architecture</strong></a> ·
  <a href="#-guma-robots-studio-turnkey-fleet-deployment"><strong>GUMA Robots Studio</strong></a>
</p>

</div>

---

## 🎬 Live Demos

> Click any preview below to watch the full **1080p HD clip**.

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_semantic_map_studio_1080p.mp4">
        <img src="https://www.lllrobots.com/assets/github-media/gif_semantic_map_studio.gif" width="100%" alt="9-Layer 3D Semantic Map and Live Route Planning in GUMA Robots Studio">
      </a><br>
      <strong>9-Layer 3D Semantic Map &amp; Live Routing</strong><br>
      <sub>Point clouds, keep-out fences, semantic zones &amp; waypoint paths in GUMA Robots Studio (click for 1080p)</sub>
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

Runs out of the box on Python 3.10+ with pure standard library — no ROS setup or heavy installs required:

```bash
# 1. Install the semantic map CLI
pip install -e .

# 2. Plan a collision-free multi-floor A* route (F1 -> elevator/stairs -> F2) + interactive HTML5 viewer
unitree-semantic-map route \
  --map examples/synthetic_multifloor_facility_v11.json \
  --from WP_F1_RECEPTION \
  --to WP_F2_LAB_BENCH \
  --platform quadruped \
  --out-json route_demo.json \
  --out-html route_viewer_demo.html \
  --strict

# 3. Open route_viewer_demo.html in any browser (works 100% offline with floor tabs & layer toggles)
```

Force elevator-only routing for wheeled platforms (`Unitree Go2-W`, `As2-W`) or disable stairs with `--no-stairs`:

```bash
unitree-semantic-map route \
  --map examples/synthetic_multifloor_facility_v11.json \
  --from WP_F1_DOCK \
  --to WP_F2_LAB_BENCH \
  --platform wheeled \
  --strict
```

---

## 🗺️ 9-Layer Semantic Map & Multi-Floor A*

Every floor follows a clean **9-layer JSON format (`v1.0` single-floor & `v1.1` multi-floor)** so SLAM maps, safety fences, semantic rooms, and fleet waypoints stay portable across Unitree humanoids and quadrupeds:

| Layers | What They Store | Built-In Capabilities (`v1.1.0`) |
| --- | --- | --- |
| **`L1`–`L2`** | 2D SLAM point cloud & floor elevation | Canvas overlay, elevation alignment across multi-story buildings (`>= 0.5 m` per floor) |
| **`L3`–`L4`** | Floorplan transform & static obstacles | Right-handed ENU meters (`ENU_RIGHT_HANDED_METERS`), exact polygon & footprint clearance (`robot_radius_m`) |
| **`L5`–`L6`** | Electronic safety fences & semantic zones | Hard keep-out routing around `L5` fences, room/zone lookup for task scripting |
| **`L7`–`L9`** | Navigation road graph, waypoints & task notes | Named waypoint routing, `elevator` / `stairs` cross-floor transitions (one-way & bidirectional), offline HTML5 viewer |

### ✨ New in `v1.1.0`

- **Multi-Floor Semantic A* Router**: Plans collision-free routes across `F1 -> F2 -> ...` with exact continuous footprint clearance against `L4` obstacles, `L5` electronic fences, and floor boundaries.
- **Platform-Aware Transitions**: Automatically respects `elevator` vs `stairs` portals, one-way access gates, `--no-stairs` policies, and wheeled-robot stair exclusions.
- **Interactive Multi-Floor HTML5 Viewer**: Exports a standalone single-file HTML5 Canvas viewer with floor-switching tabs, 7 layer toggles, one-way/bidirectional portal markers, and directional route arrows.

---

## 🏗️ System Architecture

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="100%" alt="GUMA Robots Unitree Open-Source and Studio Stack Architecture">
</p>

- **Offline 2D Multi-Floor Scope & Target Unitree Workflows**: This open-source package operates purely offline on 2D floor polygons (`ENU_RIGHT_HANDED_METERS`) with scalar floor elevations (`elevation_z_m`) and generic locomotion platform classes (`humanoid`, `quadruped`, `wheeled`) — with no onboard SDK2 hardware drivers or model-specific kinematic checks. It is designed to feed semantic maps and pre-checked routes into Unitree humanoid & quadruped workflows (`Unitree G1 EDU`, `H2-X`, `R1`, `Go2 EDU`, `Go2-W`, `As2-W`, `B2`, `B2-Ex`; note that `Unitree As2 AIR / PRO` consumer tiers do not support SDK2 secondary development). Live 3D Point-LIO SLAM mapping and robot dispatching are provided by GUMA Robots Studio.
- **Backward-Compatible CLI**: Both `unitree-semantic-map` and `layered-map-cli` commands are included, supporting both `v1.0` single-floor (`examples/synthetic_showroom_map_v1.json`) and `v1.1` multi-floor (`examples/synthetic_multifloor_facility_v11.json`) maps.

---

## 🚀 GUMA Robots Studio (Turnkey Fleet Deployment)

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/studio_ui_showcase.png" width="100%" alt="GUMA Robots Studio and GUMA Motion Studio Interface">
</p>

Need multi-robot live dispatching, Point-LIO map authoring, or genuine Unitree complete robots?

- **Try the Zero-Login 3D Sandbox**: [GUMA Robots Studio 3D Demo](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map)
- **Complete-Robot Quotes (Written Quote Within 1 Business Day, EXW / FOB / DDP)**: [Request a Quote](https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map#rfq-form)
- **Shanghai Experience Center**: [Book a Live Demo](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map) (1F, Bldg 3, Zone B, Lane 188 Yizhou Rd, Shanghai)
- **Direct Desk**: WhatsApp [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-layered-semantic-map%20on%20GitHub%20and%20would%20like%20a%20GUMA%20Robots%20Studio%20demo%20and%20Unitree%20quote.) · Hotline `+86 400-160-6010`

---

## ⚠️ Hardware & Data Safety Note

- Route verification (`safety_verified: true`) checks offline 2D robot-footprint clearance against declared `L4`/`L5` polygons, floor bounds, and transition rules — it does not model 3D headroom, stair riser slopes, elevator door interlocks, or live dynamic obstacles. Always run onboard localization, live obstacle avoidance, and an independent hardware E-stop during physical deployment.
- Exported HTML5 viewers embed the normalized map layers and route JSON locally for offline viewing — do not share HTML exports generated from confidential facility maps.

<details>
<summary><strong>Development &amp; Testing</strong></summary>

```bash
# Validate both v1.0 single-floor and v1.1 multi-floor fixtures
unitree-semantic-map validate --map examples/synthetic_showroom_map_v1.json
unitree-semantic-map validate --map examples/synthetic_multifloor_facility_v11.json

# Run the full offline unit test suite
PYTHONPATH=src python3 -IB -W error -m unittest discover -s tests -v
```

- **JSON Schemas**: [`schema/layered_semantic_map_v1.schema.json`](schema/layered_semantic_map_v1.schema.json) and [`schema/layered_semantic_map_v1_1.schema.json`](schema/layered_semantic_map_v1_1.schema.json).
- **Related Ecosystem**: See the all-in-one [**GUMA Unitree Toolkit (`guma-unitree-devkit`)**](https://github.com/guma-robots/guma-unitree-devkit) and [**Quadruped Inspection Mission (`unitree-quadruped-inspection-mission`)**](https://github.com/guma-robots/unitree-quadruped-inspection-mission).

</details>

## License

Licensed under the **Apache License 2.0** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Optional commercial software and complete-robot bundle terms are described in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).

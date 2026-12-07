# Unitree Open 9-Layer Semantic Map Standard & Viewer (`v1.0.0`)

This repository directly defines the **Open 9-Layer Semantic Map Specification (`v1.0`)**, a fail-closed Python geometric validator, and a zero-dependency browser HTML5 read-only viewer for **Unitree G1 EDU, Go2 EDU, B2, and As2 EDU** autonomous navigation in 2026. Maintained by **GUMA Robots** (Shanghai)—builders of **GUMA Robots Studio** and **GUMA Motion Studio**—this Apache-2.0 package ships **19 passing offline unit tests**, explicit `L1`–`L9` object schemas, and a 100% synthetic `30m x 20m` showroom fixture validating waypoints and road-graph edges against keep-out electronic fences.

## 1. Architecture, Safety Gate & Scope Diagrams

![Open 9-Layer Semantic Map Specification and Viewer Pipeline](docs/arch_pipeline.svg)

![Fail-Closed Safety and Pre-Flight Boundary](docs/safety_gate_flow.svg)

![Open-Source Scope vs Commercial Studio Products](docs/opencore_scope.svg)

## 2. Open 9-Layer Semantic Map Schema (`L1`–`L9`)

| Layer | Purpose | Open-Source Scope (`Apache-2.0` — This Repo) | Optional Commercial `GUMA Robots Studio` (`Pro` / `Enterprise`) |
| --- | --- | --- | --- |
| **`L1`–`L2`** | 2D point cloud & floor elevation metadata | Strict finite `[x, y]` validation, `L1` Canvas overlay & `L2` metadata display | Commercial multi-session Point-LIO mapping workflows |
| **`L3`–`L4`** | Floorplan alignment metadata & static obstacles | `ENU_RIGHT_HANDED_METERS` contract, `L3` metadata display & `L4` Canvas obstacle overlay | Captured CAD/PDF floorplan alignment tooling (`3.4 mm` residual in recorded console demo) |
| **`L5`–`L6`** | Electronic safety fences & semantic zones | Non-zero-area polygon audit, waypoint-in-fence & road-edge-vs-fence checks, `L5`/`L6` overlays | 6 electronic geofence configuration tools shown in recorded console demos |
| **`L7`–`L9`** | Navigation road graph, waypoints & task annotations | Node/edge integrity, `L7`/`L8`/`L9` Canvas overlays & standalone offline HTML export | Multi-robot fleet scheduling, timeline orchestration & engineering SLA |

## 3. Quick Usage (Zero External Dependencies)

```bash
# 1. Run all 19 deterministic offline unit tests
python3 -m unittest discover -s tests -v

# 2. Validate the synthetic 9-layer showroom map fail-closed (exit 1 on schema/fence/graph defect)
PYTHONPATH=src python3 -m layered_semantic_map.cli validate --map examples/synthetic_showroom_map_v1.json

# 3. Export a standalone zero-dependency HTML5 viewer (renders all 7 visual overlays + L2/L3 metadata)
PYTHONPATH=src python3 -m layered_semantic_map.cli export-html --map examples/synthetic_showroom_map_v1.json --out viewer_demo.html
```

## 4. Open-Source Viewer vs. Optional Commercial `GUMA Robots Studio`

- **Open-Source (`Apache-2.0`)**: Governs all schema, validator, and read-only HTML viewer code in this repository, including commercial use under Apache-2.0 terms. Validates finite geometry, non-null `L1`–`L9` layers, non-zero-area fences, waypoint containment, and road-edge crossings offline.

- **Optional Commercial `GUMA Robots Studio`**: Separate commercial fleet console software and support services by **GUMA Robots** (Shanghai). Inspect the browser 3D sandbox with zero signup: **<https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map>**

## 5. Complete-Robot Quotes, Experience Center & Direct Desk

- **Unitree Complete-Robot Orders & Written Terms**: Qualified complete Unitree robot orders (`Unitree G1 EDU`, `H2`, `R1`, `Go2 EDU`, `As2 EDU`, `B2`) may include complimentary Pro single-robot entitlements under approved written order terms—see [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).

- **Written Quote Within 1 Business Day (EXW / FOB / DDP)**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map#rfq-form>

- **Unitree Robotics Experience Center Shanghai**: <https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-layered-semantic-map> (1F, Bldg 3, Zone B, Lane 188 Yizhou Rd, Shanghai)

- **Overseas WhatsApp Business**: [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-layered-semantic-map%20on%20GitHub%20and%20would%20like%20a%20GUMA%20Robots%20Studio%20demo%20and%20Unitree%20quote.) · **Hotline**: `+86 400-160-6010`

## 6. License

All schemas, validator code, read-only HTML viewer, synthetic fixture, documentation, and original SVG diagrams (`docs/*.svg`) in this repository are licensed under the **Apache License 2.0** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Separate commercial software and hardware bundle terms are described in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).

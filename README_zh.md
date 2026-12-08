<div align="center">

<a href="https://github.com/guma-robots/guma-unitree-devkit">
  <img src="https://img.shields.io/badge/%E2%AD%90_Part_of-GUMA_Unitree_Toolkit_(guma--unitree--devkit)-F59E0B?style=for-the-badge" alt="GUMA Unitree Toolkit 成员项目">
</a>

<h1>Unitree 9 层语义地图编辑器与 Nav2 导出工具（<code>v2.0.0</code>）</h1>

<p><strong>零外部依赖的浏览器 9 层语义地图编辑器、ROS 2 <code>.pgm/.yaml</code> 与 <code>.pcd</code> 导入、Nav2 <code>KeepoutFilter</code> 禁行掩码导出与跨楼层 A* 路径规划。</strong></p>

<p>
  <a href="README.md">🌎 English</a> |
  <span>🇨🇳 <strong>简体中文</strong></span>
</p>

<p>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="Apache 2.0 协议"></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
  <img src="https://img.shields.io/badge/ROS_2-Nav2_KeepoutFilter_%2B_PCD-16A34A?style=flat-square" alt="ROS 2 Nav2 KeepoutFilter">
  <img src="https://img.shields.io/badge/Unitree-G1%20%7C%20H2--X%20%7C%20Go2%20%7C%20As2--W%20%7C%20B2-0F172A?style=flat-square" alt="支持宇树整机">
  <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-%E5%85%A8%E5%AE%B6%E6%A1%B6_CLI-7C3AED?style=flat-square" alt="GUMA Unitree Toolkit"></a>
</p>

<p>
  <a href="#-真机与系统演示"><strong>真机演示</strong></a> ·
  <a href="#-30-秒快速上手"><strong>快速上手</strong></a> ·
  <a href="#-v200-核心升级"><strong>v2.0.0 新功能</strong></a> ·
  <a href="#-9-层语义地图与跨楼层-a"><strong>9 层地图与 A*</strong></a> ·
  <a href="#-硬件与数据安全提示"><strong>安全提示</strong></a>
</p>

</div>

---

## 🎬 真机与系统演示

> 点击下方任意动图，直接观看完整 **1080P 高清视频**。

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_semantic_map_studio_1080p.mp4">
        <img src="https://www.lllrobots.com/assets/github-media/gif_semantic_map_studio.gif" width="100%" alt="9 层语义地图与实时导航规划">
      </a><br>
      <strong>9 层语义地图与实时导航规划</strong><br>
      <sub>点云、电子围栏、语义分区与航点路线演示（点击看 1080P）</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_box_carrying_1080p.mp4">
        <img src="https://www.lllrobots.com/assets/github-media/gif_g1_box_carrying.gif" width="100%" alt="宇树 Unitree G1 室内自主导航与搬箱">
      </a><br>
      <strong>Unitree G1 室内自主语义导航与搬箱</strong><br>
      <sub>G1 真机跨语义功能区自主通行与物料搬运（点击看 1080P）</sub>
    </td>
  </tr>
</table>

---

## ⚡ 30 秒快速上手

纯 **Python 3.10+ 标准库** 即可开箱运行，无需 Node.js 编译，也无需先在本地装 ROS 2：

```bash
# 1. 安装命令行工具
pip install -e .

# 2. 直接在浏览器打开仓库自带的标准格式合成 ROS 2 .yaml/.pgm 样例（或 ASCII .pcd / .json）：
#    鼠标手绘 L5 电子禁行围栏 / L4 障碍物 / L6 房间 / L8 航点 -> 实时 A* 算路 -> 一键导出 Nav2 掩码！
unitree-semantic-map edit --map examples/ros2_office_map.yaml

# 3. 或者直接走命令行完成 ROS 2 / PCD 导入与 Nav2 KeepoutFilter 掩码导出：
unitree-semantic-map import-ros2 --yaml examples/ros2_office_map.yaml --out lab_semantic.json
unitree-semantic-map import-pcd  --pcd  examples/unitree_mid360_room.pcd --z-min 0.15 --z-max 1.80 --out mid360_map.json
unitree-semantic-map export-nav2 --map examples/synthetic_multifloor_facility_v11.json --floor F1 --out-dir ./nav2_out
```

规划一条跨楼层无碰撞 A* 路线（`F1 -> 电梯/楼梯 -> F2`），同时导出离线 HTML5 查看器与 ROS 2 `FollowWaypoints` YAML：

```bash
unitree-semantic-map route \
  --map examples/synthetic_multifloor_facility_v11.json \
  --from WP_F1_RECEPTION \
  --to WP_F2_LAB_BENCH \
  --platform quadruped \
  --out-json route_demo.json \
  --out-html route_viewer_demo.html \
  --strict

# 将 F1 段已校验路线与 L5 禁行围栏直接导出为 ROS 2 Nav2 生产配置：
unitree-semantic-map export-nav2 \
  --map examples/synthetic_multifloor_facility_v11.json \
  --floor F1 \
  --route route_demo.json \
  --out-dir ./nav2_out
```

---

## ✨ `v2.0.0` 核心升级

| 能力 | 命令 / 模块 | 解决什么真痛点 |
| :--- | :--- | :--- |
| **本地交互式 Web 地图编辑器** | `unitree-semantic-map edit --map ...`（`web_editor.py`） | 内置 `http.server` + 单文件 HTML5 Canvas 编辑器（默认仅绑定 `127.0.0.1` + 会话 CSRF 令牌）。支持平移缩放、鼠标绘制 `L5` 电子围栏 / `L4` 障碍物 / `L6` 语义区 / `L8` 航点、实时 A* 算路、一键保存 JSON 与导出 Nav2。 |
| **ROS 2 `.pgm/.yaml` 栅格导入** | `unitree-semantic-map import-ros2`（`ros2_io.py`） | 直接读取 `map_server` 二进制 `P5` 与 ASCII `P2` 栅格地图（精确处理 `origin [x, y, yaw]`、`negate`、`occupied_thresh` 与 Y 轴翻转），生成可编辑的 9 层语义图。 |
| **ASCII `.pcd` 3D 点云切片导入** | `unitree-semantic-map import-pcd`（`ros2_io.py`） | 支持对宇树 Livox Mid-360 等 3D 点云按 `[--z-min, --z-max]` 高度切片滤除地面与天花板，2D 体素降采样生成导航底图。 |
| **ROS 2 Nav2 一键导出器** | `unitree-semantic-map export-nav2`（`ros2_io.py`） | 将 `L5` 禁行围栏（可选 `--include-obstacles`）按精确像元相交栅格化为 `keepout_mask.pgm`（`0`=禁行，`254`=自由）+ `keepout_mask.yaml` + 规范层级的 `nav2_keepout_filter_params.yaml`（需通过 `nav2_lifecycle_manager` 拉起并激活 `filter_mask_server` 与 `costmap_filter_info_server`）+ `follow_waypoints.yaml`（含精确四元数 `PoseStamped`）。 |
| **自带标准格式合成样例** | `examples/ros2_office_map.{pgm,yaml}`、`examples/unitree_mid360_room.pcd` | 仓库与源码包自带标准 ROS 2 `map_server` 栅格地图与 PCL v0.7 ASCII `.pcd` 合成点云样例，装完秒跑。 |

---

## 🗺️ 9 层语义地图与跨楼层 A*

采用清晰的 **9 层语义地图 JSON 规范（`v1.0` 单层 & `v1.1` 跨楼层）**，让 SLAM 建图、电子围栏、房间语义区和巡检航点在宇树人形与四足集群间无损复用：

| 图层 | 核心数据内容 | 本仓库内置能力 |
| :--- | :--- | :--- |
| **`L1`–`L2`** | 2D SLAM 点云/栅格与楼层高程 | `.pgm/.yaml` 与 `.pcd` 导入、Canvas 叠加、多楼层高程一致性校验（跨层间距 `>= 0.5 m`） |
| **`L3`–`L4`** | 平面图对齐参数与静态障碍物 | 右手 ENU 米制坐标系、精确连续机身包络安全间距（`robot_radius_m`） |
| **`L5`–`L6`** | 电子安全围栏与功能语义区 | `L5` 禁入围栏硬避障、ROS 2 Nav2 `KeepoutFilter` `.pgm` 导出、语义分区标注 |
| **`L7`–`L9`** | 路网拓扑、任务航点与业务标注 | 命名航点路由、电梯/楼梯单双向跨层通道（`--no-stairs` 与轮足禁走楼梯）、`FollowWaypoints` YAML 与离线 HTML5 查看器 |

---

## 🏗️ 系统架构

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="100%" alt="GUMA Robots 宇树开源软件架构">
</p>

- **离线 2D 多楼层边界与适用宇树工作流**：本开源包纯离线处理 2D 楼层平面几何（`ENU_RIGHT_HANDED_METERS`）、标量楼层高程（`elevation_z_m`）与通用运动平台类别（`humanoid` / `quadruped` / `wheeled`），不含机载 SDK2 硬件驱动或特定机型动力学校验；产出标准 ROS 2 Nav2 掩码/航点与预校验路径，适配宇树整机导航工作流（`Unitree G1 EDU`、`H2-X`、`R1`、`Go2 EDU`、`Go2-W`、`As2-W`、`B2`、`B2-Ex`，注：`Unitree As2 AIR / PRO` 消费级版本不支持 SDK2 二次开发）。
- **向后兼容命令**：同时提供 `unitree-semantic-map` 与 `layered-map-cli` 命令，兼容 `v1.0` 单层与 `v1.1` 多楼层示例。

---

## ⚠️ 硬件与数据安全提示

- 离线路径校验（`safety_verified: true`）仅验证 2D 机身包络与已声明的 `L4`/`L5` 多边形、边界及跨层通道规则，不替代 3D 净高、楼梯坡度、电梯门联锁或动态障碍物检测；实机部署必须启用机载定位、实时避障与独立硬件急停。
- 导出的离线 HTML5 查看器会内嵌规范化地图图层与路线数据，请勿对外公开由保密厂区生成的 HTML 文件；本地 Web 编辑器默认仅监听 `127.0.0.1` 并对全部写接口强制校验会话 CSRF 令牌。

<details>
<summary><strong>开发与本地测试</strong></summary>

```bash
# 校验单层（v1.0）与跨楼层（v1.1）示例地图
unitree-semantic-map validate --map examples/synthetic_showroom_map_v1.json
unitree-semantic-map validate --map examples/synthetic_multifloor_facility_v11.json

# 运行全套离线与本地 HTTP 端到端测试
PYTHONPATH=src python3 -IB -W error -m unittest discover -s tests -v
```

- **JSON Schema**：[`schema/layered_semantic_map_v1.schema.json`](schema/layered_semantic_map_v1.schema.json) 与 [`schema/layered_semantic_map_v1_1.schema.json`](schema/layered_semantic_map_v1_1.schema.json)。
- **关联开源生态**：欢迎关注全家桶 [**GUMA Unitree Toolkit (`guma-unitree-devkit`)**](https://github.com/guma-robots/guma-unitree-devkit) 与 [**工业四足巡检套件 (`unitree-quadruped-inspection-mission`)**](https://github.com/guma-robots/unitree-quadruped-inspection-mission)。

</details>

## 开源协议与维护方

本仓库代码、JSON Schema、交互式编辑器与文档采用 **Apache License 2.0** 协议（见 [`LICENSE`](LICENSE)、[`NOTICE`](NOTICE)）。  
由 [GUMA Robots](https://www.lllrobots.com/) 维护。

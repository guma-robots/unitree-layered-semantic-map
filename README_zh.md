<div align="center">

<a href="https://github.com/guma-robots/guma-unitree-devkit">
  <img src="https://img.shields.io/badge/%E2%AD%90_Part_of-GUMA_Unitree_Toolkit_(guma--unitree--devkit)-F59E0B?style=for-the-badge" alt="GUMA Unitree Toolkit 成员项目">
</a>

<h1>Unitree 9 层语义地图与跨楼层 A* 导航</h1>

<p><strong>面向宇树 Unitree 人形与四足导航工作流的 9 层跨楼层语义地图标准、A* 路径规划与离线 HTML5 可视化工具。</strong></p>

<p>
  <a href="README.md">🌎 English</a> |
  <span>🇨🇳 <strong>简体中文</strong></span>
</p>

<p>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="Apache 2.0 协议"></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
  <img src="https://img.shields.io/badge/Unitree-G1%20%7C%20H2--X%20%7C%20Go2%20%7C%20As2--W%20%7C%20B2-0F172A?style=flat-square" alt="支持宇树整机">
  <a href="https://www.lllrobots.com/studio-demo/?lang=zh&utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-layered-semantic-map"><img src="https://img.shields.io/badge/3D_%E5%9C%A8%E7%BA%BF%E6%B2%99%E7%9B%92-%E5%85%8D%E7%99%BB%E5%BD%95%E4%BD%93%E9%AA%8C-16A34A?style=flat-square" alt="3D 在线沙盒"></a>
  <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-%E5%85%A8%E5%AE%B6%E6%A1%B6_CLI-7C3AED?style=flat-square" alt="GUMA Unitree Toolkit"></a>
</p>

<p>
  <a href="#-真机与系统演示"><strong>真机演示</strong></a> ·
  <a href="#-30-秒快速上手"><strong>快速上手</strong></a> ·
  <a href="#-9-层语义地图与跨楼层-a"><strong>9 层地图与 A*</strong></a> ·
  <a href="#-系统架构"><strong>系统架构</strong></a> ·
  <a href="#-guma-robots-studio-商业控制台"><strong>GUMA Robots Studio</strong></a>
</p>

</div>

---

## 🎬 真机与系统演示

> 点击下方任意动图，直接观看完整 **1080P 高清视频**。

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_semantic_map_studio_1080p.mp4">
        <img src="https://www.lllrobots.com/assets/github-media/gif_semantic_map_studio.gif" width="100%" alt="GUMA Robots Studio 9 层 3D 语义地图与路径规划">
      </a><br>
      <strong>9 层 3D 语义地图与实时导航规划</strong><br>
      <sub>GUMA Robots Studio 点云、电子围栏、语义分区与航点路线演示（点击看 1080P）</sub>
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

纯 Python 3.10+ 标准库即可开箱运行，无需配置复杂 ROS 环境：

```bash
# 1. 安装语义地图与导航命令行工具
pip install -e .

# 2. 规划一条跨楼层无碰撞 A* 路线（F1 -> 电梯/楼梯 -> F2）并导出离线交互式 HTML5 查看器
unitree-semantic-map route \
  --map examples/synthetic_multifloor_facility_v11.json \
  --from WP_F1_RECEPTION \
  --to WP_F2_LAB_BENCH \
  --platform quadruped \
  --out-json route_demo.json \
  --out-html route_viewer_demo.html \
  --strict

# 3. 用任意浏览器打开 route_viewer_demo.html（100% 离线查看楼层切换、7 大图层与方向箭头）
```

针对轮足机器人（`Unitree Go2-W`、`As2-W`）自动强制走电梯，或使用 `--no-stairs` 禁用楼梯：

```bash
unitree-semantic-map route \
  --map examples/synthetic_multifloor_facility_v11.json \
  --from WP_F1_DOCK \
  --to WP_F2_LAB_BENCH \
  --platform wheeled \
  --strict
```

---

## 🗺️ 9 层语义地图与跨楼层 A*

采用清晰的 **9 层语义地图 JSON 规范（`v1.0` 单层 & `v1.1` 跨楼层）**，让 SLAM 建图、电子围栏、房间语义区和巡检航点在宇树人形与四足集群间无损复用：

| 图层 | 核心数据内容 | 本仓库内置能力（`v1.1.0`） |
| --- | --- | --- |
| **`L1`–`L2`** | 2D SLAM 点云与楼层高程 | Canvas 点云叠加、多楼层高程一致性校验（跨层间距 `>= 0.5 m`） |
| **`L3`–`L4`** | 平面图对齐参数与静态障碍物 | 右手 ENU 米制坐标系、精确连续机身包络安全间距（`robot_radius_m`） |
| **`L5`–`L6`** | 电子安全围栏与功能语义区 | `L5` 禁入围栏硬避障规划、房间与任务语义区域查询 |
| **`L7`–`L9`** | 路网拓扑、任务航点与业务标注 | 命名航点路由、电梯/楼梯单双向跨层通道、零依赖离线 HTML5 查看器 |

### ✨ `v1.1.0` 核心亮点

- **跨楼层语义 A* 路径规划**：支持 `F1 -> F2 -> ...` 多层建筑一键规划，严格避让 `L4` 障碍物、`L5` 电子围栏与楼层边界。
- **平台感知通道策略**：自动识别电梯与楼梯通道、单向通行闸口、`--no-stairs` 策略以及轮足禁走楼梯限制。
- **单文件离线 HTML5 查看器**：支持多楼层标签页切换、7 大图层勾选、单向/双向通道标识与路线方向箭头。

---

## 🏗️ 系统架构

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="100%" alt="GUMA Robots 宇树开源与商业软件架构">
</p>

- **离线 2D 多楼层边界与适用宇树工作流**：本开源包纯离线处理 2D 楼层平面几何（`ENU_RIGHT_HANDED_METERS`）、标量楼层高程（`elevation_z_m`）与通用运动平台类别（`humanoid` / `quadruped` / `wheeled`），不含机载 SDK2 硬件驱动或特定机型动力学校验；用于为宇树整机导航工作流（`Unitree G1 EDU`、`H2-X`、`R1`、`Go2 EDU`、`Go2-W`、`As2-W`、`B2`、`B2-Ex`，注：`Unitree As2 AIR / PRO` 消费级版本不支持 SDK2 二次开发）提供统一语义地图与预校验路径。实时 3D Point-LIO 建图与多机实机调度由 GUMA Robots Studio 提供。
- **向后兼容命令**：同时提供 `unitree-semantic-map` 与 `layered-map-cli` 命令，兼容 `v1.0` 单层（`examples/synthetic_showroom_map_v1.json`）与 `v1.1` 多楼层（`examples/synthetic_multifloor_facility_v11.json`）示例。

---

## 🚀 GUMA Robots Studio 商业控制台

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/studio_ui_showcase.png" width="100%" alt="GUMA Robots Studio 与 GUMA Motion Studio 界面展示">
</p>

由 **GUMA Robots（上海鼓马机器人）** 维护。如果您需要多机集群实时调度、Point-LIO 工业建图工具或宇树全系整机采购：

- **零门槛在线 3D 沙盒**：[立即免登录体验 GUMA Robots Studio](https://www.lllrobots.com/studio-demo/?lang=zh&utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-layered-semantic-map)
- **整机采购询价（1 个工作日内提供正式书面报价，支持 EXW / FOB / DDP）**：[在线提交需求](https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-layered-semantic-map#rfq-form)
- **宇树机器人上海体验中心**：[预约实机演示](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-layered-semantic-map)（上海市宜州路 188 弄 B 区 3 号楼 1 层）
- **直线咨询**：国内热线 `+86 400-160-6010` · 海外 WhatsApp [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-layered-semantic-map%20on%20GitHub%20and%20would%20like%20a%20GUMA%20Robots%20Studio%20demo%20and%20Unitree%20quote.)

---

## ⚠️ 硬件与数据安全提示

- 离线路径校验（`safety_verified: true`）仅验证 2D 机身包络与已声明的 `L4`/`L5` 多边形、边界及跨层通道规则，不替代 3D 净高、楼梯坡度、电梯门联锁或动态障碍物检测；实机部署必须启用机载定位、实时避障与独立硬件急停。
- 导出的离线 HTML5 查看器会内嵌规范化地图图层与路线数据，请勿对外公开由保密厂区生成的 HTML 文件。

<details>
<summary><strong>开发与本地测试</strong></summary>

```bash
# 校验单层（v1.0）与跨楼层（v1.1）示例地图
unitree-semantic-map validate --map examples/synthetic_showroom_map_v1.json
unitree-semantic-map validate --map examples/synthetic_multifloor_facility_v11.json

# 运行全套离线单元测试
PYTHONPATH=src python3 -IB -W error -m unittest discover -s tests -v
```

- **JSON Schema**：[`schema/layered_semantic_map_v1.schema.json`](schema/layered_semantic_map_v1.schema.json) 与 [`schema/layered_semantic_map_v1_1.schema.json`](schema/layered_semantic_map_v1_1.schema.json)。
- **关联开源生态**：欢迎关注全家桶 [**GUMA Unitree Toolkit (`guma-unitree-devkit`)**](https://github.com/guma-robots/guma-unitree-devkit) 与 [**工业四足巡检套件 (`unitree-quadruped-inspection-mission`)**](https://github.com/guma-robots/unitree-quadruped-inspection-mission)。

</details>

## 开源协议

本仓库全部代码、JSON Schema、离线查看器与文档采用 **Apache License 2.0** 协议（见 [`LICENSE`](LICENSE)、[`NOTICE`](NOTICE)）。商业控制台与整机配套权益说明见 [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md)。

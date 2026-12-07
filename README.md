# 🤖 dddmr_navigation

**Open-Source 3D Autonomous Navigation & Semantic SLAM Stack for Mobile Robots, Quadrupeds & Humanoids**

<p align="center">
  <a href="https://github.com/dfl-rlab/dddmr_navigation/releases"><img src="https://img.shields.io/badge/Release-v1.3.0-blue.svg" alt="Release v1.3.0"/></a>
  <a href="https://github.com/dfl-rlab/dddmr_navigation/tree/main/dddmr_docker"><img src="https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg?logo=ros&logoColor=white" alt="ROS 2 Humble | Jazzy"/></a>
  <a href="https://github.com/dfl-rlab/dddmr_navigation/blob/main/LICENSE"><img src="https://img.shields.io/badge/License-BSD%203--Clause-green.svg" alt="License: BSD 3-Clause"/></a>
</p>

<p align="center">
  <a href="#-latest-release-v130--multi-lidar--dynamic-free-semantic-3d-mapping">Latest Release (v1.3.0)</a> •
  <a href="#-stable-pillars-architecture--packages">Architecture & Packages</a> •
  <a href="#-versioned-releases-milestone-timeline">Release History</a> •
  <a href="https://github.com/dfl-rlab/dddmr_navigation/blob/main/src/dddmr_beginner_guide/README.md">Beginner's Guide</a> •
  <a href="#-citation">Citation</a>
</p>

**`dddmr_navigation`** (3D Mobile Robot Navigation) is an end-to-end ROS 2 3D navigation stack engineered for complex, multi-level, and unstructured 3D environments—multi-floor buildings, steep ramps, staircases, and narrow passages—supporting wheeled AMRs, quadrupeds, and humanoid robots.

> [!NOTE]
> `dddmr_navigation` is built to solve challenges beyond traditional 2D navigation stacks like [Nav2](https://github.com/ros-navigation/navigation2)—including multi-layer 3D SLAM and localization, multi-LiDAR fusion, camera-free YOLO semantic segmentation on range images, 3D path planning in stereo structures, and 3D perception marking/clearing directly in point cloud maps.

### Why `dddmr_navigation`?
- **Familiar 2D → 3D Workflow:** Map & refine → Localize with 3D MCL → Send 3D goal for global + local planning. Teams coming from 2D stacks can transition without reinventing their pipeline.
- **Terrain-Agnostic 3D Autonomy:** Handles multi-floor structures, ramps, and staircases across wheeled AMRs, quadrupeds, and humanoids.
- **Hardware-Practical:** Recommended setup uses dome/hemispherical LiDARs (such as **Hesai JT128**, **RoboSense Airy**, or **Livox Mid-360**, single or multi-LiDAR) paired with a GPU edge compute unit (**NVIDIA Jetson Orin Nano / NX / AGX**) for real-time 3D SLAM and TensorRT semantic inference.

---

## 🚀 Latest Release: `v1.3.0` — Multi-LiDAR & Dynamic-Free Semantic 3D Mapping

Real-world 3D maps usually fail for two opposite reasons: **missing geometry** from single-sensor blind spots, and **corrupted geometry** from moving objects leaving ghost trails in the map. `v1.3.0` solves both inside the same unified range-image SLAM pipeline.

> **Unified Architecture:** Both single-LiDAR and multi-LiDAR inputs project into the same spherical range-image representation (`ImageProjection` / `MultiImageProjection`), so YOLO dynamic-object filtering works natively on single-LiDAR rigs today and scales directly to multi-LiDAR setups.

### 📡 Complete Coverage — Multi-LiDAR 3D Mapping (`MultiImageProjection`)
Dynamically subscribe to multiple LiDARs via YAML configuration, transform and fuse clouds into a single reference frame (`odom_child_frame`), and project them into one unified range image for blind-spot-free 3D mapping and bag playback (`lego_loam_multi_lidar_bag_node`).

<table width="100%" align="center">
  <tr>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/dual_lidar_projection.png" width="100%"/><p align="center"><b>Unified Dual-LiDAR Projection</b> — Front and rear scans fused into a single spherical range image</p></td>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/dual_lidar_gazebo.gif" width="100%"/><p align="center"><b>Dual-LiDAR Quadruped Rig</b> — Lite3 equipped with front and rear LiDARs in Gazebo</p></td>
  </tr>
  <tr>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/front_lidar_mapping.gif" width="100%"/><p align="center"><b>Single Front LiDAR</b> — Loop closure triggers only when revisiting a prior pose</p></td>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/dual_lidar_mapping.gif" width="100%"/><p align="center"><b>Dual Front & Rear LiDARs</b> — Frequent loop closures enabled by front-and-rear cross-validation</p></td>
  </tr>
</table>

### 🧹 Clean Maps — Camera-Free YOLO Dynamic Object Removal (TensorRT)
Run real-time TensorRT YOLO segmentation directly on temporally stacked LiDAR depth images (`vstack`) to mask out moving objects (e.g., walking people) *before* scan registration—preventing ghost obstacles from being baked into the map in any lighting, with zero camera–LiDAR calibration.

<table width="100%" align="center">
  <tr>
    <th colspan="2" align="center">🎥 Real-Time TensorRT YOLOv11 Semantic SLAM</th>
  </tr>
  <tr>
    <td colspan="2" align="center">
      <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/yolo_lego_loam.gif" width="85%"/>
      <p align="center"><b>Live Depth-Image Segmentation</b> — Real-time dynamic-object masking directly on stacked LiDAR range images</p>
    </td>
  </tr>
  <tr>
    <th width="50%" align="center">❌ Without Filtering (Standard Mapping)</th>
    <th width="50%" align="center">✅ With TensorRT YOLOv11 Filtering</th>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/no_yolo_lego_loam.png" width="100%"/>
      <p align="center">Walking pedestrians leave ghost trails baked into the 3D map</p>
    </td>
    <td width="50%" align="center">
      <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_lego_loam_bor/yolo_lego_loam.png" width="100%"/>
      <p align="center">Moving pedestrians are removed before registration for a clean 3D map</p>
    </td>
  </tr>
</table>


👉 **Get started with `v1.3.0`:** [Multi-LiDAR Mapping & YOLO Docs (`dddmr_lego_loam`)](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_lego_loam) • [TensorRT Inference (`dddmr_trt`)](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_trt)

---

## 🏛️ Stable Pillars (Architecture & Packages)

Every release of `dddmr_navigation` builds on five permanent, modular pillars:

<p align="center">
  <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/navigation_diagram.png" width="780" alt="2D Navigation vs DDDMR 3D Navigation Architecture"/>
</p>

| Pillar | Packages | Key Capabilities |
| :--- | :--- | :--- |
| **1. 3D Mapping & Pose Graph** | [`dddmr_lego_loam`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_lego_loam), [`dddmr_pg_map_server`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_pg_map_server) | Single & multi-LiDAR 3D SLAM, tilted-sensor support, interactive pose-graph editing, multi-floor ground extraction |
| **2. 3D Localization** | [`dddmr_mcl_3dl`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_mcl_3dl) | 3D Monte Carlo Localization across multi-level point cloud maps |
| **3. 3D Perception & Semantics** | [`dddmr_perception_3d`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_perception_3d), [`dddmr_trt`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_trt) | 3D point cloud marking/clearing, multi-depth-camera & scanning LiDAR layers, TensorRT YOLO range-image segmentation |
| **4. 3D Planning, Control & Kinematics** | [`dddmr_global_planner`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_global_planner), [`dddmr_local_planner`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_local_planner), [`dddmr_p2p_move_base`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_p2p_move_base), [`dddmr_explore_and_search`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_explore_and_search), [`dddmr_odom_3d`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_odom_3d) | Multi-floor 3D global planning, 3D odometry / state estimation, ramp/stair obstacle avoidance, MPC trajectory generation & recovery behaviors across **differential drive, skid-steer, omni/holonomic, Ackermann, and legged (quadruped/humanoid)** kinematics |
| **5. Tooling, Sim & CI/CD** | [`dddmr_beginner_guide`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_beginner_guide), [`dddmr_rviz_tools`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_rviz_tools), [`CICD_setup`](https://github.com/dfl-rlab/dddmr_navigation/tree/main/CICD_setup) | Gazebo quadruped demos (Go2 & Lite3), RViz point-cloud/pose-graph tools, auto-labeling tool, automated tilted-LiDAR CI/CD |

### Core Capabilities in Action
<table width="100%" align="center">
  <tr>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/multilevel_map.gif" width="100%"/><p align="center"><b>Multilevel 3D Mapping</b></p></td>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/obstacle_avoidance.gif" width="100%"/><p align="center"><b>3D Obstacle Avoidance on Ramps</b></p></td>
  </tr>
  <tr>
    <td colspan="2" align="center">
      <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/obstacle_avoidance_on_stairs.gif" width="85%" alt="3D Obstacle Avoidance on Stairs"/>
      <p align="center"><b>3D Obstacle Avoidance on Stairs (<code>v1.2.2</code>)</b></p>
    </td>
  </tr>
</table>

<details>
<summary><b>🎥 More Stack Demonstrations (Mapping, Global/Local Planning, Multi-Sensor Perception)</b></summary>
<br/>
<table align="center">
  <tr>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/mapping.gif" width="380" height="240"/><p>3D Mapping</p></td>
    <td width="50%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/global_planner.gif" width="380" height="240"/><p>3D Global Planning</p></td>
  </tr>
  <tr>
    <td align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/local_planner.gif" width="380" height="240"/><p>3D Local Planning</p></td>
    <td align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_navigation/navigation.gif" width="380" height="240"/><p>Autonomous 3D Navigation</p></td>
  </tr>
  <tr>
    <td align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/perception_3d/scanning_lidar_demo.gif" width="380" height="240"/><p>Scanning LiDAR Perception (Unitree G4)</p></td>
    <td align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/perception_3d/multi_depth_camera_demo.gif" width="380" height="240"/><p>Multi-Depth-Camera 3D Perception</p></td>
  </tr>
</table>
</details>

---

## 📦 Versioned Releases (Milestone Timeline)

Each release compounds on top of previous milestones without replacing them:

| Release | Headline Capability | Highlights & Demo |
| :--- | :--- | :--- |
| [**`v1.3.0`**](https://github.com/dfl-rlab/dddmr_navigation/releases/tag/v1.3.0) *(Current)* | **Multi-LiDAR & Dynamic-Free Semantic 3D Mapping** | Multi-LiDAR TF fusion (`MultiImageProjection`), multi-LiDAR bag mapping node (`lego_loam_multi_lidar_bag_node`), and camera-free TensorRT YOLO dynamic-object removal on stacked range images so moving objects don't pollute the 3D map. |
| [`v1.2.2`](https://github.com/dfl-rlab/dddmr_navigation/releases/tag/v1.2.2) | **Multi-Floor Quadruped Stair Navigation & Obstacle Avoidance** | End-to-end autonomous multi-floor stair climbing on Lite3 using TensorRT YOLO depth-image segmentation to exclude traversable stairs while still detecting and avoiding real obstacles placed on the stairs. |
| [`v1.1.1`](https://github.com/dfl-rlab/dddmr_navigation/releases/tag/v1.1.1) | **CI/CD Tilted-LiDAR Suite & Unitree Go2 Simulator** | Automated CI/CD verification across flat, 45°-tilted, and 180°-rolled LiDAR mounts (`Airy`, `C16`, `Mid360`) plus full Unitree Go2 Gazebo 3D navigation integration. |
| [`v1.0.0`](https://github.com/dfl-rlab/dddmr_navigation/releases/tag/v1.0.0) | **Core 3D Navigation Stack** | Complete 3D SLAM, 3D MCL localization, 3D perception marking/clearing, and 3D global/local planning for multi-level & ramp environments. |

### Past Milestone Showcases

<details>
<summary><b>🪜 v1.2.2 — Multi-Floor Quadruped Stair Navigation & Obstacle Avoidance (YOLO + TensorRT)</b></summary>
<br/>
<p align="center">
  <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_beginner_guide/lite3_stair_3d_nav_tb.gif" width="760" alt="Quadruped Multi-Floor Stair Navigation in Gazebo and RViz"/>
</p>
<p align="center"><i>Autonomous multi-floor stair navigation and real-time obstacle avoidance on stairs in Gazebo & RViz using TensorRT YOLO stair segmentation — <a href="https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_beginner_guide">Try the Lite3 Stair Navigation Guide</a></i></p>
</details>

<details>
<summary><b>🧪 v1.1.1 — Automated Tilted-LiDAR CI/CD Suite & Unitree Go2 3D Simulator</b></summary>
<br/>
<p>Automated CI/CD test suite validating flat, forward-tilted, and inverted LiDAR mounting geometries (<a href="https://github.com/dfl-rlab/dddmr_navigation/tree/main/CICD_setup#dddmr-lego-loam-ci">CICD docs</a>):</p>
<table align="center">
  <tr>
    <td width="33%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/CICD_setup/airy_t45_2x.gif" width="256" height="157"/><p>Airy tilted 45°</p></td>
    <td width="33%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/CICD_setup/c16_t0_2x.gif" width="256" height="157"/><p>C16 flat (0°)</p></td>
    <td width="33%" align="center"><img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/CICD_setup/mid360_t180_2x.gif" width="256" height="157"/><p>Mid360 rolled 180°</p></td>
  </tr>
</table>
<p align="center">
  <img src="https://github.com/dfl-rlab/dddmr_documentation_materials/blob/main/dddmr_beginner_guide/3d_nav_gz.gif" width="680" alt="Unitree Go2 3D Navigation in Gazebo"/>
</p>
<p align="center"><i>Unitree Go2 multi-level & ramp 3D navigation in Gazebo — <a href="https://github.com/dfl-rlab/dddmr_navigation/tree/main/src/dddmr_beginner_guide">Try the Go2 Guide</a></i></p>
</details>

---

## 🧭 Getting Started

New to `dddmr_navigation` or integrating it onto your robot? Start here:
- 👉 **[Beginner's Guide & Gazebo Demos (Lite3 & Go2)](https://github.com/dfl-rlab/dddmr_navigation/blob/main/src/dddmr_beginner_guide/README.md)**
- 👉 **[Automated CI/CD & Sensor Benchmarks](https://github.com/dfl-rlab/dddmr_navigation/tree/main/CICD_setup#dddmr-lego-loam-ci)**

---

## 📚 Citation

Please cite the following if you use this code or parts of it:

```bibtex
@software{dddmr_navigation_dfl-rlab,
  author = {CM, PS, Tarek Taha},
  title = {dddmr_navigation: 3D Mobile Robot Navigation},
  url = {https://github.com/dfl-rlab/dddmr_navigation},
  year = {2025}
}
```

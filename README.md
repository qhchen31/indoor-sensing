# IndoorSensing 离线建图系统使用说明

`IndoorSensing` 是一个面向 Linux 与 ROS 2 Humble 的室内多传感器离线建图与融合独立交付包。项目系统读取事先录制好的激光雷达（LiDAR）、惯性测量单元（IMU）和深度相机（RGB-D）数据，经过四个自动流水线步骤后，输出**室内 3D 点云地图、2D 平面导航地图、机器人运动轨迹**，并支持在 RViz 中交互查看。源码功能划分如下：

- **计算层（C++17）**：负责运动估计、点云去畸变、跨模态上色融合、动态物体过滤，以及基于 RTAB-Map 的后端闭环纠偏与地图导出。
- **调度与工程层（Python）**：负责安全读取数据、将过程数据归档为 MCAP 录像文件、通过沙箱隔离核心算法，以及启动只读可视化界面。

为了客观评估算法效果，系统内置两套脱敏合成测试场景：240 帧动态仓库场景（`synthetic_dynamic_warehouse_v1`）与 100 帧 6-DoF 异步曝光场景（`synthetic_6dof_async_v1`）。

项目严格区分两条运行路径：

- **`estimate` 路径（默认，实际工作模式）**：算法只能看到脱敏后的原始传感器观测，系统通过 `ObservationReader` 白名单和 Bubblewrap 进程沙箱双重阻断仿真真值访问（`truth_access: denied`），确保算法完全依靠自身信息完成定位与建图。
- **`reference` 路径（`--reference`，回放验证模式）**：显式回放带标签的参考记录与真值轨迹（`truth_access: allowed_and_labeled`），用于检查融合与建图后端是否正常，或作为 `estimate` 结果的对比基准，**但不计作 SLAM 估计精度**。


> **源码仓库与本地说明**：
> - GitHub 源码仓库：<https://github.com/qhchen31/indoor-sensing>
> - 本地过程文档（`docs/`）、构建/运行产物（`build/`、`install/`、`log/`、`offline/runs/`）及超 100 MiB 的本地脱敏合成录制数据集（`datasets/`）均已纳入 `.gitignore`，仅保留于本地工作区。

---

## 目录

- [IndoorSensing 离线建图系统使用说明](#indoorsensing-离线建图系统使用说明)
  - [目录](#目录)
  - [1. 系统架构与核心流程](#1-系统架构与核心流程)
    - [1.1 四阶段离线处理流水线](#11-四阶段离线处理流水线)
    - [1.2 两条轨迹路径与真值隔离机制](#12-两条轨迹路径与真值隔离机制)
  - [2. 环境要求与安装编译](#2-环境要求与安装编译)
    - [2.1 系统与依赖安装](#21-系统与依赖安装)
    - [2.2 虚拟环境与分步编译](#22-虚拟环境与分步编译)
    - [2.3 环境变量](#23-环境变量)
  - [3. 快速运行与命令行参考](#3-快速运行与命令行参考)
    - [3.1 `start.sh` 统一入口命令](#31-startsh-统一入口命令)
    - [3.2 输出目录与核心产物](#32-输出目录与核心产物)
    - [3.3 RViz 归档可视化与图层说明](#33-rviz-归档可视化与图层说明)
    - [3.4 分阶段底层调度工具（高级用法）](#34-分阶段底层调度工具高级用法)
  - [4. 通信契约与接口规范](#4-通信契约与接口规范)
    - [4.1 `ProtoEnvelope` 与 Protobuf 协议族](#41-protoenvelope-与-protobuf-协议族)
    - [4.2 标准 ROS 2 主题一览](#42-标准-ros-2-主题一览)
    - [4.3 紧凑二进制点云布局](#43-紧凑二进制点云布局)
  - [5. 配置文件与核心算法参数](#5-配置文件与核心算法参数)
    - [5.1 全局契约配置（`config/`）](#51-全局契约配置config)
    - [5.2 前端、融合与后端核心参数](#52-前端融合与后端核心参数)
    - [5.3 内置数据集规格与标定外参](#53-内置数据集规格与标定外参)
  - [6. 代码目录结构](#6-代码目录结构)
  - [7. 基础测试与验证](#7-基础测试与验证)
    - [回归验证结果](#回归验证结果)
  - [8. 常见问题与故障排查（Q\&A）](#8-常见问题与故障排查qa)

---

## 1. 系统架构与核心流程

### 1.1 四阶段离线处理流水线

运行一次完整的建图演示，系统会按顺序自动走完以下**四个独立阶段**。每个阶段都会把结果固化为 `offline/runs/<run-id>/` 目录下的 `outputs.mcap`（数据录像）与 `run_manifest.yaml`（账本清单），下一阶段只读取上一阶段的成品，互不干扰：

```text
[阶段 1] 源输入 / 运动估计 (<run-id>-source)
  ├── estimate 模式 (默认): estimate_offline.py
  │     └─ bwrap 沙箱: estimate_worker
  │        (IMU 传播 + 去畸变 + GICP 配准)
  └── reference 模式 (--reference): reference.py
        └─ 回放 inputs.mcap + 真值标注
          │
          ▼  交付: outputs.mcap + run_manifest.yaml
[阶段 2] 跨模态融合 (<run-id>-fusion)
  └── fuse_offline.py -> bwrap 沙箱: fusion_worker
        ├─ 采集时刻连续位姿插值
        └─ 深度遮挡检查与 0xAARRGGBB 着色
          │
          ▼  交付: outputs.mcap + run_manifest.yaml
[阶段 3] 后端建图与闭环 (<run-id>)
  └── backend_offline.py
        ├─ native_adapter  (C++17 关联 + 持久性过滤)
        ├─ backend_main    (RTAB-Map 闭环 + 图优化)
        └─ backend_export  (导出 PCD / PGM / YAML / CSV)
          │
          ▼  交付: maps/ + trajectory_optimized.csv
[阶段 4] 只读归档展示
  └── view_run.py + rviz2
        └─ /offline_demo/* 锁存主题
           (3D 地图 / 轨迹 / 图约束 / RGB 与预览图)
```

1. **阶段 1（传感器/回放数据输入，`<run-id>-source`）**：
   - `estimate` 模式下，由 `estimate_offline.py` 读取传感器观测数据并经管道送入 Bubblewrap 隔离的 `estimate_worker`，先用静止 IMU 样本对齐重力方向并估计陀螺仪零偏，再以 200 Hz IMU 连续推算姿态。结合每个激光点的精确时间偏移（`time_offset_ns`）做运动去畸变后，通过 PCL GICP（体素 `0.12 m`）配准局部子图，输出去畸变点云 `processed_lidar`、里程计 `motion.Odometry` 与前端轨迹 `trajectory_frontend.csv`。
   - `--reference` 模式下，由 `offline_inputs.reference` 回放 `inputs.mcap` 并校验静态 TF 树与真值引导位姿。
2. **阶段 2（LiDAR–RGB-D 融合，`<run-id>-fusion`）**：
   - 在 33 ms 配对窗口内为每帧去畸变点云匹配最近的 RGB-D 图像。因为相机和雷达的曝光时刻可能错开（异步曝光），程序会分别按扫描结束、RGB 曝光与深度曝光时刻在连续轨迹上插值位姿，再经过外参投影到相机画面（`camera_color_optical_frame`），结合深度图与 3 cm 遮挡容差完成着色。
3. **阶段 3（后端 RTAB-Map 建图与地图导出，`<run-id>`）**：
   三个 C++ 节点基于相同的本地 Fast DDS 域协同工作：
   - `native_adapter`：把阶段 2 产物转成标准 ROS 2 消息，负责 RGB-D 采集时间关联；开启 `--persistence-filter`后，支持基于 “5 帧滑窗内 `0.10 m` 体素至少出现 3 次” 的规则过滤掉走动的人/车等动态物体。
   - `backend_main`（内嵌 RTAB-Map）：以外部里程计模式运行，关闭相邻空间替补（`RGBD/ProximityBySpace: false`）与重复 TF 发布（`publish_tf: false`），实现全局外观闭环检索、几何校验与位姿图优化。
   - `backend_export`：统一发布与图快照严格同时间戳的 `map -> odom` 校正 TF（阻断外部未授权 TF 污染），最终导出 3D 点云（`map.pcd`）、2D 平面栅格（`map.pgm`/`map.yaml`）、优化轨迹（`trajectory_optimized.csv`）及闭环前后对比快照（`before_loop` / `after_loop` / `current`）。

4. **阶段 4（归档展示）**：
   - 只读加载归档结果，在独立的命名空间下以 `Transient Local` 锁存方式发布地图、轨迹及兼容软件 OpenGL 的 RGB8 深度/栅格预览图（`/offline_demo/depth_preview`、`/offline_demo/map2d_preview`），用户可以通过 `rviz2 -d offline/demo/archive.rviz` 命令查看。

### 1.2 两条轨迹路径与真值隔离机制

为了避免算法或可能引入的ai推理运行时获取到真实数据，系统在物理进程与文件权限上把真实建图场景和回放检查场景彻底分开：

| 场景 | `estimate` 路径 | `reference` 路径|
|:---------------------------- |:----------------------------------------------------------------------------------------- |:------------------------------------------------------------- |
| **概述** | 真实运行 SLAM 算法，从零估算位姿并建图  | 直接回放已知参考流，用于验证后端流程或对比结果 |
| **数据源** | 脱敏原始观测（`raw/lidar/*.npz` 5 数组、`raw/imu.csv` 7 列、`rgb/`、`depth/`）| 预录流 `inputs.mcap` + 真值轨迹 `ground_truth/trajectory.csv` |
| **隔离手段** | `ObservationReader` 路径白名单 + 禁符号链接 + `bwrap --unshare-all`（沙箱内无数据集挂载） | 显式标注真值访问权限，校验静态外参树与初始基准位姿 |
| **工程用途** | 衡量真实的感知、去畸变、融合与建图表现 | 检查场景几何与后端基线（不计作 SLAM 估计精度） |

---

## 2. 环境要求与安装编译

### 2.1 系统与依赖安装

当前支持 **Ubuntu 22.04 LTS**、**ROS 2 Humble** 与 **Python 3.10**。请先配置 ROS 2 Humble 官方 apt 源并安装系统与 ROS 依赖（已安装的组件可跳过）：

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake python3-venv python3-opencv \
  python3-colcon-common-extensions bubblewrap fonts-dejavu-core \
  protobuf-compiler libprotobuf-dev libeigen3-dev libpcl-dev \
  libopencv-dev libyaml-cpp-dev nlohmann-json3-dev \
  ros-humble-ros-base ros-humble-rosidl-default-generators \
  ros-humble-rtabmap-ros ros-humble-rviz2 ros-humble-tf2-ros \
  ros-humble-rmw-fastrtps-cpp
```

> **资源与权限前置条件**：
> - **磁盘空间**：建议在首次编译和运行前预留至少 **6 GiB** 可用空间（用于编译产物、RTAB-Map 数据库与单次全流程 MCAP/地图输出）。
> - **Bubblewrap 用户命名空间**：`estimate_worker` 与 `fusion_worker` 通过 `bwrap --unshare-all` 沙箱执行，要求 Linux 内核允许非特权用户命名空间（普通 Ubuntu 22.04 宿主机默认开启；容器环境需赋予相应能力）。
> - **干净终端**：编译和运行请使用**未 `source` 任意 ROS 工作区**的新终端，避免包路径冲突。

### 2.2 虚拟环境与分步编译

在仓库根目录依次执行：

```bash
./start.sh setup
./start.sh build
```

- `./start.sh setup`：基于系统站点包创建 `.venv-offline` 虚拟环境，并安装 `requirements.txt` 指定的 Python 依赖。首次联网安装后，后续运行全程可离线。
- `./start.sh build`：以 `Release` 模式执行两级 `colcon` 编译：
  1. 编译根接口包 `indoor_sensing_msgs`（生成 `ProtoEnvelope.msg`、C++ `indoor_proto` 静态库及供 Python 动态解码的 `schema/indoor.desc` 描述符集）。
  2. 加载 `install/local_setup.bash` 后，顺序编译 `offline/src` 下的 ROS 包并安装至 `offline/install/`。

### 2.3 环境变量

| 环境变量 | 默认值 | 说明 |
| --- | --- | --- |
| `ROS_SETUP` | `/opt/ros/humble/setup.bash` | ROS 2 Humble 安装在非默认路径时，指定其 `setup.bash` 路径 |
| `INDOOR_ROS_DOMAIN_ID` | `218` | 本地隔离 DDS 域 ID（合法范围 `1–232`）；通过 `/tmp/indoorsensing-<UID>-<DOMAIN>.lock` 加 `flock` 排他锁防止并发冲突 |
| `CMAKE_BUILD_PARALLEL_LEVEL` | `1`（由脚本强制设定） | 单任务编译，限制内存峰值 |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp`（由脚本强制设定） | 使用 Fast DDS 本地传输 |
| `ROS_LOCALHOST_ONLY` | `1`（归档查看） | 后端通过 Fast DDS XML 将 UDP 限制在回环接口，并使用本机共享内存 |

---

## 3. 快速运行与命令行参考

### 3.1 `start.sh` 统一入口命令

```bash
./start.sh [setup|build|test|demo [--dataset ID] [--headless] [--reference]|view RUN_ID [current|before_loop|after_loop]]
```

| 命令 | 说明 |
| --- | --- |
| `./start.sh setup` | 创建 `.venv-offline` 并安装 `requirements.txt` 依赖 |
| `./start.sh build` | 编译 `indoor_sensing_msgs`、生成 `schema/indoor.desc` 并编译 `offline/src` |
| `./start.sh test` | 在已安装构建上运行 5 项 CTest 核心验证 |
| `./start.sh demo`（或直接 `./start.sh`） | 以默认 `estimate` 路径运行 240 帧动态仓库（`synthetic_dynamic_warehouse_v1`）完整建图并打开 RViz |
| `./start.sh demo --dataset synthetic_6dof_async_v1 --headless` | 在新增的 100 帧 6-DoF 异步曝光场景上执行无界面端到端建图与归档自检（自动关闭动态持久性过滤） |
| `./start.sh demo --headless` | 无图形界面模式（适合 SSH/服务器）：完整建图导出后仅执行 `view_run.py --display-previews --check-only` 归档自检 |
| `./start.sh demo --reference` | 使用带标签的场景参考输入运行同一融合、建图与导出流程（可与 `--dataset` / `--headless` 组合） |
| `INDOOR_ROS_DOMAIN_ID=217 ./start.sh demo` | 当默认 DDS 域 `218` 被本机其他 ROS 任务占用时切换其他合法域 |
| `./start.sh view <run-id> [snapshot]` | 重新打开已完成本地运行的 RViz 快照；`snapshot` 支持 `current`（默认）、`before_loop`、`after_loop` |

### 3.2 输出目录与核心产物

单次 `./start.sh demo` 会生成三个关联目录（`RUN_ID` 形如 `warehouse-estimate-YYYYMMDDTHHMMSS-PID`）：
- `offline/runs/<run-id>-source/`：阶段 1 输出（`outputs.mcap`、`trajectory_frontend.csv`、`worker.log`、`point_sources/`、`run_manifest.yaml`）
- `offline/runs/<run-id>-fusion/`：阶段 2 输出（`outputs.mcap`、`fusion_worker.log`、`run_manifest.yaml`）
- `offline/runs/<run-id>/`：阶段 3 最终建图输出，关键目录结构如下：

```text
offline/runs/<run-id>/
├── run_manifest.yaml              # 运行身份、参数哈希、状态 (READY_FOR_TEST/FAIL) 与阶段关联
├── outputs.mcap                   # 完整业务输出录制（含地图与状态修订）
├── trajectory_optimized.csv       # RTAB-Map 位姿图优化后的 240 帧轨迹
├── backend/
│   ├── rtabmap.db                 # RTAB-Map SQLite 地图数据库
│   ├── geometry_filter.jsonl      # C++ 持久性动态过滤逐帧决策日志
│   ├── graph_snapshots.jsonl      # 逐帧位姿图节点与边快照
│   ├── rtabmap-parameters.yaml    # 实际生效的 RTAB-Map 运行参数快照
│   └── native-adapter-parameters.yaml
└── maps/
    ├── selected_loop_event.json   # 检出代表性非局部闭环事件元数据（如存在）
    ├── before_loop/               # 闭环触发前快照（map.pcd, map.pgm, map.yaml）
    ├── after_loop/                # 闭环触发后快照（map.pcd, map.pgm, map.yaml）
    └── current/                   # 最终完整建图快照（map.pcd, map.pgm, map.yaml）
```

### 3.3 RViz 归档可视化与图层说明

`view_run.py` 在只读 `/offline_demo/*` 命名空间以 `Reliable + Transient Local (Depth=1)` 锁存发布归档数据，等待终端打印 `Read-only archive topics latched` 后由 `rviz2 -d offline/demo/archive.rviz` 展示。关闭 RViz 窗口即可安全退出。

| RViz 图层名称 | 对应只读主题 | 默认状态 | 说明 |
| --- | --- | --- | --- |
| `Actual paired RGB` | `/offline_demo/rgb` | 开启 | 当前快照配对的真实相机 RGB 图像（1280×720） |
| `Map geometry - unknown RGB shown gray` | `/offline_demo/map3d` | 开启 | 后端导出的 3D 仓库点云地图（未着色几何点显示为灰色） |
| `Trajectories - orange frontend cyan optimized magenta oracle` | `/offline_demo/trajectory_segments` | 开启 | 橙色=前端里程计轨迹；青色=RTAB-Map 优化轨迹；洋红=对照轨迹（保留断档不插值） |
| `RTAB-Map graph and loop candidates` | `/offline_demo/graph` | 开启 | RTAB-Map 位姿图节点与闭环约束边 |
| `Synthetic run and map revision` | `/offline_demo/provenance` | 开启 | 当前 run 来源、场景与地图修订号（如 revision 198/199/240）信息面板 |
| `Processed LiDAR geometry` | `/offline_demo/lidar_points` | 关闭 | 当前扫描去畸变后的 LiDAR 几何点云（可在左侧按需勾选） |
| `Observed fused RGB` | `/offline_demo/fused_points` | 关闭 | 当前扫描叠合相机 RGB 的彩色融合点云（可在左侧按需勾选） |
| `Portable depth preview - 0.25 to 8 m` | `/offline_demo/depth_preview` | 关闭 | 由 `view_run.py --display-previews` 生成的 RGB8 便携深度预览图（0.25–8.0 m），兼容软件 OpenGL 渲染 |
| `Portable occupancy preview - blue-gray unknown` | `/offline_demo/map2d_preview` | 关闭 | 由 `view_run.py --display-previews` 生成的 RGB8 便携 2D 占据预览图（未知区域以蓝灰色区分），兼容软件 OpenGL 渲染 |
| `Occupancy - unknown retained` | `/offline_demo/map2d` | 关闭 | 原始 2D 占据栅格地图；软件 OpenGL 下建议改用上方 `Portable occupancy preview` 或直接查看 `maps/current/map.pgm` |
| `Actual optical-z depth` | `/offline_demo/depth` | 关闭 | 原始 `32FC1` 光学深度图；软件 OpenGL 下建议改用上方 `Portable depth preview` |

### 3.4 分阶段底层调度工具（高级用法）

激活环境（`source /opt/ros/humble/setup.bash && source install/local_setup.bash && source offline/install/local_setup.bash`）后，也可使用 `.venv-offline/bin/python` 直接调用单阶段脚本：

- **前端估计**：`offline/tools/estimate_offline.py --dataset-id synthetic_dynamic_warehouse_v1 --run-id <src-id>`
- **参考回放**：`python -m offline_inputs.reference --repo-root . --dataset-id synthetic_dynamic_warehouse_v1 --run-id <src-id>`
- **点云融合**：`offline/tools/fuse_offline.py --source-run <src-id> --run-id <fus-id>`
- **后端建图**：`offline/tools/backend_offline.py --source-run <fus-id> --run-id <map-id> --ros-domain-id 218 --cpp-native-adapter --persistence-filter [--scan-watchdog 120]`
- **归档自检/查看**：`offline/tools/view_run.py --run-id <map-id> --snapshot current [--reference-run <ref-id>] [--check-only]`

---

## 4. 通信契约与接口规范

### 4.1 `ProtoEnvelope` 与 Protobuf 协议族

为了让 C++ 核心与 Python 调度层之间跨语言传输更严谨、不依赖松散的 ROS 动态参数，本项目把所有业务数据都序列化成标准的 **Protobuf 二进制字节流**，再装进一个极简的 ROS 2 统一信封 [`indoor_sensing_msgs/msg/ProtoEnvelope`](msg/ProtoEnvelope.msg) 中收发：

```text
string proto_type   # 必须与配置主题的完整 Protobuf 消息名一致，如 "lidar.PointCloud"
uint8[] payload     # 单条序列化后的 Protobuf 二进制字节流
```

核心协议定义请阅读 [`proto/`](proto/)文件夹，简要说明如下：

- `common.proto`：公共基础类型——`Header`（纳秒时间戳 `stamp_ns`、坐标系 `frame_id`、单主题递增序号 `sequence_id`）、`Pose`（位姿）、`MapIdentity`（地图唯一 ID 与修订号）、`TransformTree`（静态坐标树）。
- `visual.proto`：`ImageFrame`（图像帧）、`CameraInfo`（相机内参）、`FrameMetadata`（RGB/Depth 采集时间与有效性元数据）。
- `lidar.proto`：`PointCloud`（含 `layout_id`、`scan_start_ns`、`scan_end_ns`、`deskewed`、`tracking_valid`、`map_identity`）、`FrameMetadata`。
- `motion.proto`：`Odometry`（里程计位姿与速度）。
- `fusion.proto`：`FrameMetadata`（记录相机-雷达配对时间差 `pair_delta_ms`、成功上色点数 `colored_points/total_points` 及失败原因）。
- `mapping.proto`：`OccupancyGrid`（2D 栅格地图，`-1` 表示未探索未知区域，绝不静默当成空闲区域）、`MappingStatus`（后端建图与定位健康状态）。
- `runtime.proto`：`RuntimeConfiguration`（锁定本次运行所用的标定与时间模型的哈希指纹）。


### 4.2 标准 ROS 2 主题一览

所有业务主题遵循 `<send_node>-<proto_type>-<suffix>` 逻辑命名并映射为全局唯一的 ROS 2 路径（详见 [`config/`](config/)）：

| 主题 ID | ROS 2 主题名 | Protobuf 类型 | 发布模块 | QoS 配置 | 坐标系 |
| --- | --- | --- | --- | --- | --- |
| `configuration` | `/config/runtime/RuntimeConfiguration/active` | `runtime.RuntimeConfiguration` | `config` | `configuration` | `base_link` |
| `static_tf` | `/calibration/common/TransformTree/static` | `common.TransformTree` | `calibration` | `static_tf` | `base_link` |
| `rgb` | `/vision/visual/ImageFrame/rgb` | `visual.ImageFrame` | `vision` | `sensor_stream` | `camera_color_optical_frame` |
| `depth` | `/vision/visual/ImageFrame/depth` | `visual.ImageFrame` | `vision` | `sensor_stream` | `camera_color_optical_frame` |
| `rgb_info` | `/vision/visual/CameraInfo/rgb` | `visual.CameraInfo` | `vision` | `sensor_stream` | `camera_color_optical_frame` |
| `depth_info` | `/vision/visual/CameraInfo/depth` | `visual.CameraInfo` | `vision` | `sensor_stream` | `camera_color_optical_frame` |
| `camera_meta` | `/vision/visual/FrameMetadata/rgbd` | `visual.FrameMetadata` | `vision` | `metadata_stream` | `camera_color_optical_frame` |
| `lidar_points` | `/lidar/lidar/PointCloud/processed` | `lidar.PointCloud` | `lidar` | `sensor_stream` | `lidar_link` |
| `lidar_meta` | `/lidar/lidar/FrameMetadata/processed` | `lidar.FrameMetadata` | `lidar` | `metadata_stream` | `lidar_link` |
| `odom` | `/lidar/motion/Odometry/rig` | `motion.Odometry` | `lidar` | `motion_stream` | `odom` |
| `fused_points` | `/fusion/lidar/PointCloud/colored` | `lidar.PointCloud` | `fusion` | `sensor_stream` | `lidar_link` |
| `fusion_meta` | `/fusion/fusion/FrameMetadata/result` | `fusion.FrameMetadata` | `fusion` | `metadata_stream` | `lidar_link` |
| `sparse_depth` | `/fusion/visual/ImageFrame/sparse_depth` | `visual.ImageFrame` | `fusion` | `sensor_stream` | `camera_color_optical_frame` |
| `map_2d` | `/mapping/mapping/OccupancyGrid/map2d` | `mapping.OccupancyGrid` | `mapping` | `map_output` | `map` |
| `map_3d` | `/mapping/lidar/PointCloud/map3d` | `lidar.PointCloud` | `mapping` | `map_output` | `map` |
| `mapping_status` | `/mapping/mapping/MappingStatus/status` | `mapping.MappingStatus` | `mapping` | `map_output` | `map` |

### 4.3 紧凑二进制点云布局

点云均采用小端序（`little-endian`）、`height=1` 的无填充紧凑字节布局：

| `layout_id` | 步长 (`point_step`) | 字段与字节偏移 | 语义约束 |
| --- | ---: | --- | --- |
| `processed_lidar` | **24 B** | `x`(F32@0), `y`(F32@4), `z`(F32@8), `intensity`(F32@12), `time_offset_ns`(U32@16), `source_id`(U16@20) | 帧头时间戳为 `scan_end_ns`，每点采集时间 = `scan_start_ns + time_offset_ns` |
| `fused_lidar` | **32 B** | 继承 `processed_lidar` 前 24 B + `rgba`(U32@24), `color_valid`(U8@28) | 严格保留原始输入几何；有效着色为 `0xAARRGGBB`，无效着色置 `rgba=0` 且 `color_valid=0` |
| `map_xyzrgb_v1` | **16 B** | `x`(F32@0), `y`(F32@4), `z`(F32@8), `rgba`(U32@12) | 位于 `map` 坐标系，须携带 `MapIdentity`；`alpha=255` 为有效色，`alpha=0` 为未着色几何点 |

---

## 5. 配置文件与核心算法参数

### 5.1 全局契约配置（`config/`）

项目的所有公共主题、通信 QoS 策略与校验规范都集中在 `config/` 目录，由 [`config/manifest.yaml`](config/manifest.yaml) 统一加载 8 份配置文件：
`common.yaml`、`transport.yaml`、`visual.yaml`、`lidar.yaml`、`fusion.yaml`、`mapping.yaml`、`recording.yaml`、`calibration.yaml`。

### 5.2 前端、融合与后端核心参数

| 模块与配置文件 | 关键参数 | 默认值 | 作用说明 |
| --- | --- | --- | --- |
| **前端运动估计**<br>`offline_perception/frontend.yaml` | `registration_library` | `PCL_1.12.1_GeneralizedIterativeClosestPoint` | GICP 几何配准后端 |
| | `initialization_imu_samples` / `gravity_mps2` | `200` / `9.80665` | 静止 1 s（200 Hz）重力方向初始化 |
| | `registration_voxel_m` / `submap_voxel_m` / `output_voxel_m` | `0.12` / `0.08` / `0.04` m | 配准、子图（上限 250,000 点）与输出降采样分辨率 |
| | `max_correspondence_distance_m` / `registration_max_iterations` | `0.35` m / `40` | GICP 对应点搜索距离与最大迭代步数 |
| | `registration_fitness_failure_m2` / `velocity_correction_gain` | `0.04` m² / `0.25` | 配准失效阈值与速度修正增益 |
| | `maximum_imu_gap_ns` / `seed` / `threads` | `15,000,000` ns / `5910` / `1` | IMU 最大时间间隔保护与单线程确定性种子 |
| **跨模态点云融合**<br>`offline_perception/fusion.yaml` | `maximum_pair_delta_ns` | `33,000,000` ns (33 ms) | LiDAR 与 RGB-D 最大允许时间差 |
| | `occlusion_tolerance_m` | `0.03` m | 深度一致性遮挡过滤容差 |
| | `preserve_input_geometry` | `true` | 禁止丢弃或四舍五入原始点坐标 |
| **后端动态持久性过滤**<br>`offline_mapping/native_adapter.yaml` | `persistence_voxel_m` | `0.10` m | 观测空间体素网格分辨率 |
| | `persistence_window_scans` / `persistence_minimum_observations` | `5` 帧 / `3` 次 | 5 帧滑窗内至少观测到 3 次才保留为静态结构 |
| | `persistence_maximum_voxels` | `500,000` | 活跃体素容量上限 |
| **后端 RTAB-Map 建图**<br>`offline_mapping/backend.yaml` | `publish_tf` | `false` | 禁用 RTAB-Map 异步重标时间戳的 TF 线程，改由 `backend_export`（`publish_committed_tf:=true`）发布严格同时间戳的已提交 `map -> odom` 校正 |
| | `Grid/CellSize` / `Grid/RangeMax` / `Grid/3D` | `0.05` m / `40.0` m / `true` | 5 cm 3D/2D 地图栅格分辨率与最大有效距离 |
| | `Kp/NNStrategy` / `Vis/CorNNType` | `'3'` / `'3'` | 精确最近邻匹配（避免随机化 ANN 词典漂移） |
| | `Kp/Parallelized` / `Mem/CompressionParallelized` | `'false'` / `'false'` | 串行词典与压缩保障多次运行严格确定性 |
| | `RGBD/ProximityBySpace` / `RGBD/ProximityByTime` | `'false'` / `'false'` | 禁用近邻空间替代，保留全局视觉闭环检索 + 几何验证 |

### 5.3 内置数据集规格与标定外参

项目内置两套按统一标准脱敏的合成测试数据集（均在 `offline/profiles/datasets.yaml` 中注册）：

| 数据集 ID | 场景特点与验证目标 | 帧数（LiDAR / RGB-D / IMU） | 关键时序与外参特征 |
| --- | --- | --- | --- |
| `synthetic_dynamic_warehouse_v1`（默认） | 合成动态仓库（24.00 s，轨迹全长 8.633 m），含动态目标与多处闭环区域；默认启用持久性动态过滤 | 240 LiDAR（20,267,995 点）/ 720 RGB-D / 4,801 IMU | `rgb_depth_offset_ns = 0`；`inputs.mcap` 含 4,322 条消息 |
| `synthetic_6dof_async_v1` | 6-DoF 异步曝光场景（10.00 s），含大倾角 6-DoF 运动、RGB/Depth 8 ms 异步曝光与 LiDAR/RGB 16.67 ms 异步偏移；验证去畸变与采集时刻关联 | 100 LiDAR（8,445,209 点）/ 300 RGB-D / 2,001 IMU | `rgb_depth_offset_ns = 8,000,000`；`lidar_link` 带 45° 俯仰外参；`inputs.mcap` 含 1,802 条消息 |

通用观测文件与脱敏标准（两套数据集一致）：

| 传感器/文件 | 规格 | 脱敏与访问约束 |
| --- | --- | --- |
| 原始 LiDAR (`raw/lidar/*.npz`) | 96×892 半球扫描，10 Hz，100 ms/帧 | 仅保留 5 个观测数组（`xyz`, `intensity`, `ring`, `time_offset_ns`, `timestamp_ns`） |
| 原始 IMU (`raw/imu.csv`) | 200 Hz（5 ms 步长），含噪三轴陀螺/加计 | 仅保留 7 列观测（无真值列） |
| 彩色相机 (`rgb/*.png`) | 1280×720 `rgb8`，30 Hz，`fx=fy=700.0`，`cx=639.5, cy=359.5`，零畸变 | 白名单只读观测 |
| 深度相机 (`depth/*.npz`) | 1280×720 `32FC1`，30 Hz，单位米，光学 `z` 轴，`NaN` 表示无效 | 白名单只读观测 |
| 静态外参树 (`calibration.yaml`) | `base_link → camera_color_optical_frame` `[0.12, 0.0, 0.35]` m；`base_link → lidar_link` `[0.0, 0.0, 0.40]` m 等 | 合成解析外参（`hardware_calibration_valid: false`，严禁直接用于实体硬件） |
| 参考记录与真值（仅 `--reference`） | `inputs.mcap` 与 `ground_truth/trajectory.csv` | 默认 `estimate` 路径禁止访问 |

---

## 6. 代码目录结构

| 目录 / 文件 | 构建与角色 | 用途说明 |
| --- | --- | --- |
| `start.sh`、`requirements.txt` | 根入口 | 一键环境安装、编译、测试、演示与快照查看；Python 离线依赖清单 |
| `CMakeLists.txt`、`package.xml`、`proto/`、`msg/`、`examples/` | `indoor_sensing_msgs` (ament_cmake) | Protobuf 业务协议、`ProtoEnvelope.msg`、C++/Python 编解码器与 `schema/indoor.desc` |
| `config/` | 静态契约 | `manifest.yaml` 与 8 份全局接口/录制/标定配置 |
| `offline/include/` | 统一 C++17 头文件目录 | 按子模块集中存放 `.hpp` 头文件：`inputs/proto_codec.hpp`、`perception/{frontend,fusion}.hpp`、`mapping/{acquisition,persistence}.hpp` |
| `offline/src/offline_inputs` | ament_python | 观测白名单读取器 `ObservationReader`、参考回放 `reference.py`、MCAP 读写与 ROS 适配 |
| `offline/src/offline_perception` | ament_cmake (C++17) | `estimate_worker`（IMU+去畸变+PCL GICP）、`fusion_worker`（采集时刻投影着色）与单元控制测试 |
| `offline/src/offline_mapping` | ament_cmake (C++17) | `native_adapter`（时间关联+体素持久性过滤）、`backend_main`、`backend_export` 与单元控制测试 |
| `offline/src/offline_evaluation` | 独立 Python 工具库（非 colcon 包） | 可复用的契约、几何变换与失败关闭（fail-closed）指标评估函数，供二次开发/评测调用，默认演示链不直接导入 |
| `offline/tools/`、`offline/demo/`、`offline/profiles/` | 调度与配置 | `estimate_offline.py`、`fuse_offline.py`、`backend_offline.py`、`view_run.py`、`archive.rviz` 与 Fast DDS 本地配置 |
| `datasets/` | 本地只读测试集（已 `.gitignore`） | 包含 `synthetic_dynamic_warehouse_v1`（240 帧动态仓库）与 `synthetic_6dof_async_v1`（100 帧 6-DoF 异步曝光）两套脱敏观测及带标签参考数据 |
| `docs/` | 本地过程与报告文档（已 `.gitignore`） | 审查记录、演示报告、分析图件、审计证据与项目正式报告（不随源码同步至远端） |

---

## 7. 基础测试与验证

```bash
./start.sh test
```

该命令在 3 个构建目录中依次运行 CTest，共执行 **5 项 C++ 自动化控制测试**（全部通过）：

| 构建目录 | CTest 名称 | 验证内容 |
| --- | --- | --- |
| `build/indoor_sensing_msgs` | `protobuf_envelope_roundtrip` | `ProtoEnvelope` 与 Protobuf 序列化/反序列化往返一致性 |
| `offline/build/offline_perception` | `frontend_analytic_controls` | 前端 IMU 传播、运动去畸变与位姿估计解析控制 |
| `offline/build/offline_perception` | `fusion_analytic_controls` | 采集时刻位姿插值、投影精度、深度遮挡与几何保真控制 |
| `offline/build/offline_mapping` | `persistence_analytic_controls` | 体素持久性滑窗动态过滤边界、容量异常安全与静态保真控制 |
| `offline/build/offline_mapping` | `acquisition_temporal_controls` | 后端私密 RGB-D 采集时间关联与时间单调性控制 |

### 回归验证结果

| 测试场景与路径 | 有效 / 融合 / 提交帧数 | 3D 地图点数 | 2D 占据栅格（0.05 m） | SE(3) 对齐 APE RMSE |
| --- | ---: | ---: | --- | ---: |
| `synthetic_dynamic_warehouse_v1` (`estimate`) | 240 / 240 / 240 | 312,177 | 281 × 222 | **4.456 mm** |
| `synthetic_6dof_async_v1` (`estimate`) | 100 / 100 / 100 | 106,301 | 203 × 143 | **3.656 mm** |
| `synthetic_6dof_async_v1` (`reference`) | 100 / 100 / 100 | 122,710 | 203 × 143 | **3.113 mm** |

> CTest 验证核心算法单元与编解码正确性；完整的端到端 ROS 2 / RTAB-Map 建图与地图导出路径请自行通过 `./start.sh demo --dataset <ID> --headless` 验证。所有构建、日志、运行输出、本地过程文档与大型合成数据均已被 `.gitignore` 排除。

---

## 8. 常见问题与故障排查（Q&A）

1. **提示 `IndoorSensing is already using domain 218.`**  
   同一台机器上已有正在运行的演示进程（或持有 `/tmp/indoorsensing-<UID>-218.lock`）。请先关闭前一次 RViz/演示进程，或使用其他域运行：`INDOOR_ROS_DOMAIN_ID=217 ./start.sh demo`。
2. **提示 `ROS 2 setup not found at /opt/ros/humble/setup.bash`**  
   请确认已安装 `ros-humble-ros-base` 等依赖；若安装在自定义路径，通过 `ROS_SETUP=/path/to/setup.bash ./start.sh build` 指定。
3. **无图形界面或 SSH 终端运行 `./start.sh demo` 报 `A graphical session is required`**  
   请改用 `./start.sh demo --headless` 完成全流程建图和归档检查，随后直接查看生成的 `offline/runs/<run-id>/maps/current/map.pgm` 与 `map.pcd`，或在有图形桌面时使用 `./start.sh view <run-id> current` 回看。
4. **Bubblewrap (`bwrap`) 报错无法创建命名空间**  
   `estimate_offline.py` 与 `fuse_offline.py` 强制使用 `bwrap --unshare-all` 隔离 C++ worker。请确认未在禁用用户命名空间的受限容器中运行（检查 `sysctl kernel.unprivileged_userns_clone` 或容器 `--cap-add` / AppArmor 策略）。
5. **软件 OpenGL 环境下开启原始深度图层或 2D 占据图层出现崩溃/着色器报错**  
   在无硬件 GPU 的软件 OpenGL 渲染环境下，RViz 的原始 `Actual optical-z depth`（`32FC1`）图层可能触发 `SIGSEGV`，原始 `Occupancy` 图层可能报告索引纹理着色器错误。请保持这两项关闭，改用 `archive.rviz` 内置的便携 RGB8 预览图层（`Portable depth preview` 与 `Portable occupancy preview`，由 `view_run.py --display-previews` 自动发布）或直接查看 `maps/current/map.pgm`。
6. **能否将本项目的合成标定参数直接部署到真实机器人硬件？**  
   **不能**。内置 `calibration.yaml` 显式标记 `synthetic: true`、`hardware_calibration_valid: false`，`offline.yaml` 禁用硬件节点且未对实时吞吐量与真实传感器噪声做硬件验收。

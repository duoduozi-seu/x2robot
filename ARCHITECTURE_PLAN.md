# EX001 货架订单盒抓取系统（`grasp_box`）架构设计与实施计划

> **文档状态**：架构设计阶段（仅规划系统边界、容器拓扑、模块分层、坐标变换链与接口契约，**暂不落笔写业务代码**）  
> **适用实机**：EX001 DVT1（SN `XREX21ZD2605060653`，双 6-DOF HY_1.0 臂，G 型夹爪 `rm001_g1_dvt1`，CAN 升降腰 `lift_joint`，Orbbec RGB-D 相机 + 腕部/BEV 鱼眼相机）  
> **核查日期**：2026-12-04

---

## 核心设计结论速览

| 议题 | 结论与建议 |
| --- | --- |
| **1. 现有系统本质** | 宿主机运行 Ubuntu 24.04 + Docker + Portainer，将整机能力拆分为 `ex001`（本体/驱动/SDK/MoveIt）、`ex001_turing`（定位/导航/感知/夹爪碰撞检测）、`agent` 等约 40 个容器。容器间通过 **`network_mode: host` + ROS 2 Jazzy + CycloneDDS（回环 `lo`，`ROS_DOMAIN_ID=0`）** 通信；仅最底层 `lift_waist` 与 `ex001_app` 之间通过 `/tmp/iceoryx2` 共享内存交换实时 CANopen 数据。 |
| **2. 宿主机 ROS 2 环境** | **完全不依赖、不使用宿主机 `/opt/ros/jazzy`**。宿主机缺少 `colcon`、`rosdep`、厂商自定义接口包（`protocol`、`x2robot_msgs`、`orbbec_camera_msgs`）、URDF/Mesh 与 MoveIt 依赖；宿主机仅承担 Docker 引擎、源码/模型持久化存储与 X11 桌面显示职责。 |
| **3. 新建 Docker 是否合理？** | **总体方向完全正确（符合原厂微服务与 OTA 隔离最佳实践），但需避免“重复造开发容器”和“按节点过度拆分容器”**：<br>① **开发态**：直接复用并扩展已有的 `seu-development`（`seu-ex001-dev`）容器，把 AprilTag / 3D 网格依赖固化到 Dockerfile；<br>② **运行态**：新增 **1 个独立的业务运行容器**（如 `seu-grasp_box`）以独立 Compose 项目托管整套 `grasp_box` ROS 2 节点，不侵入 Portainer 原厂栈，也不把每个节点拆成一个独立容器。 |
| **4. 抓取服务最佳实践** | **「MoveIt 全局避障规划（仅规划 `plan_only`，实时注入货架 3D 碰撞模型） + 可插拔 `MotionExecutor` 抽象层（主路径走原厂官方 SDK Mode 1：`left/right_arm_joint_controller` + `lift_absolute_movej_controller` + `left/right_gripper_controller`）」**。<br>该方案是当前 EX001 系统上唯一同时满足 **① 货架外部避障、② 升降腰与双臂/夹爪协同、③ 严格遵循原厂模式状态机（不改原厂容器/不踩回零模式坑）、④ 可平滑扩展视觉伺服与多种执行后端** 的最佳实践。 |
| **5. 当前实机关键发现** | ① `camera_head_front`（1280×720）TF 链完整，作为主识别相机（但外参标定表 `calibration_flag=0`，需预留外参微调偏置）；`camera_chest_front` 目前为**孤立 TF 子树**，不建议作为主相机；腕部双鱼眼相机已有出厂手眼标定（`calibration_flag=1`），适合作为二期近距闭环微调扩展。<br>② 所有末端控制目标为 `{left,right}_arm_link6`（法兰），需叠加 `/opt/xr/config/calibration/gripper_tcp.yaml`（`[0.215, 0.0, -0.01]` m）换算到夹爪指尖 TCP。<br>③ `myworkspace-dev-1` 当前重复运行了 `ros2 run hal hal`，与 `ex001-hal-1` 冲突，上线前建议排查清理。 |

---

## 一、现有机器多 Docker 系统架构全景

### 1.1 系统总体架构图（含新增 `grasp_box` 定位）

```mermaid
flowchart TB
    subgraph HOST["宿主机 Ubuntu 24.04（仅提供 Docker 引擎 / 源码与配置持久化 / X11 显示；不使用宿主机 ROS 2）"]
        FS_CFG["/opt/xr/config (ro)<br/>hardware_config / calibration / cyclonedds.xml"]
        FS_WS["/home/xr/seu_ws<br/>源码 / 货架 3D 模型 / 编译产物"]
        PORTAINER["Portainer (:9000 / :9443)<br/>管理原厂 Compose 栈 57/58/59"]
    end

    subgraph NEW_STACK["★ 新增独立扩展栈：seu-grasp-box（非特权 / 继承 ex001 原厂镜像 digest / network_mode: host）"]
        direction LR
        ORCH["任务编排层<br/>grasp_box_orchestrator<br/>(FSM + ROS Action/Service)"]
        PERC["感知层<br/>grasp_box_perception<br/>(AprilTag + PnP/多Tag滤波)"]
        SCENE["场景与几何层<br/>grasp_box_scene<br/>(货架 3D 模型 + SE3 变换<br/>+ MoveIt PlanningScene)"]
        PLAN["规划层<br/>grasp_box_planner<br/>(升降优化 + IK + OMPL<br/>+ 笛卡尔直线进退)"]
        EXEC["执行与安全层<br/>grasp_box_executor<br/>(ModeGuard + 插件化执行器<br/>+ 夹爪/升降/碰撞看门狗)"]
        ORCH --> PERC --> SCENE --> PLAN --> EXEC
    end

    BUS(("ROS 2 Jazzy + CycloneDDS 通信总线<br/>network_mode: host | 接口 lo | ROS_DOMAIN_ID=0"))

    subgraph EX001["原厂栈 1：ex001（Portainer Stack 57，29 个运行容器，核心镜像 ex001:v26.06.03.14）"]
        APP_MGR["ex001-application-1<br/>整机状态机 / SDK 模式切换<br/>/application/switch_sdk_controller_mode"]
        MOVEIT["ex001-moveit_servo-1<br/>move_group (OMPL/IK/PlanningScene)<br/>+ moveit_server_node<br/>(注: controller_manager=empty 仅规划)"]
        CONTROL["ex001-ex001_app-1<br/>x2robot_control_node (250Hz ros2_control)<br/>safety_controller + realtime_controller_manager<br/>robot_state_publisher + joint_state_publisher"]
        LIFT_SHM["ex001-lift_waist-1<br/>CANopen 升降腰主站"]
        HAL["ex001-hal-1<br/>头部云台 / 电池 / 底盘底层"]
        CAM_HEAD["ex001-head_camera-1<br/>Orbbec DCW2 (1280x720 RGB-D)<br/>★主识别相机（TF 链完整）"]
        CAM_OTHER["ex001-chest_camera-1 (孤立TF)<br/>ex001-base_camera-1 / lidar_drivers"]
        TELEOP["ex001-teleoperation-1<br/>发布腕部 usb_cam1/3 & BEV 图像"]
        GATEWAY["外部网关与工具<br/>sdk_server (:50051 gRPC) | rosbridge (:9090)<br/>foxglove (:8765) | lichtblick (:8090) | webui"]
        INFER["ex001-robot_client-1<br/>x2robot_infer + 200Hz action_dispatcher"]
    end

    subgraph TURING["原厂栈 2：ex001_turing（Portainer Stack 58，7 个容器，ex001_turing:EX001_v00.19.03）"]
        NAV["localization / navigation (Nav2) / pose_tracker"]
        PERC_T["perception / bev_detection / task_manager"]
        COLL_T["gripper_collision_detection<br/>实时输出 /arm/collision_status & distance"]
    end

    subgraph OTHER["其他栈"]
        AGENT["agent-worker-1 (Stack 59)"]
        DEV["seu-development-dev-1<br/>(开发编译 / RViz2 调试)"]
        MYWS["⚠ myworkspace-dev-1<br/>(异常: 重复运行 hal，建议清理)"]
    end

    HW[["物理硬件层<br/>CAN1/CAN2 双 6DOF 臂 + RM001 夹爪 + CAN3 升降腰 + 头部云台 + 相机/雷达"]]

    FS_CFG -.->|只读挂载| NEW_STACK
    FS_WS -.->|挂载源码与货架模型| NEW_STACK
    FS_WS -.->|挂载| DEV

    NEW_STACK <--> BUS
    APP_MGR <--> BUS
    MOVEIT <--> BUS
    CONTROL <--> BUS
    HAL <--> BUS
    CAM_HEAD --> BUS
    CAM_OTHER --> BUS
    TELEOP <--> BUS
    GATEWAY <--> BUS
    INFER <--> BUS
    NAV <--> BUS
    PERC_T <--> BUS
    COLL_T <--> BUS
    DEV <--> BUS

    LIFT_SHM <==>|"/tmp/iceoryx2 实时共享内存"| CONTROL
    CONTROL <==> HW
    LIFT_SHM <==> HW
    HAL <==> HW
    CAM_HEAD <==> HW
```

### 1.2 现有 5 个 Docker Compose 栈分工与核查事实

| Compose 项目名 | 管理方式 | 容器数 | 核心镜像 | 职责摘要 | 与 `grasp_box` 的关系 |
| --- | --- | --- | --- | --- | --- |
| `ex001` | Portainer Stack 57 | 29 运行 + 1 已退出 init | `ex001:v26.06.03.14` 等 | 本体控制（ros2_control 250Hz）、升降 CANopen、HAL、MoveIt、相机/雷达驱动、应用状态机、gRPC SDK、Web/可视化桥、推理分发 | **直接依赖底层服务**：订阅相机与状态/TF、调用 MoveIt 规划服务、调用 `application` 模式切换、向 `ex001_app` 控制器下发指令 |
| `ex001_turing` | Portainer Stack 58 | 7 运行 | `ex001_turing:EX001_v00.19.03` | SLAM 定位、Nav2 导航、语义/代价地图、鱼眼 BEV、**夹爪视觉碰撞检测**、任务接口 | **协同集成**：复用 `/arm/collision_status` 安全看门狗；未来与 Nav2 `/navigate_to_pose` 联动实现“移动-对准-抓取”全流程 |
| `agent` | Portainer Stack 59 | 1 运行 | `ex001:v26.06.03.14` | 云端 Agent 启动入口 | 未来可作为上位机订单任务调用方，调用 `grasp_box` 的 Action |
| `portainer` | `/home/xr/workspace/portainer` | 1 运行 | `portainer-ce:2.27.6` | 原厂栈可视化编排 | 不强耦合；`grasp_box` 用独立 Compose 管理，运维稳定后也可导入 Portainer |
| `seu-development` | `/home/xr/seu_ws/docker/dev/compose.yaml` | 1 常驻 | `seu-ex001-dev:2026-12-04` | 已建好的非特权开发/RViz2 调试容器 | **开发期直接复用**，不重复搭建第二套开发容器 |
| `myworkspace` | `/home/xr/myworkspace/docker-compose.yml` | 1 运行 | `mydocker-image:v1` | 历史实验容器（**当前启动命令为 `ros2 run hal hal`**） | **风险项**：与 `ex001-hal-1` 双实例冲突，建议排查后停止或改回空 shell |

### 1.3 为什么不要使用宿主机 `/opt/ros/jazzy`

核查确认宿主机虽已安装 `/opt/ros/jazzy`，但存在以下硬伤，**架构上彻底隔离宿主机 ROS 2**：
1. **缺少原厂接口与 ABI 匹配保障**：宿主机无 `protocol`、`x2robot_msgs`、`orbbec_camera_msgs` 的匹配二进制接口，也无 `ex001_robot_description`、`ex001_moveit_config` 的模型与网格资源。
2. **缺少编译与算法工具链**：宿主机无 `colcon`、`rosdep`、`moveit`、`pinocchio` 等。
3. **升级与污染风险**：直接在宿主机装 Python/APT 依赖会污染机器人底包环境，而容器基于原厂镜像 digest 固定，升级和回滚都可控。

---

## 二、容器化扩展方案评审：新建 Docker 是否合理？

### 2.1 结论：方向完全符合原厂设计理念，但需精准界定容器粒度

你判断“通过独立 Docker 扩展新功能是原厂预期的最佳实践”**在架构原则上是正确的**，原因有四：
1. **与原厂微服务拓扑完全一致**：原厂本身就是用 `ex001` 同一份基础镜像，通过多个 `network_mode: host` + 同 `CYCLONEDDS_URI` 的容器按业务解耦。
2. **OTA 安全与零侵入**：宿主机有 `xr_otad.service`，原厂升级 `ex001` / `ex001_turing` 栈时不会覆盖我们的独立 Compose 项目与 `/home/xr/seu_ws`。绝对不能把业务代码塞进 `ex001-tools-1` 或改动原厂容器内部文件。
3. **天然继承全部原厂 ROS 2 接口与资产**：`FROM acr-sz.x2robot.com/glcr/xr/runtime/ex001@sha256:3ff70645...` 可零成本获得与当前实机 100% 同版本的 `protocol`、`x2robot_msgs`、`ex001_robot_description`、`ex001_moveit_config`、`moveit_py`、`pinocchio`、`cv2`（4.6.0，已含 `cv2.aruco`）、`scipy`、`tf2_ros`。
4. **最小权限原则**：`grasp_box` 只需 ROS 2 网络通信，**不需要 `privileged: true`、不需要挂载 `/dev`、不需要 `/tmp/iceoryx2` 共享内存、不需要挂载宿主机 `/opt/xr/bot`**（挂载宿主机 `/opt/xr/bot` 反而会遮蔽镜像内的编译产物）。

### 2.2 需要指出的 3 个潜在“不合理/过度设计”陷阱与纠正方案

| 潜在误区 | 为什么不合理 | 推荐的最佳实践做法 |
| --- | --- | --- |
| **误区 1：为 `grasp_box` 另建一套全新的开发容器** | `/home/xr/seu_ws/docker/dev/` 已经搭好了与原厂 digest 对齐、支持 X11 RViz2、非特权 `xr(1000:1000)`、自动 source `/opt/xr/bot/setup.bash` 和 `seu_ws/install/local_setup.bash` 的 `seu-development` 容器。再建一套开发容器会造成镜像重复和环境分裂。 | **“一套镜像分层 + 开发/运行双角色”**：在 `seu-ex001-dev` 基础之上（或统一由 `docker/grasp_box/Dockerfile` 基于原厂 digest 构建，追加 `pupil-apriltags`、`trimesh` 等算法依赖）：<br>• **开发态**：复用 `seu-development`（交互式 shell + `colcon build --symlink-install` + `rviz2`）；<br>• **运行态**：新增 1 个独立服务 `seu-grasp-box`（`docker/grasp_box/compose.yaml`，独立 Compose 项目名 `seu-grasp`，`restart: unless-stopped`），自动执行 `ros2 launch grasp_box_bringup grasp_box.launch.py`。 |
| **误区 2：把 AprilTag、坐标计算、MoveIt 规划、执行器拆成 4 个 Docker 容器** | 同机 `host` 网络下，把同一业务域的几个紧耦合 Python/C++ 节点拆进多个容器既不带来硬件隔离，又增加镜像管理、日志追踪与启动时序复杂度。 | **1 个业务容器 + ROS 2 内部多节点/ComposableNode 解耦**。节点边界靠 ROS 2 Topic/Service/Action 和包结构保证；容器边界按“独立业务子系统（抓取子系统）”划分。将来如果引入重型深度学习模型（需独立 CUDA/PyTorch 环境）时，再把推理服务单独拆出第二个容器。 |
| **误区 3：为了修 MoveIt `/execute_trajectory`，去停掉并替换原厂 `ex001-moveit_servo-1` 容器** | 替换原厂容器会和 Portainer 的 `unless-stopped` 策略、原厂回零流程（`manager.conf` 中的 `PLANNER_TYPE_MOVEIT` 依赖 `moveit_server_node.py`）以及 OTA 升级产生冲突，维护成本极高。 | **零改动原厂容器**：`ex001-moveit_servo-1` 虽然设了 `moveit_controller_manager: empty` 导致标准 `/execute_trajectory` 不可用，但它的**全部规划服务**（`/apply_planning_scene`、`/compute_ik`、`/plan_kinematic_path`、`/compute_cartesian_path`、`/move_action` `plan_only=True`）均完好可用！我们的容器只调用其规划能力，轨迹执行由我们容器内的 `MotionExecutor` 经原厂官方 SDK 控制器完成。 |

### 2.3 新容器运行环境与镜像依赖契约

- **基础镜像**：锁定原厂同版本 digest `acr-sz.x2robot.com/glcr/xr/runtime/ex001@sha256:3ff70645acb760e38472b619382e46486a42acfbceea57d3f8808bce9c5b8f9f`
- **增量依赖（写入 Dockerfile，禁止容器内手工 `pip install`）**：
  - AprilTag 高精度检测：`pupil-apriltags`（C 实现，亚像素角点精度与遮挡鲁棒性显著优于 OpenCV 4.6 `cv2.aruco`；保留 `cv2.aruco` 作为零依赖回退后端）
  - 3D 货架模型加载：`trimesh`（读取 STL/OBJ/PLY 网格，提取碰撞体/生成 MoveIt `shape_msgs/Mesh`）
  - 数学/变换工具：`scipy`、`numpy`、`pinocchio`（原厂镜像已内置，无需重装）
- **网络与 DDS 契约**：`network_mode: host`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`ROS_DOMAIN_ID=0`、`CYCLONEDDS_URI=file:///opt/xr/config/cyclone_uri/local.cyclonedds.xml`
- **挂载契约**：
  - `/opt/xr/config:/opt/xr/config:ro`（读取 `hardware_config.yaml`、`calibration/gripper_tcp.yaml`、`calibration/<SN>/{intrinsics,external_params}.yaml`、CycloneDDS 配置）
  - `/home/xr/seu_ws:/home/xr/seu_ws`（开发态 rw；部署态可仅挂载 `install/`、`config/`、`assets/shelves/` 与 `logs/`）
- **权限与安全**：`user: "1000:1000"`、`privileged: false`、不映射 `/dev` 与 `/tmp/iceoryx2`。

---

## 三、抓取控制实现路径深度对比与最佳实践选型

### 3.1 货架抓取场景在 EX001 上的 5 个实机约束（必须先认清再选型）

通过对本机运行容器与配置的逐项核查，货架盒抓取必须同时满足以下 5 个硬约束：

1. **外部货架避障（最核心安全需求）**：货架有顶板、底板、侧立柱、背板及相邻料盒。机械臂从初始姿态伸入货架格抓取并抽出时，必须将**已有货架 3D 模型**实时纳入碰撞检测，否则纯笛卡尔直插或关节直线插补极易撞击货架横梁或立柱。
2. **升降腰（`lift_joint`）与 6-DOF 双臂协同**：货架多层分布在不同高度，而单臂 6-DOF 固定高度下工作空间有限，必须先调节 `lift_joint`（行程 `[0.0, 0.78]` m）到最佳作业高度。注意 **`ex001_robot.srdf` 中的 `left_arm` / `right_arm` / `dual_arm` 规划组均不包含 `lift_joint`**，需要规划层显式协同升降高度与臂部 MoveIt 规划。
3. **原厂控制器模式状态机约束（`manager.conf` 实测事实）**：
   - `CONTROL_MODE_JOINT_INFERENCE`（官方 SDK Mode 1）：同步激活 `left/right_arm_joint_controller` + `left/right_gripper_controller` + `lift_absolute_movej_controller`；
   - `CONTROL_MODE_POSE_INFERENCE`（官方 SDK Mode 0）：同步激活 `dual_arm_cartesian_controller` + `left/right_gripper_controller` + `lift_absolute_movej_controller`；
   - `dual_arm_joint_trajectory_controller` **仅绑定在 `CONTROL_MODE_ROBOT_HOMING` / `CONTROL_MODE_ALL_HOMING` 模式中**，且这两个模式在 `manager.conf` 的 `planning_task_configs` 中被配置为**自动执行回零任务**！并且 `realtime_controller_manager` 开启了 `enable_auto_switch_mode: true`，若绕过应用状态机强行用 `ros2 control switch_controllers` 激活轨迹控制器，存在被模式管理器抢回或与整机状态机脱节的风险。
4. **坐标系与 TCP 偏置语义陷阱**：
   - `/left_arm/end_pose`（以及 gRPC `GetEndPose` / `robocontrol`）发布的是相对 `left_arm_neutral` 的位姿；
   - `/whole_body/left_arm/end_pose` 与 `dual_arm_cartesian_controller` 使用 `base_link`；
   - 所有臂控制器指令对应的末端连杆是 **`{left,right}_arm_link6`**（法兰），而非夹爪指尖中心！根据 `/opt/xr/config/calibration/gripper_tcp.yaml`，G 型夹爪 TCP 相对法兰的偏置为 **`x = 0.215 m, y = 0.0 m, z = -0.01 m`**（与 URDF 中 `0.077 + 0.14 = 0.217 m, z = -0.01 m` 一致）。
5. **夹爪控制指令与物理开口非毫米直映**：`/{left,right}_gripper_controller/commands` 接收单元素 `Float64MultiArray`，SDK 限位 `[0.0, 4.5]` 为电机关节量，不是毫米张开宽度，必须经标定映射表换算。

### 3.2 六种抓取调用方式全维度对比

| 方案 | 接口入口 | 外部货架 3D 避障 | 笛卡尔直线进退 | 升降/双臂/夹爪协同 | 原厂状态机兼容性 | 可维护/可扩展性 | 评价 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **方案 1（★推荐）：MoveIt 仅规划（含货架 PlanningScene）+ 解耦执行层（默认 SDK Mode 1 关节流式跟踪）** | 规划：`ex001-moveit_servo-1`（`/apply_planning_scene`、`/compute_ik`、`/plan_kinematic_path`、`/compute_cartesian_path`）<br>模式：`/application/switch_sdk_controller_mode(0, 1)`<br>执行：`/{left,right}_arm_joint_controller/commands` + `/lift_position_controller/commands` + `/{left,right}_gripper_controller/commands` | **强**（货架 Mesh + 目标盒 + 抓取后 `AttachedCollisionObject` 全程避障） | **强**（自由空间 OMPL 避障；进槽/抬升/抽槽用 `/compute_cartesian_path` 直线碰撞规划后转为平滑关节轨迹） | **强**（Mode 1 下 5 个执行控制器原生同步激活） | **极高**（完全走官方应用层模式切换，零改动原厂容器，经 `safety_controller` 实时保护 + ZVD 抑振） | **极高**（规划与执行彻底解耦；支持 Dry-Run 仿真、未来一键切换 Trajectory Action 或视觉伺服后端） | **最佳实践（主推）** |
| **方案 2：MoveIt 厂商封装服务 `/moveit_joint_position_request` 或直接调 `FollowJointTrajectory` Action** | `/moveit_joint_position_request` 或 `/dual_arm_joint_trajectory_controller/follow_joint_trajectory` | 仅关节空间 RRT，难以约束进槽直线路径 | 弱（封装服务不支持笛卡尔路径） | 弱（需脱离官方模式手动切控制器，且 `ROBOT_HOMING` 绑定回零任务） | **中低**（与 `manager.conf` 模式定义存在潜在冲突，且 `ex001-moveit_servo-1` 禁用了标准 `/execute_trajectory`） | 中 | **不作为唯一主路径**，保留为 `MotionExecutor` 的可选插件后端，待实机验证手动切换稳定性后按需开启 |
| **方案 3：纯末端笛卡尔控制器 (`dual_arm_cartesian_controller`) / `action_dispatcher`** | `/{left,right}_arm_cartesian_controller/pose_cmd`（SDK Mode 0）或 `/x2robot/action_chunk/arm1,2` | **无**（内部 QP 仅加载机器人自碰撞 SRDF，看不到货架） | 仅局部短距直线（需步长 `< 0.04m` 避免触发 `jump_detection`） | 强（Mode 0 同步激活升降与夹爪） | 高（但 `action_dispatcher` 耦合在 VLA 推理容器内，不应混用） | 中 | **不适合全局避障抓取**；仅适合作为**二期“近距腕部相机视觉伺服微调（最后 2~5cm）”插件** |
| **方案 4：纯 gRPC SDK (`127.0.0.1:50051`)** | `xr.sdk.RobotControl` + `Left/RightArmController` + `Lift` + `Gripper` | **无**（无 MoveIt 规划与外障检查） | 无全局规划 | 高 | 高（官方跨机/跨语言门面） | 同机容器内反而笨重（本机缺 Python gRPC 生成包，仅 C++ 静态库；`SetEndPose` 无 `frame_id` 语义歧义） | **定位为跨机上位机接口**，不作为同机视觉-规划容器内部控制总线 |
| **方案 5：Python `robocontrol` 库** | `RobotAccessor().get_robot("ex001")` | **无** | 无 | 中 | 中 | **差**（源码实测存在已知缺陷：`async_=False` 未实际发指令、6D/7D 容差维度 bug、不可切换模式、不填 `frame_id`） | **不推荐用于生产代码** |
| **方案 6：rosbridge WebSocket (`:9090`) / 遥操作话题** | JSON WS / `/teleoperation/*` | 无 | 无 | 差 | 低（强依赖遥操主从状态） | 差 | **排除** |

### 3.3 为什么方案 1（混合架构 + 策略模式执行层）是长期演进的最优解？

1. **完美利用已有资产**：你的核心优势是“已有货架 3D 模型 + AprilTag 位置关系”。只有接入 `ex001-moveit_servo-1` 的 `PlanningScene`，才能把货架 3D 模型真正转化为**防碰撞约束**，而不是只用来算一个孤立的目标点！
2. **完全避开原厂固件/模式暗坑**：
   - 不碰 `ex001-moveit_servo-1` 的 `moveit_controller_manager: empty` 问题；
   - 不碰 `dual_arm_joint_trajectory_controller` 与 `HOMING` 模式耦合的风险；
   - 严格通过 `/application/switch_sdk_controller_mode` 切换模式，底层全部经过 `safety_controller`（跟踪误差保护 `0.5 rad`、关节限位、GMO 外力碰撞检测）与 `JointImpedanceController`（MIT 柔顺阻抗 + 重力补偿 + ZVD InputShaper）。
3. **执行层抽象带来极高可扩展性**：规划层只输出标准 ROS 2 `moveit_msgs/RobotTrajectory`（含时间参数化的关节位置/速度/加速度），执行层通过 `MotionExecutor` 抽象接口消化它：
   - 默认启用 `SdkJointStreamExecutor`（50~100Hz 样条重采样平滑流式下发到 `/{left,right}_arm_joint_controller/commands`，内置最大步长限幅、实时跟踪误差看门狗、`/arm/collision_status` 急停熔断）；
   - 开发/无硬件通电时切换为 `DryRunMockExecutor`（仅规划 + RViz 动画回放，零硬件风险）；
   - 未来若原厂开放非回零的轨迹模式，1 行配置即可切到 `FollowJointTrajectoryExecutor`；
   - 未来若在货架窄槽需要 ±2mm 精抓，可无缝在 `APPROACH` 阶段叠加 `CartesianServoExecutor`（利用腕部已标定鱼眼相机做眼在手闭环）。

---

## 四、新系统模块架构、在整机中的位置与三维变换链

### 4.1 `grasp_box` 内部五层模块化架构图

```mermaid
flowchart TB
    CALLER["外部调用方（CLI / WebUI / 订单系统 WMS / Agent / Nav2 调度）"]
    CALLER -->|"Action: /grasp_box/execute_pick<br/>Service: /grasp_box/localize_shelf<br/>Service: /grasp_box/plan_pick_dry_run"| ORCH

    subgraph GRASP_CONTAINER["独立业务容器：seu-grasp-box（ROS 2 Jazzy，挂载 /home/xr/seu_ws 与 /opt/xr/config:ro）"]
        ORCH["1. 任务编排层 (grasp_box_orchestrator)<br/>抓取状态机 FSM · 超时/重试/取消回退 · 状态发布"]

        subgraph PERC_MOD["2. 感知层 (grasp_box_perception)"]
            CAM_ADAPT["CameraSource 适配器<br/>主: camera_head_front (RGB+Info+可选Depth)<br/>扩展: wrist usb_cam1/3 (鱼眼去畸变)"]
            TAG_DET["AprilTagDetector (可插拔)<br/>pupil-apriltags / cv2.aruco<br/>支持单 Tag IPPE + 多 Tag Bundle PnP"]
            POSE_FILT["多帧位姿融合与离群剔除<br/>(SE3 滑动平均 + 重投影误差门限)"]
            CAM_ADAPT --> TAG_DET --> POSE_FILT
        end

        subgraph SCENE_MOD["3. 场景与几何层 (grasp_box_scene)"]
            REG["Shelf & Order Registry<br/>货架 3D Mesh (STL/OBJ)<br/>Tag 在货架的位姿 T_shelf_tag<br/>订单/货位 -> 盒子位姿 T_shelf_box & 尺寸"]
            TF_ENG["SE(3) 坐标变换引擎<br/>统一收敛至 base_link<br/>内置 head_camera 外参微调 + gripper_tcp.yaml"]
            PS_SYNC["PlanningScene 同步器<br/>注入货架 Mesh / 目标盒 / AttachedBox<br/>发布 RViz Marker & 调试 TF"]
            REG --> TF_ENG --> PS_SYNC
        end

        subgraph PLAN_MOD["4. 运动规划层 (grasp_box_planner)"]
            CAND["抓取候选与臂/升降优化器<br/>生成 pre_grasp / grasp / lift_clear / retreat<br/>优选 left/right 臂与最优 lift_joint 高度"]
            M_CLI["MoveIt Planning Client (plan_only=True)<br/>/compute_ik · /plan_kinematic_path (OMPL)<br/>/compute_cartesian_path (直线进槽/抽槽)"]
            CAND --> M_CLI
        end

        subgraph EXEC_MOD["5. 执行与安全层 (grasp_box_executor)"]
            GUARD["RobotModeGuard & Pre-Flight 检查<br/>检查关节/TF/故障状态 + 切换 SDK 模式"]
            M_EXEC["MotionExecutor 抽象接口 (策略模式)<br/>├─ SdkJointStreamExecutor (★主用)<br/>├─ DryRunMockExecutor (离线仿真/演练)<br/>├─ FollowJointTrajectoryExecutor (备选)<br/>└─ CartesianServoExecutor (二期眼在手扩展)"]
            SUB_ACT["子执行器适配<br/>LiftAdapter · GripperAdapter(宽度标定) · HeadAdapter"]
            WD["SafetyWatchdog<br/>监控 /arm/collision_status · 跟踪误差 · 急停/取消"]
            GUARD --> M_EXEC
            GUARD --> SUB_ACT
            WD -.->|急停/中止信号| M_EXEC
        end

        ORCH --> PERC_MOD
        ORCH --> SCENE_MOD
        ORCH --> PLAN_MOD
        ORCH --> EXEC_MOD
        POSE_FILT -->|T_cam_tag / T_cam_shelf| TF_ENG
        TF_ENG -->|T_base_box / T_base_link6 候选| CAND
        M_CLI -->|RobotTrajectory + 目标高度| ORCH
    end

    subgraph VENDOR["现有原厂容器（零修改）"]
        V_CAM["ex001-head_camera-1<br/>/camera_head_front/color/{image_raw,camera_info}"]
        V_TF["ex001-ex001_app-1 (RSP)<br/>/tf, /tf_static, /joint_states"]
        V_MOVEIT["ex001-moveit_servo-1<br/>/apply_planning_scene, /compute_ik,<br/>/plan_kinematic_path, /compute_cartesian_path"]
        V_APP["ex001-application-1<br/>/application/switch_sdk_controller_mode"]
        V_CTRL["ex001-ex001_app-1 (ros2_control)<br/>/{left,right}_arm_joint_controller/commands<br/>/lift_position_controller/commands<br/>/{left,right}_gripper_controller/commands"]
        V_COLL["ex001_turing-gripper_collision_detection-1<br/>/arm/collision_status, /arm/collision_distance"]
    end

    V_CAM --> CAM_ADAPT
    V_TF --> TF_ENG
    PS_SYNC --> V_MOVEIT
    M_CLI <--> V_MOVEIT
    GUARD <--> V_APP
    M_EXEC --> V_CTRL
    SUB_ACT --> V_CTRL
    V_COLL --> WD
```

### 4.2 统一坐标系定义与严格 SE(3) 变换链

**核心约定**：所有货架定位、盒子位姿、碰撞场景和规划目标**全部统一表达在机器人 `base_link` 坐标系**中。
- 原因 1：`base_link` 在机器人底盘静止、升降腰 `lift_joint` 上下运动时**保持不动**，保证“先识别货架 -> 再调升降高度 -> 再规划手臂”期间货架和盒子坐标完全不变。
- 原因 2：`base_link` 与 URDF 根系、MoveIt `move_group`、`/whole_body/{left,right}_arm/end_pose`、`dual_arm_cartesian_controller` 完全同系，彻底规避 `left_arm_neutral` 坐标语义歧义。

完整三维位姿计算链如下（约定 $T_{A}^{B}$ 表示 $B$ 系在 $A$ 系下的齐次变换矩阵）：

```text
[1] 相机观测 AprilTag（支持单 Tag IPPE_SQUARE，强烈推荐货架贴 2~4 个 Tag 做 Multi-Tag PnP 联合求解）
    T_cam_shelf  =  T_cam_tag_i · (T_shelf_tag_i)^(-1)
    （若有多 Tag，则直接把所有可见 Tag 角点在 shelf 系下的已知 3D 坐标送入 solvePnP，精度远高于单 Tag）

[2] 实时 TF2 查表 + 可选外参微调偏置（弥补 head_camera 出厂 calibration_flag=0 的名义 URDF 误差）
    T_base_cam   =  TF2("base_link" <- "camera_head_front_color_optical_frame", stamp=image_stamp) · T_cam_nom_to_cal
    （展开链路：base_link -> chassis_base_link -> lift_link -> head_yaw_link -> head_pitch_link
               -> head_camera_frame_link -> ... -> camera_head_front_color_optical_frame）

[3] 货架坐标系 -> 目标订单盒子坐标系（查货架 3D 模型与订单货位表）
    T_base_shelf =  T_base_cam · T_cam_shelf
    T_base_box   =  T_base_shelf · T_shelf_box

[4] 盒子坐标系 -> 夹爪指尖 TCP 抓取系（由抓取生成器按盒尺寸与货架格净空给出多组候选）
    T_base_tcp_grasp     = T_base_box · T_box_tcp_grasp
    T_base_tcp_pregrasp  = T_base_tcp_grasp · T_approach_offset(-d_pre)   # 沿进槽反方向退至货架外侧
    T_base_tcp_liftclear = Trans_base(0, 0, +dz_clear) · T_base_tcp_grasp # 在槽内微抬离底板
    T_base_tcp_retreat   = T_base_tcp_liftclear · T_approach_offset(-d_out)

[5] ★关键一步：指尖 TCP -> 机械臂末端法兰 {left,right}_arm_link6（读取 /opt/xr/config/calibration/gripper_tcp.yaml）
    T_link6_tcp  =  Trans(x=0.215, y=0.0, z=-0.01) · R_tcp_align
    T_base_link6 =  T_base_tcp · (T_link6_tcp)^(-1)

[6] （可选）换算至单臂基座系 {left,right}_arm_base_link（若需单臂局部校验或独立 IK 求解）
    T_armbase_link6 = (TF2("base_link" <- "{left,right}_arm_base_link"))^(-1) · T_base_link6
```

### 4.3 抓取任务有限状态机（FSM）流程

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> PREFLIGHT: 收到 ExecutePick Action
    PREFLIGHT --> PERCEIVE_SHELF: 硬件/TF/控制器健康检查通过
    PREFLIGHT --> FAILED: 硬件未就绪或急停状态

    PERCEIVE_SHELF --> UPDATE_SCENE: AprilTag 多帧收敛 (方差/重投影达标)
    PERCEIVE_SHELF --> SEARCH_HEAD: 未看到 Tag -> 微调头部云台搜寻
    SEARCH_HEAD --> PERCEIVE_SHELF: 云台到位重拍
    SEARCH_HEAD --> FAILED: 搜寻超时未发现货架

    UPDATE_SCENE --> SELECT_ARM_AND_LIFT: 货架 Mesh + 目标盒写入 PlanningScene
    SELECT_ARM_AND_LIFT --> MOVE_LIFT: 计算最优臂(左/右)与目标升降高度
    MOVE_LIFT --> PLAN_GRASP_SEQ: lift_joint 到位 & 刷新 RobotState

    PLAN_GRASP_SEQ --> EXEC_PREGRASP: 全链路规划成功<br/>(OMPL预抓取 + 笛卡尔进槽/抬升/抽槽均无碰且fraction>=0.98)
    PLAN_GRASP_SEQ --> FAILED: 全部候选抓取姿态不可达或碰撞

    EXEC_PREGRASP --> OPEN_GRIPPER: 到达货架外预抓取位
    OPEN_GRIPPER --> EXEC_APPROACH: 夹爪张开到盒宽+余量
    EXEC_APPROACH --> CLOSE_GRIPPER: 直线平滑进入抓取位
    CLOSE_GRIPPER --> ATTACH_AND_RETREAT: 夹爪闭合反馈确认夹持成功
    CLOSE_GRIPPER --> SAFE_RETREAT_ABORT: 夹空/超限 -> 退出货架报错

    ATTACH_AND_RETREAT --> DELIVER_TO_PLACE: 盒子附着到 PlanningScene + 微抬 + 直线抽出
    DELIVER_TO_PLACE --> RELEASE_AND_HOME: OMPL 搬运至放置位/交接位
    RELEASE_AND_HOME --> IDLE: 松爪并回到安全待机位 (SUCCEEDED)

    EXEC_PREGRASP --> SAFE_RETREAT_ABORT: Cancel / 碰撞告警 / 跟踪超差
    EXEC_APPROACH --> SAFE_RETREAT_ABORT: Cancel / 碰撞告警 / 跟踪超差
    ATTACH_AND_RETREAT --> SAFE_RETREAT_ABORT: Cancel / 碰撞告警 / 跟踪超差
    SAFE_RETREAT_ABORT --> FAILED: 立即停发轨迹并按安全策略退出
```

---

## 五、系统接口契约定义（Interface Specification）

### 5.1 对外服务接口（`grasp_box_interfaces`，供外部调度/CLI/Web/Agent 调用）

#### ① 核心异步 Action：`/grasp_box/execute_pick`（`grasp_box_interfaces/action/ExecutePick`）
- **Goal**：
  - `string order_id`：订单号（用于日志与追踪）
  - `string shelf_id`：货架型号 ID（索引货架 3D 模型与 Tag 布局）
  - `string slot_id`：目标货位编号（索引盒子在货架中的标称位姿）
  - `string box_type`：目标盒子型号（索引长宽高、允许抓取面、目标夹爪开口宽度）
  - `string preferred_arm`：`"auto"` / `"left"` / `"right"`（默认 `"auto"` 自动优选）
  - `string place_target_id`：抓取后放置目标（如 `"carrier_tray"` / `"handover_pose"` / `"hold_in_front"`）
  - `bool dry_run`：`true` 时走完整感知、场景注入、MoveIt 规划与 RViz 轨迹预演，**不下发任何真实运动指令**
  - `float32 velocity_scale`：全局速度比例（默认 `0.15`，上限受配置文件安全钳位）
- **Feedback**：
  - `string current_stage`（对应 FSM 状态名）
  - `float32 progress`（`0.0 ~ 1.0`）
  - `string active_arm`（`"left"` / `"right"`）
  - `geometry_msgs/PoseStamped shelf_pose_base`
  - `geometry_msgs/PoseStamped target_box_pose_base`
  - `string detail_message`
- **Result**：
  - `bool success`
  - `uint16 error_code`（结构化错误码：预检失败、未检出 Tag、外参/TF 断链、无 IK 解、碰撞规划失败、执行超差、夹空、碰撞看门狗熔断、用户取消等）
  - `string message`
  - `float32 elapsed_sec`

#### ② 调试与分步服务（支持独立验证每个子模块，极利于联调与维护）
| 服务名 | 类型 | 职责 |
| --- | --- | --- |
| `/grasp_box/localize_shelf` | `grasp_box_interfaces/srv/LocalizeShelf` | 仅触发 AprilTag 识别并计算 `T_base_shelf` 与指定货位 `T_base_box`，同步刷新 RViz Marker 与 TF，不规划不运动 |
| `/grasp_box/sync_planning_scene` | `grasp_box_interfaces/srv/SyncPlanningScene` | 将当前识别到的货架 3D 模型与盒子注入（或清空）MoveIt `PlanningScene` |
| `/grasp_box/plan_pick` | `grasp_box_interfaces/srv/PlanPick` | 仅执行 `plan_only`（输出优选臂、最优升降高度、各阶段轨迹点与碰撞检查结果），不动真机 |
| `/grasp_box/abort_and_retreat` | `std_srvs/srv/Trigger` | 急停当前轨迹下发；若末端位于货架内部，按配置的低速安全直线回退至货架外 |

#### ③ 状态与可视化发布话题
| 话题名 | 类型 | 用途 |
| --- | --- | --- |
| `/grasp_box/state` | `grasp_box_interfaces/msg/GraspSystemState` | 当前 FSM 状态、健康标志、当前激活执行后端、最近错误码 |
| `/grasp_box/shelf_pose` | `geometry_msgs/msg/PoseStamped` | 融合后的货架在 `base_link` 下位姿（同步广播 TF：`base_link -> shelf_<id>`、`shelf_<id> -> target_box`） |
| `/grasp_box/debug_markers` | `visualization_msgs/msg/MarkerArray` | 在 RViz2 中高亮显示货架 3D 网格、识别到的 AprilTag 坐标轴、目标盒子、预抓取/抓取 TCP 坐标轴 |
| `/grasp_box/perception/debug_image` | `sensor_msgs/msg/Image` | 叠加了 AprilTag 角点、ID、重投影轴线的调试图像（可直接在 Foxglove / Lichtblick / RViz2 查看） |

### 5.2 下游依赖的原厂系统接口清单（全部已在本机核实）

| 依赖方向 | 原厂容器 | ROS 2 话题 / 服务 | 类型 | 关键 QoS 与工程注意事项 |
| --- | --- | --- | --- | --- |
| 视觉输入（主） | `ex001-head_camera-1` | `/camera_head_front/color/image_raw`<br>`/camera_head_front/color/camera_info`<br>`/camera_head_front/depth/image_raw`（可选） | `sensor_msgs/Image`<br>`sensor_msgs/CameraInfo` | **QoS**：`BEST_EFFORT` + `VOLATILE`；分辨率 1280×720，需检查时间戳与 TF 同步 |
| 视觉输入（二期扩展） | `ex001-teleoperation-1` | `/camera1/usb_cam1/image_raw/image_compressed`<br>`/camera3/usb_cam3/image_raw/image_compressed` | `sensor_msgs/CompressedImage` | 鱼眼镜头（640×480），内参与手眼外参从 `/opt/xr/config/calibration/<SN>/{intrinsics,external_params}.yaml` 读取，上线前需确认 cam1/cam3 左右映射 |
| 机器人状态与 TF | `ex001-ex001_app-1` | `/tf`、`/tf_static`、`/robot_description`<br>`/joint_states`<br>`/{left,right}_arm/joint_states`<br>`/{left,right}_gripper/joint_states`<br>`/lift/joint_states`、`/head/joint_states`<br>`/whole_body/{left,right}_arm/end_pose` | `tf2_msgs/TFMessage`<br>`std_msgs/String`<br>`sensor_msgs/JointState`<br>`geometry_msgs/PoseStamped` | **QoS 铁律**：`/tf_static` 与 `/robot_description` 必须用 **`RELIABLE + TRANSIENT_LOCAL`**，否则会收不到历史静态 TF 与 URDF！ |
| MoveIt 规划服务 | `ex001-moveit_servo-1` | `/apply_planning_scene`<br>`/compute_ik`<br>`/plan_kinematic_path`<br>`/compute_cartesian_path`<br>`/check_state_validity` | `moveit_msgs/srv/*` | 严格 **`plan_only=True`**；碰撞 Mesh 使用 `base_link` 参考系；规划组为 `left_arm` / `right_arm` / `dual_arm` |
| 模式与健康检查 | `ex001-application-1`<br>`ex001-ex001_app-1` | `/application/switch_sdk_controller_mode`<br>`/application/request_robot_system_current_state`<br>`/controller_manager/list_controllers`<br>`/realtime_controller_manager/mode_controller_enabled_status` | `protocol/srv/SwitchSdkControllerMode`<br>`protocol/srv/RequestRobotSystemCurrentState`<br>`controller_manager_msgs/srv/ListControllers` | SDK 上半身关节模式：`control_type=0, control_mode=1`；切换后二次核对 `list_controllers` 确认目标控制器均为 `active` |
| 执行输出（默认主路径） | `ex001-ex001_app-1` | `/left_arm_joint_controller/commands`<br>`/right_arm_joint_controller/commands`<br>`/lift_position_controller/commands`<br>`/left_gripper_controller/commands`<br>`/right_gripper_controller/commands`<br>`/head_position_controller/commands` | `std_msgs/Float64MultiArray` | 臂指令严格 6 维（rad，按 `joint1..6` 顺序，服从实机限位）；`lift` 为单元素绝对高度（m，`[0.0, 0.78]`）；`gripper` 为单元素电机值（`[0.0, 4.5]`）；`head` 为 `[pitch, yaw]`（rad） |
| 执行输出（可选后端） | `ex001-ex001_app-1` | `/dual_arm_joint_trajectory_controller/follow_joint_trajectory`（备选）<br>`/{left,right}_arm_cartesian_controller/pose_cmd`（二期伺服） | `control_msgs/action/FollowJointTrajectory`<br>`geometry_msgs/PoseStamped` | 轨迹 Action 需填满全部 12 关节（`allow_partial_joints_goal=false`）；末端话题参考系 `base_link`，单步增量 `< 0.04m` 防触发 `jump_detection` |
| 安全看门狗 | `ex001_turing-gripper_collision_detection-1`<br>`ex001-ex001_app-1` | `/arm/collision_status`、`/arm/collision_distance`<br>`/{left,right}_arm/wrench_ext_local` | `std_msgs/Bool`、`std_msgs/Float64`<br>`geometry_msgs/WrenchStamped` | 执行期间若持续碰撞告警或外力/跟踪误差超阈值，立即触发安全中止 |

### 5.3 核心业务数据配置规范（数据驱动，扩展新货架/新盒子零改代码）

所有货架 3D 模型、AprilTag 布局、货位定义与盒子抓取策略均通过 **YAML + Mesh 资产文件**声明，不写死在代码里：

1. **货架资产配置（`config/shelves/<shelf_id>.yaml`）**：
   - `shelf_id`、三维碰撞模型路径（`collision_mesh: package://grasp_box_bringup/assets/shelves/<shelf_id>.stl` 或简化多盒体基元组合 `collision_primitives`，规划速度更快且可控安全膨胀余量 `padding_m`）
   - `apriltags` 列表：每个 Tag 的 `family`（如 `tag36h11`）、`id`、`size_m`（边长，米）、以及该 Tag 中心坐标系在 `shelf` 系下的精确位姿 `pose_in_shelf: {xyz, rpy}`
   - `slots` 字典：每个货位 `slot_id` 对应的 `pose_in_shelf`（货位中心/底面基准点）、货位净空尺寸 `clearance_xyz`（用于自动约束上/左右碰撞余量与可行的抓取方向）
2. **盒子与抓取模板配置（`config/boxes/<box_type>.yaml`）**：
   - `dimensions_xyz`（长宽高，米）
   - `grasp_candidates`：相对盒子中心的多个候选 TCP 抓取位姿（如正面平夹、顶面斜夹等）、优先级权重、进槽方向向量、最小预抓取距离 `pre_grasp_dist_m`、最小抬升余量 `lift_clear_m`
   - `gripper_open_width_m`、`gripper_grasp_width_m`、`min_closed_width_m`（夹空判据）
3. **机器人标定与执行参数（`config/robot_ex001.yaml`）**：
   - 外部引用 `/opt/xr/config/calibration/gripper_tcp.yaml`（不手抄硬编码）
   - `head_camera_extrinsic_correction`（默认零偏置，支持标定后填入毫米级修正）
   - `gripper_width_to_cmd_lut`（开口宽度 mm <-> 电机值 `0..4.5` 标定查找表）
   - `executor_backend`: `"sdk_joint_stream"` | `"dry_run"` | `"follow_joint_trajectory"`
   - 速度/加速度安全上限、关节限位安全裕度、最大允许单步跳变、最大跟踪误差阈值。

---

## 六、代码目录规划与分阶段实施路线图

### 6.1 工作区目录结构规划（位于 `/home/xr/seu_ws/`）

`colcon build --base-paths src` 会自动递归发现 `src/grasp_box/` 下的所有 ROS 2 子包：

```text
/home/xr/seu_ws/
├── docker/
│   ├── dev/                        # [已有] 交互开发与 RViz2 容器（追加 AprilTag/trimesh 依赖后重建）
│   └── grasp_box/                  # [规划新增] 独立业务运行栈 (Dockerfile + compose.yaml，自动拉起 launch)
└── src/
    └── grasp_box/                  # 本次规划范围（当前仅存放架构计划，确认后再建包写代码）
        ├── ARCHITECTURE_PLAN.md    # 本文档
        ├── grasp_box_interfaces/   # 自定义 ROS 2 msg / srv / action 接口包（纯 IDL，独立编译）
        ├── grasp_box_perception/   # AprilTag 识别、相机适配、多帧/多 Tag PnP 位姿估计
        ├── grasp_box_scene/        # 货架 3D 模型管理、SE(3) 变换链、MoveIt PlanningScene 同步与 RViz 可视化
        ├── grasp_box_planner/      # 臂优选、升降高度优化、抓取候选生成、MoveIt plan_only 客户端
        ├── grasp_box_executor/     # 模式守护、MotionExecutor 插件层、升降/夹爪/头部适配器、安全看门狗
        ├── grasp_box_orchestrator/ # 抓取主状态机 FSM、Action/Service 服务端
        └── grasp_box_bringup/      # 统一 launch、YAML 配置（货架/盒子/标定/执行参数）与货架 3D 网格资产
```

### 6.2 分阶段渐进验证路线图（先离线无风险验证，再低速实机联调）

- **Phase 0：基础设施与实机基线核验（零运动）**
  - 排查并清理 `myworkspace-dev-1` 与 `ex001-hal-1` 的重复 HAL 冲突。
  - 在实机上电恢复 `ex001-lift_waist-1` CANopen 共享内存后，验证 `/joint_states` 完整、TF 链 `base_link -> camera_head_front_color_optical_frame` 与 `base_link -> {left,right}_arm_link6` 贯通。
  - 更新 `seu-development` 的 Dockerfile 加入 `pupil-apriltags` 与 `trimesh`，确认容器内可正常导入。
- **Phase 1：感知与三维坐标链闭环（仅读图像 + RViz2 可视化验证）**
  - 实现 `grasp_box_interfaces` + `grasp_box_perception` + `grasp_box_scene`。
  - 对着真实货架上的 AprilTag 运行 `/grasp_box/localize_shelf`，在 RViz2 中将**货架 3D 模型、目标盒子框与实时点云 `/camera_head_front/depth/points` 叠加比对**：
    - 如果货架 3D 模型与实景深度点云存在固定厘米级偏差，则标定并填入 `head_camera_extrinsic_correction`（解决头部相机 `calibration_flag=0` 仅依赖名义 URDF 外参的问题）。
- **Phase 2：MoveIt 避障规划离线演练（`dry_run=true`，零真机运动）**
  - 实现 `grasp_box_planner` 与 `DryRunMockExecutor`。
  - 注入货架碰撞体后，实测不同层高货位的“最优升降高度 + 左右臂选择 + OMPL 预抓取规划 + 笛卡尔直线进槽/微抬/抽槽（检查 `fraction >= 0.98`）+ 附着盒子避障搬运”，在 RViz2 完整回放轨迹确认无碰撞、无奇异、无超限。
- **Phase 3：执行层实机标定与单步低速联调（安全限速 `velocity_scale <= 0.1`）**
  - 标定夹爪电机指令 `[0.0, 4.5]` 与实际开口宽度（mm）的映射表及抓紧/夹空阈值；实测验证 `gripper_tcp.yaml`（`[0.215, 0.0, -0.01]`）指尖落点精度。
  - 验证 `/application/switch_sdk_controller_mode(0, 1)` 切换行为与 `SdkJointStreamExecutor` 的平滑跟踪、跟踪误差看门狗及急停/取消响应（先空旷空间单步测试，再靠近货架）。
- **Phase 4：全流程闭环抓取与独立运行时 Docker 化**
  - 串联 `grasp_box_orchestrator` 完整 FSM，实测端到端订单盒抓取与异常恢复（遮挡、无解、夹空、碰撞中止）。
  - 封装 `docker/grasp_box/compose.yaml` 为独立常驻运行容器，完成重启自恢复、日志归档与开机联调验收。

---

## 七、落笔写代码前需与你确认的 5 个关键输入项

在进入 Phase 1 编码之前，建议先明确以下需求细节（决定配置文件 Schema 与边界条件）：

1. **货架 3D 模型格式与原点约定**：你现有的货架 3D 模型是什么格式（STL / OBJ / STEP / URDF）？模型坐标系原点在货架哪里（如货架底面中心或左下角），以及货架上计划贴 **几个**、**什么族与尺寸**的 AprilTag（强烈建议同一货架面至少贴 2~4 个 `tag36h11` 构成多 Tag 组合，可显著消除单 Tag 姿态翻转与深度噪声）？
2. **订单盒子尺寸与抓取方式**：待抓取盒子的尺寸范围、重量范围是多少？是**单臂夹爪抓取**（按货位偏左/偏右自动选左臂或右臂），还是存在大尺寸/重盒需要**双臂协同抱取**？
3. **目标盒子位置来源**：盒子在货架上的位姿是“货位固定已知（由货架模型 + 货位表直接决定）”，还是盒子在货位内会有随机偏移/歪斜（若是，二期需在 `grasp_box_scene` 中融合头部 RGB-D 局部点云或腕部相机做盒子精定位）？
4. **抓完之后放到哪里**：抓取盒子后，目标放置位置是机器人自带料筐/托盘、指定交接姿态，还是需要结合 Nav2 底盘导航送到另一个工位再放置？
5. **机器人底盘是否固定在货架前**：执行抓取任务前，机器人底盘是否已由外部/Nav2 停靠在货架前方？若底盘可能存在 ±20cm 停靠误差，需要在 `grasp_box_planner` 中设定“不可达时返回建议底盘微调偏移量 `(dx, dy, dyaw)`”的扩展接口，便于上层与 Nav2 联动。

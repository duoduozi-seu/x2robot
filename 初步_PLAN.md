# EX001 咖啡盒货架抓取系统（`grasp_box`）简化版架构与实施计划（v2.0）

> **版本变更（v1.0 → v2.0，2026-12-04 更新）**：
> - ✅ **已落地模块**：执行层 `grasp_box_executor` 已完成开发与实机联调（支持 `moveit_joint_stream` Mode 1、`cartesian_realtime` Mode 0、`dry_run`、TCP 偏置、安全围栏与键盘遥操）。
> - ✂️ **范围简化**：**不做**深度相机点云/OctoMap 避障，**不加载**货架 3D Mesh 到 MoveIt `PlanningScene`（不再需要 `trimesh` 依赖）；防撞通过“货架外预抓取点 + 笛卡尔严格直线进槽/微抬/抽回 + MoveIt 自碰撞检查”保证。
> - 🧱 **核心新增**：采用**单个独立配置文件**（`coffee_shelf_layout.yaml`）以**四级层级坐标系**描述 `AprilTag(s) ↔ 咖啡架整体 (shelf_base) ↔ 4×8 通道 (lane) ↔ 9 格固定咖啡盒 (box)` 的刚体关系，支持按层级独立微调。
> - 📷 **视觉与标定策略**：仅用头部 RGB 相机 `camera_head_front`（1280×720）识别 AprilTag；先复用现成 URDF TF 链跑通（与出厂交叉标定仅差 `4~11 mm / ~2°`），并预留 6-DOF 外参补偿项按实测结果决定是否做 5 分钟快速微调。

---

## 一、简化版系统总体架构（多 Docker 拓扑与新代码定位）

### 1.1 宿主机与多 Docker 拓扑

- **宿主机 Ubuntu 24.04**：仅作 Docker 引擎、源码/配置持久化（`/home/xr/seu_ws`、`/opt/xr/config`）与 X11 显示；**完全不使用宿主机 `/opt/ros/jazzy`**。
- **原厂容器栈（零改动复用）**：`ex001`（Stack 57，本体 `ros2_control` / MoveIt / `application` / `head_camera` / `hal`）、`ex001_turing`（Stack 58，导航 / 夹爪碰撞监测 `/arm/collision_status`）、`agent`（Stack 59）。所有关键容器共用 `network_mode: host` + CycloneDDS（`lo`，`ROS_DOMAIN_ID=0`）。
- **用户容器**：
  - **开发态**：复用已有 [docker/dev/compose.yaml](file:///home/xr/seu_ws/docker/dev/compose.yaml)（`seu-development-dev-1`），后续仅按需追加 `pupil-apriltags`（初期也可直接用镜像已内置的 OpenCV 4.6 `cv2.aruco`）。
  - **部署态**：新增 **1 个独立运行容器** `docker/grasp_box/compose.yaml`（非特权 `xr:1000`，继承原厂镜像 digest，只读挂载 `/opt/xr/config`），托管全部 `grasp_box` 节点，与原厂 OTA 完全隔离。
  - **已知环境隐患**：`myworkspace-dev-1` 当前重复运行 `ros2 run hal hal`，与 `ex001-hal-1` 冲突，正式运行前建议停用或清理。

### 1.2 简化版四模块数据流图

```mermaid
flowchart LR
    subgraph VENDOR_IN["原厂传感器与状态（只读复用）"]
        CAM["ex001-head_camera-1<br/>/camera_head_front/color/{image_raw,camera_info}"]
        TF_SYS["ex001-ex001_app-1 (RSP)<br/>/tf, /tf_static, /joint_states"]
    end

    subgraph GRASP_BOX["用户扩展容器：grasp_box（全部坐标收敛到 base_link）"]
        direction LR
        PERC["1. 感知模块<br/>grasp_box_perception<br/>AprilTag 检测 + 多帧/多Tag PnP<br/>输出 T_cam_shelf"]
        LAYOUT["2. 货架几何与坐标模块<br/>grasp_box_layout<br/>读取唯一配置文件 coffee_shelf_layout.yaml<br/>T_base_cam · T_cam_shelf · T_shelf_lane · T_lane_box<br/>→ T_base_box & 4段 TCP 路点 + RViz Marker"]
        PICK["3. 抓取任务编排<br/>grasp_box_pick<br/>选臂(左/右) + 调升降 lift<br/>4段安全轨迹编排 + 夹爪开合<br/>ROS Service / Action / CLI"]
        EXEC["4. 末端执行层 ✅已完成<br/>grasp_box_executor<br/>EndEffectorController<br/>Mode 1 MoveIt 直线规划+关节流式<br/>+ 安全围栏 + 碰撞看门狗"]
        PERC --> LAYOUT --> PICK --> EXEC
    end

    subgraph VENDOR_OUT["原厂规划与控制（零改动复用）"]
        MOVEIT["ex001-moveit_servo-1<br/>/compute_cartesian_path (自碰撞+直线)"]
        APP["ex001-application-1<br/>/application/switch_sdk_controller_mode"]
        CTRL["ex001-ex001_app-1 (250Hz)<br/>/{left,right}_arm_joint_controller/commands<br/>/lift_position_controller/commands<br/>/{left,right}_gripper_controller/commands"]
        COLL["ex001_turing-gripper_collision_detection<br/>/arm/collision_status"]
    end

    CFG[("单独配置文件<br/>coffee_shelf_layout.yaml<br/>Tag ↔ 货架 ↔ 4×8通道 ↔ 9格盒")] -.-> PERC
    CFG -.-> LAYOUT
    TCP_CAL[("/opt/xr/config/calibration/<br/>gripper_tcp.yaml (ro)")] -.-> EXEC

    CAM --> PERC
    TF_SYS --> LAYOUT
    EXEC <--> MOVEIT
    EXEC <--> APP
    EXEC --> CTRL
    COLL -.-> EXEC
```

---

## 二、咖啡架层级坐标系与独立配置文件设计

### 2.1 四级刚体层级树（为什么这样拆分最适合微调）

将整个咖啡架（**4 层 × 每层 8 通道 = 32 通道；每通道宽 3 × 高 1~3 = 最多 9 个固定编号咖啡盒**）拆成 4 层独立可调的刚体变换，**全部集中存放在一个独立 YAML 文件 `coffee_shelf_layout.yaml` 中**：

```text
Level 0: robot base_link
   │  TF2(base_link ← camera_head_front_color_optical_frame) · T_head_cam_correction (默认全0，按需微调)
   ▼
Level 1: camera_head_front_color_optical_frame
   │  AprilTag 检测 + 单Tag / 多Tag 联合 PnP
   ▼
Level 2: apriltag_{id}  ◀──── [配置段 A] tags: 每个 Tag 在 shelf_base 下的位姿 T_shelf_tag[id]
   │                            • 只看到 1 个 Tag：直接求逆得 T_cam_shelf = T_cam_tag · inv(T_shelf_tag)
   │                            • 同时看到 ≥2 个 Tag：所有角点转到 shelf_base 联合做 Multi-Tag PnP，抗翻转且精度高 3~5 倍！
   ▼
Level 3: shelf_base（咖啡架整体基准坐标系）
   │                      ◀──── [配置段 B] lanes: 4 层 (L1..L4) × 8 通道 (C1..C8) 在 shelf_base 下的位姿 T_shelf_lane[L, C]
   │                            • 用「基准网格（4个层高 z + 8个通道横坐标 x + 统一纵深 y）」自动生成全部 32 个通道
   │                            • 支持稀疏微调表 overrides（按层或按单个 L{i}_C{j} 叠加毫米级 dx/dy/dz/drpy）
   ▼
Level 4: lane_{L}_{C}（单通道局部坐标系）
   │                      ◀──── [配置段 C] slot_template: 9 个固定编号咖啡盒相对通道的偏移 T_lane_box[slot_id]
   │                            • 宽 3 列 (col 1..3) × 高 3 叠 (stack 1..3) = 固定编号 1..9，全 32 个通道共用同一套模板！
   │                            • 也支持个别特殊通道覆写
   ▼
Level 5: box_{L}_{C}_{S}（目标咖啡盒抓取基准系）
   │                      ◀──── [配置段 D] grasp_profile: 相对盒子中心的 TCP 抓取姿态 T_box_tcp
   │                            及 4 段安全路点参数（预抓取退距 / 进槽深 / 微抬高度 / 抽回退距 / 夹爪开合角）
   ▼
gripper_tcp ──(grasp_box_executor 自动叠加 gripper_tcp.yaml 逆偏置)──▶ {left,right}_arm_link6
```

### 2.2 推荐坐标系轴向约定（卷尺测量最直观，严格右手系）

当你**正面对着咖啡架站立**、拿卷尺从货架正面左下角开始测量时，推荐如下右手坐标系（**所有坐标均为正数，零心智转换**）：
- **`shelf_base` 原点**：货架正面最左下角基准点（或正面底边中心，依你实际好量的基准棱为准）。
  - **`+X`**：面对货架 **向右**（通道 `C1 → C8` 沿 `+X` 递增）
  - **`+Y`**：垂直货架正面 **向里（进槽深度方向）**
  - **`+Z`**：**竖直向上**（层 `L1 → L4` 沿 `+Z` 递增；右手定则 `X(右) × Y(里) = Z(上)` 成立！）
- **`lane_{L}_{C}` 原点**：该通道正面窗口的左下角（或底面中心前缘），轴向与 `shelf_base` 平行（`+X` 通道内向右、`+Y` 通道内向里、`+Z` 通道内向上）。
- **通道内 9 格咖啡盒固定编号（宽 3 × 高 3）**：
  - 面向货架看通道内，宽 3 列（左 `col=1`、中 `col=2`、右 `col=3`），高 1~3 层（底 `stack=1`、中 `stack=2`、顶 `stack=3`）：
    - 顶排（`stack=3`）：`7 (左顶)`、`8 (中顶)`、`9 (右顶)`
    - 中排（`stack=2`）：`4 (左中)`、`5 (中中)`、`6 (右中)`
    - 底排（`stack=1`）：`1 (左底)`、`2 (中底)`、`3 (右底)`
  - 物理约束提醒：同一列叠放多个盒子时，业务侧/抓取调用应**按从高到低顺序取（先取当前最高格，如先 `7` 再 `4` 再 `1`）**。
- **AprilTag 与 `shelf_base` 的对齐**：
  - AprilTag 贴在货架正面朝向机器人时，Tag 标准光学系（`+X` 向右、`+Y` 向上、`+Z` 垂直朝外指向相机）绕 `X` 轴转 `-90°`（`roll = -90°`）即可对齐 `shelf_base`（`+X` 右、`+Y` 里、`+Z` 上）。

### 2.3 独立配置文件 `coffee_shelf_layout.yaml` 结构示意

```yaml
# 唯一货架物品位置关系定义文件（可独立版本管理与现场微调）
shelf_id: "coffee_rack_4x8"
coord_convention: "front_right_in_up"  # +X右, +Y进槽向里, +Z向上 (右手系)

# [配置段 0] 头部相机外参微调（默认全0；实机点测若偏差 >1cm 再填入修正）
head_camera_extrinsic_correction:
  xyz: [0.0, 0.0, 0.0]
  rpy_deg: [0.0, 0.0, 0.0]

# [配置段 A] AprilTag 布局（所有 Tag 相对 shelf_base 的位置；支持 1 个或多个联合 PnP）
apriltag:
  family: "tag36h11"
  default_size_m: 0.050   # 黑框边长（示例 5.0 cm，按实际填写）
  tags:
    0:
      size_m: 0.050
      pose_in_shelf: {xyz: [0.050, 0.000, 1.200], rpy_deg: [-90.0, 0.0, 0.0]}
    1:
      size_m: 0.050
      pose_in_shelf: {xyz: [0.750, 0.000, 1.200], rpy_deg: [-90.0, 0.0, 0.0]}

# [配置段 B] 咖啡架整体 (shelf_base) -> 4层 × 8通道 (lane_{L}_{C})
# 先用基准网格生成 32 个通道，再通过 overrides 对任意层或单个通道做毫米级微调
lanes:
  num_layers: 4           # L1(最底) .. L4(最顶)
  num_lanes_per_layer: 8  # C1(最左) .. C8(最右)
  base_grid:
    layer_z_m: [0.200, 0.550, 0.900, 1.250]                 # 4 层通道底面高度
    lane_x_m:  [0.05, 0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75]  # 8 通道左缘/中心横坐标
    lane_y_m:  0.000                                        # 通道前缘进深基准
    lane_rpy_deg: [0.0, 0.0, 0.0]
  layer_overrides:        # 整层微调（可选，未写默认为 0）
    L3: {dx: 0.000, dy: 0.000, dz: 0.002}
  lane_overrides:         # 单通道微调（可选，未写默认为 0）
    L2_C5: {dx: -0.002, dy: 0.003, dz: 0.000, droll: 0.0, dpitch: 0.0, dyaw: 0.0}

# [配置段 C] 通道 (lane) -> 9 个固定咖啡盒位置模板（宽 3 × 高 3，所有 32 个通道通用）
# 槽位编号：底排 1,2,3 | 中排 4,5,6 | 顶排 7,8,9
box_slots_template:
  box_size_m: [0.030, 0.120, 0.090]   # 单个咖啡盒 [宽X, 深Y, 高Z]（仅用于可视化与夹爪参考）
  slots:
    1: {col: 1, stack: 1, pose_in_lane: {xyz: [0.015, 0.060, 0.045], rpy_deg: [0.0, 0.0, 0.0]}}
    2: {col: 2, stack: 1, pose_in_lane: {xyz: [0.048, 0.060, 0.045], rpy_deg: [0.0, 0.0, 0.0]}}
    3: {col: 3, stack: 1, pose_in_lane: {xyz: [0.081, 0.060, 0.045], rpy_deg: [0.0, 0.0, 0.0]}}
    4: {col: 1, stack: 2, pose_in_lane: {xyz: [0.015, 0.060, 0.138], rpy_deg: [0.0, 0.0, 0.0]}}
    5: {col: 2, stack: 2, pose_in_lane: {xyz: [0.048, 0.060, 0.138], rpy_deg: [0.0, 0.0, 0.0]}}
    6: {col: 3, stack: 2, pose_in_lane: {xyz: [0.081, 0.060, 0.138], rpy_deg: [0.0, 0.0, 0.0]}}
    7: {col: 1, stack: 3, pose_in_lane: {xyz: [0.015, 0.060, 0.231], rpy_deg: [0.0, 0.0, 0.0]}}
    8: {col: 2, stack: 3, pose_in_lane: {xyz: [0.048, 0.060, 0.231], rpy_deg: [0.0, 0.0, 0.0]}}
    9: {col: 3, stack: 3, pose_in_lane: {xyz: [0.081, 0.060, 0.231], rpy_deg: [0.0, 0.0, 0.0]}}

# [配置段 D] 咖啡盒 (box) -> 抓取 TCP 姿态与进退安全参数
grasp_profile:
  # 夹爪 TCP 相对盒子中心的抓取偏置（例如让指尖 +X 沿通道 +Y 方向正向伸入夹持盒子）
  tcp_in_box: {xyz: [0.0, -0.020, 0.0], rpy_deg: [0.0, 0.0, 90.0]}
  pre_grasp_retreat_m: 0.12     # 货架外侧预抓取退距（沿进槽反方向）
  lift_clear_m: 0.015           # 夹紧后槽内微抬高度（避免拖擦下层盒/底板）
  retreat_out_m: 0.15           # 水平直线抽出货架距离
  gripper_open_rad: 1.20        # 进槽前张开值（实机标定后填入）
  gripper_close_rad: 0.35       # 夹紧咖啡盒目标值（实机标定后填入）
  gripper_empty_threshold: 0.10 # 闭合后小于此值判定为夹空
```

---

## 三、简化版代码目录结构与接口边界

```text
/home/xr/seu_ws/
├── docker/
│   ├── dev/                       # [已有] 开发/RViz2 容器（可选加装 pupil-apriltags）
│   └── grasp_box/                 # [Phase 3 新增] 独立常驻运行容器
└── src/
    └── grasp_box/
        ├── ARCHITECTURE_PLAN.md   # 本文档（v2.0 简化版）
        ├── readme.md              # 日常启动与回零手册
        ├── grasp_box_executor/    # ✅ 已完成：底层 TCP 执行层 + 键盘遥操
        ├── grasp_box_perception/  # [下一步] 头部相机 AprilTag 检测 + 多Tag PnP + 货架层级布局解析 + RViz2 可视化
        └── grasp_box_pick/        # [随后] 抓取状态机（选臂/升降 + 4段路点调用 EndEffectorController）+ ROS Service/CLI
```

> **精简说明**：相比 v1.0 的 6 个 ROS 2 包，v2.0 精简为 **3 个高内聚包**（`grasp_box_executor` + `grasp_box_perception` + `grasp_box_pick`），配置文件 `coffee_shelf_layout.yaml` 独立存放，无需维护复杂的多包 IDL 与 3D Mesh 管线，开发与维护成本降低一半以上。

### 核心对外调用接口（极简清晰）
- **定位校验（只读不运动）**：给定 `(layer, lane, slot)`，输出 `T_base_shelf`、`T_base_lane`、`T_base_box` 与目标 TCP 位姿，同时在 RViz2 广播 TF 树与 `MarkerArray`（画出整个 4×8 货架格框 + 高亮目标通道与目标咖啡盒）。
- **执行抓取**：给定 `(layer=1..4, lane=1..8, slot=1..9, arm="auto"|"left"|"right", dry_run=true|false)`：
  1. 头部相机检测 AprilTag(s) → 算出 `T_base_shelf`；
  2. 查 `coffee_shelf_layout.yaml` 计算目标咖啡盒 `T_base_box` 与 4 段 TCP 路点（`pre_grasp` → `grasp` → `lift_clear` → `retreat`）；
  3. 自动选左/右臂（如 `lane 1..4` 优先左臂、`lane 5..8` 优先右臂，或按 `base_link` 下 `y` 坐标优选）并按层高调节 `lift_joint`；
  4. 调用 `grasp_box_executor.EndEffectorController`（`moveit_joint_stream` Mode 1）按序完成：张爪 → `pre_grasp` → 直线进槽 `grasp` → 闭爪确认 → 微抬 → 直线抽出 → 移动至放置/交接位。

---

## 四、精简后的分阶段实施路线图

- **Phase 1 ✅（已完成）**：`grasp_box_executor` 双臂/夹爪/升降执行层与键盘 TCP 遥操实机验证。
- **Phase 2（★ 立即推进）**：确定 `coffee_shelf_layout.yaml` 实测尺寸与坐标系约定 → 实现 `grasp_box_perception`（AprilTag 识别 + 四级坐标链解析 + RViz2 货架/通道/9 格盒子可视化）→ 用 `keyboard_tcp_teleop` 做 1 分钟指尖点测验证头部相机精度（若偏差 >1cm 补做 5 分钟外参微调）。
- **Phase 3**：实现 `grasp_box_pick` 抓取状态机 + 夹爪针对咖啡盒的开合值实测 → `dry_run=true` 在 RViz2 验算 4 层 8 通道可达性与最优升降高度 → 低速实机完成端到端首抓。
- **Phase 4**：编写 `docker/grasp_box/compose.yaml` 封装独立常驻运行容器，并清理 `myworkspace-dev-1` 的重复 `hal`。

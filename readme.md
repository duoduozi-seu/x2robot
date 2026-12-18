## 从相机到取盒的联调

在 EX001 宿主机的远程桌面打开终端。总控是 Python 模块。以下命令使用宿主机的 ROS 2、OpenCV、requests 和 lz4，SDK 从 `config/grasp_pipeline.yaml` 的 `camera.sdk_extra_site_packages` 加载。相机和机械臂共用 `camera.sdk_server` 的地址，默认 `localhost:50051`。

### 1. 检查通信与感知

```bash
cd /home/xr/seu_ws/src/grasp_box
source /home/xr/.local/share/seu/ros2-host/setup.bash
source /home/xr/seu_ws/install/seu_moveit_bringup/share/seu_moveit_bringup/local_setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///opt/xr/config/cyclone_uri/local.cyclonedds.xml
grasp() { /usr/bin/python3 -m grasp_box_bringup.run_grasp "$@"; }

grasp --debug-service health
ros2 run tf2_ros tf2_echo base_link camera_head_front_color_optical_frame
```

健康检查应看到两个服务各自返回 `ok: true`，同时查看 `sam2_ready`、`stereo_ready` 和 `yolo_mode`。TF 打印平移和旋转后按 Ctrl+C 退出。如 Ada5000 地址变化，修改 YAML 的 `remote` 段，或给命令加 `--mask-url` 和 `--stereo-url`。

```bash
grasp --debug-service stereo
```

这一步使用现场 RGB、双目和 TF。成功时会打印视差 `shape=(960, 1280)`、`dtype=float16`、数值范围及保存目录。打开目录中的 `disparity_vis.png`，确认能分辨货架和盒面。本机原生双目 RPC 曾返回 `UNIMPLEMENTED`，默认配置会尝试备用双目源；以实际取得的图像和视差结果判断是否可用。若采集超时，先核对双目源、左右顺序和标定尺寸。

### 2. 在线干跑一次取盒

```bash
grasp --dry-run --manual-corners --request-id shelf_dry_01
```

1. 保持底盘、升降、头部和货架静止。在机器人端弹窗依次点击目标料道的左上、右上、右下、左下角，按 Enter。终端提示宽高比时，回车使用货架配置值。核对校正后的正视图，再按 Enter。
2. 若健康检查显示 `manual_web`，在浏览器打开标注台，等待这次请求出现，在正视图上拖框标出盒子，按 Enter 提交给 SAM2。每个框按中心点归入九宫格，从上到下三行依次为 `7 8 9`、`4 5 6`、`1 2 3`。默认按这个顺序选第一个有盒子的格子。只想测试左上格时才加 `--target-slot 7`，该格为空会返回 HTTP 422。自动检测模式会直接返回选盒结果。[Ada5000 标注台](http://192.168.31.101:8000/ui)
3. 在 2D 叠加图核对 mask 与盒面重合。按任意键进入 3D 视图，核对 TCP 的 +X 指向盒内、预抓点在货架外侧、下压和抬起沿 TCP Z、回退方向远离货架。关闭 3D 窗口后，终端会打印执行臂和各阶段目标。默认 `--arm auto` 根据基准抓姿在 `base_link` 下的 y 坐标选臂，y ≥ 0 选左臂。
4. 打开 `debug_dumps/shelf_dry_01/`。看 `target_mask_orig.png`、`disparity_vis.png`、`overlay_2d.png`、`scene_3d.png` 和 `result_summary.json` 中的 `plane_fit`、`T_base_cam`、`grasp_plan.waypoints`。每次采样换一个请求编号，或省略 `--request-id` 自动生成。

有完整的图像、mask、视差和外参后，可以断开设备重算同一次抓取。调整 `grasp.z_offset_m`、`normal_push_offset_m` 等参数时，先用同一份数据对照抓点变化。

```bash
grasp --offline-dir debug_dumps/shelf_dry_01 --dry-run --no-gui-vis
```

这条命令复用记录中的 RGB、mask、视差和外参，按当前 YAML 和 `pick_sequence()` 重新计算平面与抓取路点，再保存回放结果。`p_front_base` 始终表示叠加偏置前的盒面中心。

`--no-gui-vis` 关闭结果弹窗。在线使用 `--manual-corners` 时仍需桌面选点。现场已部署货架布局对应的 AprilTag 时，可用 `--auto-apriltag --lane-id L1_C1` 替换 `--manual-corners`。

在同一盒面中心平贴一个 AprilTag，保持盒子与底盘位置和记录时一致，可以用实时头部 RGB 检查中心和法线。以下沿用前面加载好的宿主机 ROS 环境，边长填写 Tag 黑框的实际外边长，示例为 5 cm，标签族默认 `tag25h9`。

```bash
/usr/bin/python3 test_tools/check_grasp_pose_accuracy.py debug_dumps/shelf_dry_01 --tag-size-m 0.05
```

脚本输出两组 `base_link` 中心与入盒单位法线，以及“记录中心 − Tag 中心”的 Δx、Δy、Δz（mm）、三维距离误差和法线夹角（°）。Tag 的中心和表面法线作为参考，只在终端输出数值。标签族可用 `--tag-family tag36h11` 等选项指定。

### 3. 先做整组规划

原厂 MoveIt 服务与实时关节反馈就绪后，可用历史图像重算 TCP 目标。起点始终取当前双臂关节和升降腰高度。没有安装工作区时，也可以在上面的宿主机 ROS 环境中用 `export PYTHONPATH=/home/xr/seu_ws/src/seu_moveit_bringup:$PYTHONPATH` 加载源码。

```bash
grasp --offline-dir debug_dumps/shelf_dry_04_low_left --plan-only --no-gui-vis
```

| 选项 | 行为 |
| --- | --- |
| `--dry-run`（默认） | 计算并打印动作，不请求 MoveIt。 |
| `--plan-only` | 调用 MoveIt 预规划所有段，报告每段点数和时长。不会下发机械臂或夹爪指令。 |
| `--executor moveit` | 仅在线使用。完整规划后默认等待确认，按 Enter 才开始执行，其他输入取消。 |

历史图像只允许干跑或仅规划。`--no-confirm` 不会让仅规划模式执行。返回结果中的 `ok` 表示请求是否完成，`planned` 和 `executed` 分别表示是否已完成 MoveIt 规划和实际执行。

### 4. 修改抓取路径

在 [grasp_pipeline.yaml](config/grasp_pipeline.yaml) 的 `grasp` 下调整距离，单位为米。基准伸入点 `plan.grasp_pose` 从盒面中心沿 `base_link` +Z 偏移 `z_offset_m`（5 cm），再沿入盒法线 TCP +X 偏移 `normal_push_offset_m`（8 cm）。

| 动作 | 目标 | 距离参数 |
| --- | --- | --- |
| 张爪 → MoveJ 预抓 | 从伸入点沿 TCP −X 回退 12 cm 的位置 | `path.pre_retreat` |
| MoveL 伸入 | 从预抓点沿 TCP +X 到基准伸入点 | `path.pre_retreat` |
| MoveL 下压 → 闭爪 | 从伸入点沿 TCP −Z 移动 3 cm | `path.press_down` |
| MoveL 抬起 | 从下压点沿 TCP +Z 移动 3 cm | `path.lift_up` |
| MoveL 回退 | 从抬起点沿 TCP −X 移动 5 cm | `path.retreat` |

下压是位移指令，没有力控。回退距离从抬起点算起，默认回退后 TCP 仍可能位于盒面内侧。先用干跑和仅规划核对目标。

在 [executor_adapter.py](grasp_box_bringup/executor_adapter.py) 的 `pick_sequence(plan, path)` 中计算路点、增删或重排动作。新增距离直接写入 `grasp.path`，用 `path["参数名"]` 读取。距离填非负数，正负方向在函数中指定。`offset(lift, z=0.02)` 沿输入姿态的 TCP +Z 平移，`offset(lift, z=0.02, frame="base_link")` 沿基座 +Z 平移，两者都保持原朝向。

3D 预览、调试记录、干跑和预规划共用同一份动作列表。3D 折线连接目标点，实际规划轨迹以 MoveIt 为准。`result_summary.json` 的 `grasp_plan.actions` 按顺序记录全部动作，`grasp_plan.waypoints` 按阶段名索引 TCP 目标。换工具时同步更新工具标定，公共库可通过 `ArmControl(tcp_calibration=...)` 指定路径。

每段从上一段返回的关节终点规划。夹爪动作在规划中只更新模型开度。抓取最多尝试两次完整规划。任一段最终失败则不发送任何动作，直线无法走通时不会改用 MoveJ。执行只使用本次保存的轨迹。每段 TCP 终点误差上限由 `executor.position_tolerance_m` 和 `executor.orientation_tolerance_deg` 设置。

规划依赖 MoveIt 已知的碰撞场景。这里没有自动把货架、夹持后的盒子加入碰撞场景。夹爪开度反馈不代表已抓牢，物体挡住夹爪导致达不到预期开度时会超时中止。

### 按故障位置复查

| 现象 | 下一步 |
| --- | --- |
| 健康检查成功，仍在等待选盒 | 查看 `yolo_mode`。在 `manual_web` 模式打开标注台并提交当前请求，两服务默认串行，选到盒子后才调用视差。 |
| 网页一直显示“连接服务端中…” | 打开 [标注会话状态](http://192.168.31.101:8000/api/v1/manual/status)。`pending.request_id` 是服务端正在等标注的请求；若 `last_summary.outcome` 为 `timeout`，该轮已结束。2026-12-08 的页面曾因提示文字中 `"web_ui"` 的引号触发 JavaScript 语法错误。在 Ada5000 网页模板中把这处提示改成 `<code>web_ui</code>`，重新加载 8000 服务并刷新网页，待徽标显示“在线 · 等待机器人请求”后再发起干跑。 |
| 返回空料道或 HTTP 422 | 空料道正常结束。指定槽位时核对标注格子、`--target-slot` 和 422 返回的具体字段。可用 `grasp --debug-service mask --manual-corners` 单查选盒与分割。 |
| 有 mask、平面拟合失败或抓点偏离 | 检查双目校正图、视差、mask 的覆盖区域、`stereo_swapped`、RGB 外参和现场是否移动。用同一请求编号的文件回放。 |
| SDK 报错或路点超差 | 核对报错阶段和实测 TCP。确认机器人状态、夹持情况和进场路径后重新采图。 |

## 开机机械臂启动命令

### 1. 开机机械臂清错：
```bash
ros2 service call /application/recover_exception \
  protocol/srv/RecoverException "{}"
```
### 2.核对实际电机状态：
```bash
ros2 topic echo /dynamic_joint_states_throttle --once
```

### 3. 用 tag25h9 规划指尖位置（默认仅规划）
```bash
python3 src/grasp_box/test_tools/check_head_camera_calibration.py --tag-size-m 0.05
```






## 启动开发 Docker 与机械臂平滑回零

### 1. 启动并进入开发容器（在宿主机执行）

```bash
cd /home/xr/seu_ws
docker compose -f docker/dev/compose.yaml up -d
docker compose -f docker/dev/compose.yaml exec dev bash
```

> 进入交互终端后会自动加载 `/opt/xr/bot/setup.bash` 与工作区 `install/local_setup.bash`（无需再手动 `source`）。


### 2. 机械臂平滑回零（在容器终端执行）

> **安全前提**：确认物理急停已松开、双臂周围空间空旷，且已退出其他正在发控制指令的脚本（如遥操/控制程序），操作时手放急停旁。

```bash
# （1）若此前处于 SDK 控制任务，先停止 TASK_TYPE_SDK 回到空闲态（无任务时跳过或忽略失败）
ros2 service call /application/request/task_operation protocol/srv/TaskOperation \
  "{operation_type: 2, task_type: 5, is_from_remote: false}"

# （2）解除软停/驱动故障并重新使能（仅在物理急停松开时有效，不会直接引发运动）
ros2 service call /application/recover_exception protocol/srv/RecoverException "{}"

# 等待约 1 秒后执行回零：
# （3）切换至 CONTROLLER_MODE_ROBOT_HOMING (mode=9)
#      自动激活轨迹控制器并调用 MoveIt 自碰撞避障规划，双臂平滑回零 [0..0]、夹爪归零（不动升降腰）
ros2 service call /realtime_controller_manager/switch_controller_mode \
  protocol/srv/SwitchControllerMode "{mode: 9}"

# （4）待双臂完全到位静止后，切回 CONTROLLER_MODE_IDLE (mode=1)
ros2 service call /realtime_controller_manager/switch_controller_mode \
  protocol/srv/SwitchControllerMode "{mode: 1}"
```

### 3. 常用状态核对命令（只读）

```bash
# 查看当前实时控制模式（mode: 1 为 IDLE，mode: 9 为 ROBOT_HOMING）
ros2 topic echo /realtime_controller_manager/mode_controller_enabled_status --once

# 查看活动控制器列表
ros2 control list_controllers

# 查看双臂关节角与升降高度
ros2 topic echo /left_arm/joint_states --once
ros2 topic echo /right_arm/joint_states --once
ros2 topic echo /lift/joint_states --once
```

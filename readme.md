## 从相机到取盒的联调

在 EX001 宿主机的远程桌面打开终端。总控是 Python 模块。以下命令使用宿主机的 ROS 2、OpenCV、requests 和 lz4，SDK 从 `config/grasp_pipeline.yaml` 的 `camera.sdk_extra_site_packages` 加载。相机和机械臂共用 `camera.sdk_server` 的地址，默认 `localhost:50051`。

### 1. 检查通信与感知

```bash
cd /home/xr/seu_ws/src/grasp_box
source /home/xr/.local/share/seu/ros2-host/setup.bash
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
3. 在 2D 叠加图核对 mask 与盒面重合，确认抓点落在目标盒面上。按任意键进入 3D 视图，核对 TCP 的 +X 指向盒内、预抓点在货架外侧、微抬沿基座 +Z、退出方向远离货架。关闭 3D 窗口后，终端会打印执行臂和四段路点。默认 `--arm auto` 根据抓点在 `base_link` 下的 y 坐标选臂，y ≥ 0 选左臂。
4. 打开 `debug_dumps/shelf_dry_01/`。看 `target_mask_orig.png`、`disparity_vis.png`、`overlay_2d.png`、`scene_3d.png` 和 `result_summary.json` 中的 `plane_fit`、`T_base_cam`、`grasp_plan.waypoints`。每次采样换一个请求编号，或省略 `--request-id` 自动生成。

有完整的图像、mask、视差和外参后，可以断开设备重算同一次抓取。调整 `grasp.z_offset_m`、`normal_push_offset_m` 等参数时，先用同一份数据对照抓点变化。

```bash
grasp --offline-dir debug_dumps/shelf_dry_01 --dry-run --no-gui-vis
```

这条命令复用记录中的 RGB、mask、视差和外参，按当前 YAML 重新计算平面与四段抓取路点，再保存回放结果。抓取偏置在 `config/grasp_pipeline.yaml` 的 `grasp` 段，当前 `z_offset_m: 0.0`、`normal_push_offset_m: 0.0`。前者沿 `base_link` +Z 平移，后者沿入盒法线平移，单位都是 m。例如 `z_offset_m: 0.01` 会将抓点抬高 1 cm。`p_front_base` 始终表示叠加偏置前的盒面中心。

`--no-gui-vis` 关闭结果弹窗。在线使用 `--manual-corners` 时仍需桌面选点。现场已部署货架布局对应的 AprilTag 时，可用 `--auto-apriltag --lane-id L1_C1` 替换 `--manual-corners`。

在同一盒面中心平贴一个 AprilTag，保持盒子与底盘位置和记录时一致，可以用实时头部 RGB 检查中心和法线。以下沿用前面加载好的宿主机 ROS 环境，边长填写 Tag 黑框的实际外边长，示例为 5 cm，标签族默认 `tag25h9`。

```bash
/usr/bin/python3 test_tools/check_grasp_pose_accuracy.py debug_dumps/shelf_dry_01 --tag-size-m 0.05
```

脚本输出两组 `base_link` 中心与入盒单位法线，以及“记录中心 − Tag 中心”的 Δx、Δy、Δz（mm）、三维距离误差和法线夹角（°）。Tag 的中心和表面法线作为参考，只在终端输出数值。标签族可用 `--tag-family tag36h11` 等选项指定。

### 3. 核对执行臂并实抓

首次上机可先在空旷位置用键盘工具检查所选臂的 TCP 和夹爪。另开交互终端，以下以左臂为例。

```bash
cd /home/xr/seu_ws/src/grasp_box
/home/xr/anaconda3/envs/robot/bin/python -m grasp_box_executor.keyboard_tcp_teleop --arm left --frame base_link
```

按 P 只读当前指尖位姿。需要空载点动时，用 `[` 和 `,` 将显示的步长、速度降到 0.5 cm 和 1 cm/s，再按 R 沿基座 +Z 微移，核对方向与反馈。用 X/Z 检查开合方向，按 0 退出点动工具。真机进场前确认双臂周围及当前位姿至预抓点的路径有余量，保持急停可及。SDK 执行器按笛卡尔轨迹插值，当前流程没有货架碰撞规划。

回到第 1 步定义了 `grasp` 的终端，重新采图并标注。若前面验证的是左臂，请固定左臂；右臂则改成 `--arm right`。

```bash
grasp --executor sdk --arm left --manual-corners
```

在终端看到 `executor=sdk` 后，核对本次摘要。按默认配置，直接回车才会创建机械臂 SDK 会话，输入 `q` 取消。程序依次准备双臂保持目标、打开所选臂夹爪、到 `pre_grasp`、到 `grasp`、合爪、到 `lift_clear`、到 `retreat`，随后关闭会话。退出时继续夹持；抓牢与否需观察盒子是否随夹爪抬起并退出。

每段会打印目标、实测 TCP 与误差。默认在轨迹末端反馈与目标相差超过 **10 mm 或 5°** 时中止后续动作，容差位于 `executor.position_tolerance_m` 和 `executor.orientation_tolerance_deg`。出现未到位时，结合阶段名核对当前姿态、所选臂、TCP 标定和目标可达性。默认 `executor.backend` 为 `dry-run`，`--dry-run` 始终优先；历史图像只允许干跑。

### 按故障位置复查

| 现象 | 下一步 |
| --- | --- |
| 健康检查成功，仍在等待选盒 | 查看 `yolo_mode`。在 `manual_web` 模式打开标注台并提交当前请求，两服务默认串行，选到盒子后才调用视差。 |
| 网页一直显示“连接服务端中…” | 打开 [标注会话状态](http://192.168.31.101:8000/api/v1/manual/status)。`pending.request_id` 是服务端正在等标注的请求；若 `last_summary.outcome` 为 `timeout`，该轮已结束。2026-12-08 的页面曾因提示文字中 `"web_ui"` 的引号触发 JavaScript 语法错误。在 Ada5000 网页模板中把这处提示改成 `<code>web_ui</code>`，重新加载 8000 服务并刷新网页，待徽标显示“在线 · 等待机器人请求”后再发起干跑。 |
| 返回空料道或 HTTP 422 | 空料道正常结束。指定槽位时核对标注格子、`--target-slot` 和 422 返回的具体字段。可用 `grasp --debug-service mask --manual-corners` 单查选盒与分割。 |
| 有 mask、平面拟合失败或抓点偏离 | 检查双目校正图、视差、mask 的覆盖区域、`stereo_swapped`、RGB 外参和现场是否移动。用同一请求编号的文件回放。 |
| SDK 报错或路点超差 | 查看最后一段 `[sdk]` 日志和终端异常，按 P 核对实际 TCP。确认机器人状态、夹持情况和进场路径后重新采图。 |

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

### 3.伸手触碰tag25h9 测试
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

## SDK 末端执行器与键盘点动

从宿主机的交互终端启动。SDK Server 默认地址为 `localhost:50051`，可用 `--server` 指定。

```bash
cd /home/xr/seu_ws/src/grasp_box
conda activate robot
python -m grasp_box_executor.keyboard_tcp_teleop --arm left --frame tcp
```

启动、查看位姿和选择手臂均为只读操作。第一次按运动键时进入 SDK 末端控制模式。默认每按一次平移键移动 3 cm，每按一次旋转键转动 3°。首次从实测位姿起算，后续按键在上次目标位姿上累加，运行中按 H 查看帮助。

| 按键 | 动作 |
| --- | --- |
| W/S、A/D、R/F | 在当前参考系沿 X、Y、Z 正负平移 |
| U/O、I/K、J/L | 绕指尖滚转、俯仰、偏航 |
| Tab、1/2 | 切换 tcp 和 base_link 参考系、选择左臂或右臂 |
| [ / ]、逗号 / 句号 | 调整步长、速度 |
| Z/X、T/G | 夹爪闭合 / 张开、升降腰上 / 下 |
| M、P | 输入 base_link 绝对指尖位姿，显示当前指尖位姿 |
| 空格、Esc | 中止当前末端点动并保持，退出终端工具 |

### Python 调用

`SdkArmExecutor` 接受 bringup 的 `Pose6D(x, y, z, qx, qy, qz, qw)`。位置用米，以 `base_link` 为参考系，目标为夹爪指尖。executor 负责将目标换算成 SDK 的 neutral 法兰位姿，然后按官方 `examples/quanta_x1/arm_control.py` 的方式执行 TOPPRA 平移规划和 SLERP 姿态插值，每 5 ms 发送一个 `set_end_pose()`，最后再发送一次终点并等待 0.1 秒。

```python
from grasp_box_executor import SdkArmExecutor

# grasp_plan 来自 grasp_box_geometry.build_grasp_plan(...)
with SdkArmExecutor() as arm:
    arm.prepare(grasp_plan.arm)
    actual = arm.move_tcp(grasp_plan.arm, grasp_plan.pre_grasp_pose)
```

已有完整计划时也可将实例传给 `execute_pick_sequence(executor, grasp_plan)`，由 bringup 编排准备、夹爪、四段运动及收尾。`move_tcp()` 返回轨迹发送结束后的实测 TCP 位姿。默认平移速度为 0.03 m/s，加速度为 0.3 m/s²。纯旋转以角位移计算 TOPPRA 时长，再进行 SLERP。夹爪下发后等待 1.5 秒，升降腰下发后等待 0.5 秒。SDK 拒绝指令或 RPC 失败时向调用方抛出异常。

左右臂共享末端模式。`prepare(arm)` 在切模式前加载静态 TF、读取双臂各自的 neutral 法兰位姿，切换后先向操作臂、再向另一臂各发一次实测保持目标。切换操作臂时会重新采样并下发双侧保持。空格取消点动时，向操作臂回写当前实测法兰位姿。

相对点动使用 `jog_tcp("left", translation=(0, 0, 0.03), frame="base_link")`，首次从实测位姿起算，后续在该臂上次的目标位姿上累加。在 `base_link` 下，R 为上升，F 为下降。`rotation` 参数为 xyz 旋转增量，单位为弧度。只读查询使用 `read_tcp("left")`，无需 `prepare`。正常退出会关闭本会话的 SDK 通道和心跳。

原 ROS/MoveIt 源码归档在 `grasp_box_executor_disabled/`，colcon 会跳过该目录。

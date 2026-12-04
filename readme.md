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

## 启动 `grasp_box_executor`（末端 TCP 键盘遥操与联调）

> 以下所有命令均在 `seu-development-dev-1` 容器内 `/home/xr/seu_ws` 目录下执行。

### 1. 编译与单元测试（修改代码或首次运行时执行）

```bash
cd /home/xr/seu_ws
colcon build --base-paths src --packages-select grasp_box_executor --symlink-install
source install/local_setup.bash

# 可选：运行运动学单元测试
pytest src/grasp_box/grasp_box_executor/test
```

### 2. 启动命令（按场景三选一）

#### ① 离线演练（零真机运动，可配合 `rviz2` 查看 `/grasp_box/executor/debug_markers`）

```bash
ros2 run grasp_box_executor keyboard_tcp_teleop \
  --backend dry_run --check-moveit
```

#### ② 真机 Mode 1：MoveIt 碰撞规划 + 单臂关节流式执行（**推荐主路径**）

```bash
ros2 run grasp_box_executor keyboard_tcp_teleop \
  --backend moveit_joint_stream \
  --arm left \
  --pos-step-cm 1.0 \
  --linear-speed 0.02 \
  --vel-scale 0.08 \
  --exit-sdk-on-quit
```

#### ③ 真机 Mode 0：实时笛卡尔遥操（已对齐 `neutral` 坐标系 + 跳变保护）

```bash
ros2 run grasp_box_executor keyboard_tcp_teleop \
  --backend cartesian_realtime \
  --arm left \
  --pos-step-cm 1.0 \
  --linear-speed 0.02 \
  --exit-sdk-on-quit
```

> **常用附加参数**：
> - `--recover`：若启动时存在未使能/FAULT，自动清错并重载夹爪（仅物理急停松开时有效）
> - `--arm right`：默认控制右臂（运行中也可按 `1`/`2` 切换）
> - `--frame tcp`：默认以夹爪指尖自身系为参考系（运行中也可按 `Tab` 在 `base_link` ↔ `tcp` 切换）
> - `--rot-step-deg 3.0` / `--angular-speed 15.0`：自定义单次旋转幅度（°）与角速度上限（°/s）

### 3. 键盘操作速查

| 按键 | 功能 |
| --- | --- |
| `W` / `S`、`A` / `D`、`R` / `F` | TCP 平移 `+X/-X`、`+Y/-Y`、`+Z/-Z` |
| `I` / `K`、`J` / `L`、`U` / `O` | 绕 TCP 指尖旋转 `±Pitch`、`±Yaw`、`±Roll` |
| `Tab` / `1` / `2` | 切换 `base_link` ↔ `tcp` 参考系 / 切左臂 / 切右臂 |
| `[` / `]`、`,` / `.` | 实时减小/增大单次步长、降低/提高运动速度 |
| `Z` / `X`、`T` / `G` | 夹爪闭合/张开（`±0.15 rad`）、升降腰上/下（`±2 cm`） |
| `M` / `P` / `H` | 手动输入绝对 TCP 位姿 / 打印详细状态 / 显示帮助 |
| `Space` / `0` / `Esc` (`Ctrl+C`) | 软急停冻结 / 退出 SDK 回 IDLE / 安全退出程序 |
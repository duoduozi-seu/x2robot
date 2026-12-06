# 量子1号Pro SDK开发指南\_V2.1

## 版本信息

| 版本 | 日期 | 作者 | 主要变更 | 
| ----- | ----- | ----- | ----- | 
| V1.0 | 2025-12-04 |  |  | 
| V2.0 | 2025-01-27 | 姜超 | 删除产品介绍部分 | 
| V2.1 | 2025-02-26 |  | 精简内容并定初稿 | 

## 目录

* 1. 概述

* 2. 获取SDK

* 3. 快速开始

* 4. 接口说明

* 5. 示例代码

* 6. FAQ

* 7. 开发注意事项

## 1. 概述

本文档将通过 SDK 安装、示例程序调用及机器人组合控制开发，详细说明如何在量子 1 号上基于 SDK 完成二次开发。在使用 SDK 进行二次开发前，请先阅读《量子 1 号用户手册》。

## 2. 获取SDK

### 2.1 系统要求

#### 2.1.1 硬件要求

* **CPU**：Intel i5 13th以上或同等性能

* **内存**：8GB以上

* **存储**：至少100GB可用磁盘空间

* **网络**：稳定的网络连接

#### 2.1.2 软件环境

| 组件 | 版本要求 | 说明 | 
| ----- | ----- | ----- | 
| **操作系统** | Ubuntu 22.04/24.04 (x86_64) | 推荐LTS版本 | 
| **Python** | 3.10+ | SDK开发语言 | 

### 2.2 SDK获取方式

#### 2.2.1 下载地址

* **官网下载**：访问 [自变量公司官网](https://x2robot.com/) / [github](https://github.com/X-Square-Robot/sdk_robot) 链接下载最新SDK

最新版本SDK下载链接：https://github.com/X-Square-Robot/sdk_robot/releases

或者直接下载：

* `x2robot-1.0.0-py3-none-any.whl`（212.25KB）

* **版本选择**：根据机器人固件版本选择对应的SDK版本，一般最新的SDK版本和最新的整机固件版本都能兼容

#### 2.2.2 URDF模型

* **模型文件**：请访问 https://github.com/X-Square-Robot/sdk_robot/tree/main/urdf/quanta_x1 获取

## 3. 快速开始

### 3.1 系统环境配置

如需安装Ubuntu 和 Python环境请参考官方文档

* Ubuntu 22.04 LTS的安装方法请参考 [Ubuntu官方安装说明](https://ubuntu.com/tutorials/install-ubuntu-desktop#1-overview) [官方安装文件下载](https://releases.ubuntu.com/22.04/)

* [Python 官方网站](https://www.python.org/)

### 3.2 局域网络配置指导

#### 3.2.1 网线连接机器人

用网线连接个人PC和机器人

#### 3.2.2 配置个人PC的局域网IP

1. 打开个人PC的设置-网络-有线的配置（点击有线连接右侧的设置图标）

2. 设置IP为手动配置并配置IP地址和子网掩码，配置完成后点击应用：

   * **IPv4 方式**：手动

   * **地址**：`192.168.10.10`

   * **子网掩码**：`255.255.255.0`

   * **网关**：留空（DNS、路由保持自动）

#### 3.2.3 配置机器人的局域网IP

> **注意**：ssh 登录需要预先配置好机器人的WIFI和无线IP。配置方法参考《量子1号用户手册》WiFi网络配置章节。

ssh登录到机器人（密码 `123`）

```
ssh xr@机器人无线网IP

```

找到和个人PC连接的网口

```
ifconfig

```

通过看连接网线前后的接口状态变化（从没有 `RUNNING` 到 `RUNNING`）看是哪一个网口。

> **截图参考示例**：
>
> * 未插网线：`enp2s0: flags=4099<UP,BROADCAST,MULTICAST> mtu 1500`
>
> * 插上网线：`enp2s0: flags=4163<UP,BROADCAST,RUNNING,MULTICAST> mtu 1500`

添加对应网口的局域网IP和掩码

```
sudo ip addr add 192.168.10.1/24 dev enp2s0

```

#### 3.2.4 重启网口

配置好机器人和本地PC的IP之后，需要重启一下网口才能生效，重启任一端即可。

通过命令行重启（示例中的 `eth0` 需替换为实际网口名，如 `enp2s0`）：

```
# 查看网口
ifconfig

# 重启网口
sudo ifconfig eth0 down
sudo ifconfig eth0 up

```

或者通过UI点击关闭之后再重新开启（系统右上角菜单 -> 有线 已连接 -> 关闭 -> 重新开启）。

#### 3.2.5 确认连通性

最后在个人PC上ping一下确认是否连通

```
ping 192.168.10.1

```

正常连通时终端将持续返回类似 `64 bytes from 192.168.10.1: icmp_seq=1 ttl=64 time=0.273 ms` 的响应。

### 3.3 SDK安装

#### 3.3.1 安装依赖

```
sudo apt-get update
sudo apt install python3-pip
sudo apt install ffmpeg

```

#### 3.3.2 更新pip镜像源（For 国内用户）

安装SDK时部分依赖下载可能会很慢，国内用户可以更换pip镜像源进行下载

```
# 配置为清华大学源
pip config set global.index-url https://pypi.tuna.tsinghua.edu.cn/simple
# 或配置为阿里云源
# pip config set global.index-url https://mirrors.aliyun.com/pypi/simple/

```

#### 3.3.3 虚拟环境配置

Ubuntu 24.04 和Ubuntu 22.04的默认Python版本可能有区别，用户需要根据自身的安装版本配置虚拟环境

```
# Ubuntu 24.04 安装Python依赖虚拟环境
sudo apt install python3.12-venv

# Ubuntu 22.04 安装Python依赖虚拟环境
# sudo apt install python3.10-venv

# 创建虚拟环境
python3 -m venv .venv

# 激活虚拟环境
source .venv/bin/activate

```

#### 3.3.4 安装sdk

```
# 安装whl包
pip install x2robot-1.0.0-py3-none-any.whl

```

### 3.4 运行第一个程序

#### 3.4.1 连接测试

创建 `check_connect.py`：

```
from typing import Annotated
import typer
from x2robot import connect
from x2robot.sdk import PingRequest

def main(
    server: Annotated[str, typer.Option(help="server address, e.g., localhost:50051")] = "localhost:50051",
):
    robot = connect(f"x2://{server}")

    request = PingRequest(payload="Hello, X2Robot!")

    response = robot.benchmark.ping(request)
    if response.payload == "Pong to: Hello, X2Robot!":
        print("Connection to X2Robot SDK server successful!")
        print(f"Response payload:[{response.payload}]")
    else:
        print("Unexpected response:", response.payload)

if __name__ == "__main__":
    typer.run(main)

```

#### 3.4.2 运行程序

```
# 运行测试程序(改为机器人的ip)
python3 check_connect.py --server 192.168.10.1:50051

# 预期输出示例
Connection to X2Robot SDK server successful!
Response payload:[Pong to: Hello, X2Robot!]

```

### 3.5 确认网络已关闭代理

在一个终端执行相机图像获取示例脚本：https://github.com/X-Square-Robot/sdk_robot/blob/main/examples/camera.py

```
python3 camera.py head rgb-stream --server 192.168.10.1:50051

```

在另一个终端执行

```
sudo netstat -anp | grep 50051

```

确认是否只有名为 `python3` 的进程有创建 `50051` 端口的 tcp 连接。

> **正常输出示例**：
>
> ```
> tcp6       0      0 192.168.10.10:46984     192.168.10.1:50051      ESTABLISHED 3519265/python3
> tcp6       0      0 192.168.10.10:46996     192.168.10.1:50051      ESTABLISHED 3519265/python3
> 
> ```

如果有其他进程也创建了 `50051` 端口的连接，例如下面这种情况：

> **异常输出示例**（存在 `qzhddr_agen` 等进程）：
>
> ```
> tcp        0      0 192.168.10.1:50051      192.168.10.10:42090     ESTABLISHED 3527937/qzhddr_agen
> tcp        0      0 192.168.10.10:42098     192.168.10.1:50051      ESTABLISHED 3527937/qzhddr_agen
> tcp        0      0 192.168.10.10:42108     192.168.10.1:50051      ESTABLISHED 3527937/qzhddr_agen
> tcp        0    218 192.168.10.1:50051      192.168.10.10:42100     ESTABLISHED 3527937/qzhddr_agen
> tcp6       0      0 192.168.10.10:42100     192.168.10.1:50051      ESTABLISHED 3552155/python3
> tcp6       0      0 192.168.10.10:42090     192.168.10.1:50051      ESTABLISHED 3552155/python3
> 
> ```

需要先关闭这个进程，确保网络代理是关闭的，否则容易导致使用过程中连接中断。

### 3.6 其他功能示例

参考 https://github.com/X-Square-Robot/sdk_robot/tree/main/examples 里面的示例或者压缩包里的示例，以调用第五章定义的接口。

> **提示**：运行 `examples` 的示例需要加上参数 `--server 机器人IP:50051`
>
> Eg: `python3 head_control.py --server 192.168.10.1:50051`

### 3.7 卸载SDK

更新版本时需要将之前版本SDK卸载

> **注意**：卸载也需要在SDK虚拟环境中执行

```
# 卸载x2robot，假设你之前装了0.1.8版本
pip uninstall x2robot-0.1.8-py3-none-any.whl

```

## 4. 接口说明

### 4.1 接口分类

#### 4.1.1 控制模块

**底盘控制 (`ChassisController`)**

* `set_control_mode()` - 设置底盘控制模式

* `get_control_mode()` - 获取当前底盘控制模式

* `move_to_global_position()` - 移动到全局位置

* `move_to_relative_position()` - 移动到相对位置

* `set_velocity()` - 设置速度控制

* `set_virtual_zero_point()` - 设置虚拟零点

* `get_virtual_zero_point()` - 获取虚拟零点

* `get_global_position()` - 获取全局位置

* `get_relative_position()` - 获取相对位置

* `get_odometry()` - 获取里程计

* `get_odometry_stream()` - **获取里程计流数据**

* `get_pose_stream()` - **获取位置信息流**

**头部控制 (`HeadController`)**

* `set_pose()` - 设置头部姿态

* `get_pose()` - 获取头部姿态

* `reset()` - 重置头部

* `get_joint_states_stream()` - **获取头部关节状态数据流**

* *(注：4.2.2 详细说明中还包含 `get_motor_status()` - 获取电机状态)*

**机器人控制模式 (`RobotControl`)**

* `set_manipulator_control_mode()` - 设置手臂控制模式

* `get_manipulator_control_mode()` - 获取手臂控制模式

**机械臂控制 (`LeftArmController` / `RightArmController`)**

* `set_joint_positions()` - 设置关节位置

* `set_end_pose()` - 设置末端姿态

* `get_joint_states()` - 获取关节状态

* `get_end_pose()` - 获取末端姿态

* `get_joint_states_stream()` - **获取关节状态数据流**

* `get_end_pose_stream()` - **获取末端位姿数据流**

**夹爪控制 (`LeftGripperController` / `RightGripperController`)**

* `set_position()` - 设置夹爪位置

* `get_position()` - 获取夹爪位置

* `get_joint_states_stream()` - **获取关节状态数据流**

**腰部控制 (`LiftController`)**

* `set_lift_position()` - 设置升降位置

* `get_lift_position()` - 获取升降位置

* `get_joint_states_stream()` - **获取关节状态数据流**

#### 4.1.2 感知模块

**头部相机系统 (`HeadCamera`)**

* `get_rgb_image()` - 获取单张RGB图像

* `get_depth_image()` - 获取单张深度图像

* `get_rgb_video_stream()` - 获取RGB图像流

* `get_depth_video_stream()` - 获取深度图像流

**左/右臂相机系统 (`LeftArmCamera` / `RightArmCamera`)**

* `get_raw_image()` - 获取单张RGB图像

* `get_video_stream()` - 获取RGB图像流

**激光雷达传感器 (`RadarService`)**

* `get_laser_scan()` - 获取激光扫描数据

* `get_laser_scan_stream()` - 获取激光扫描流数据

**IMU传感器 (`Imu`)**

* `get_chassis_imu()` - 获取IMU数据

* `get_chassis_imu_stream()` - 获取IMU流数据

* `get_imu_sensor_status()` - 获取IMU传感器状态

**距离传感器 (`Tof` / `Ultrasonic`)**

* `get_chassis_tof_1()`, `get_chassis_tof_2()` - 获取单点红外传感器数据

* `get_chassis_tof_1_stream()`, `get_chassis_tof_2_stream()` - 获取单点红外传感器流数据

* `get_chassis_ultrasonic_1~4()` - 获取超声波传感器数据

* `get_chassis_ultrasonic_1~4_stream()` - 获取超声波传感器流数据

**深度相机系统 (`ChassisFrontCamera--Depth Points`)**

* `get_chassis_depth_points()` - 获取深度相机点云数据

* `get_chassis_depth_points_stream()` - 获取深度相机点云数据流

#### 4.1.3 导航模块

* `start_mapping()` - 开始建图

* `stop_mapping()` - 停止并保存建图

* `set_navigation_mode()` - 设置导航模式

* `start_localization()` - **开启定位**

* `stop_localization()` - **结束定位**

#### 4.1.4 系统管理

**系统控制 (`System`)**

* `set_work_mode()` - 设置工作模式

* `emergency_stop()` - 紧急停止

* `get_static_info()` - 获取机器人静态信息（包含型号，设备ID, 软件版本号，硬件版本号）

* `get_dynamic_info()` - 获取系统动态信息（包含电源状态，CPU, 内存占用等）

* `quit_sdk_mode()` - 退出SDK模式

### 4.2 接口详细说明

#### 4.2.1 底盘控制接口

> **注意**：请在一个相对空旷的场景下控制底盘，否则容易发生撞击

##### `set_control_mode(mode)`

设置底盘控制模式

**参数**：

* `ChassisControlModeParam.mode`: `ChassisControlMode` - 控制模式

**返回值**：`ExecutionResult`

**控制模式**：

* `GLOBAL`：全局绝对位置控制（相对于地图坐标系）

* `RELATIVE`：相对位置控制（相对于虚拟零点，**推荐**）

* `VELOCITY`：直接速度控制

**示例（参考 `examples.zip` 里的 `chassis_control.py`）**：

```
# 设置为相对位置控制模式
robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.RELATIVE))
robot.chassis.move_to_relative_position(ChassisPosition(x=0.25, y=0.0, yaw=0.0))

# 设置绝对位置控制模式
robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.GLOBAL))
robot.chassis.move_to_global_position(ChassisPosition(x=current_position.x + 0.25, y=current_position.y, yaw=current_position.yaw))

```

##### `get_control_mode()`

获取当前底盘控制模式

**返回值**：`ChassisControlModeParam`

**示例（参考 `examples.zip` 里的 `chassis_control.py`）**：

```
mode = robot.chassis.get_control_mode()

```

##### `move_to_global_position(position)`

移动到全局位置（**需先设置GLOBAL模式**）

> **注意**：该接口使用机器人内置导航模式，第一次调用时需要先建图和保存地图

**参数**：

* `position`: `ChassisPosition` - 目标位置 `(x, y, yaw)`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `chassis_control.py`）**：

```
# 移动到全局坐标(1.0, 0.5, 0.0)
position = ChassisPosition(x=1.0, y=0.5, yaw=0.0)
result = robot.chassis.move_to_global_position(position)

```

##### `move_to_relative_position(position)`

移动到相对位置（**需先设置RELATIVE模式和虚拟零点**）

> **注意**：该接口使用机器人内置导航模式，第一次调用时需要先建图和保存地图

**参数**：

* `position`: `ChassisPosition` - 目标位置 `(x, y, yaw)`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `chassis_control.py`）**：

```
current_position = robot.chassis.get_global_position()
print(f"全局位置: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")
robot.chassis.set_virtual_zero_point(current_position)
robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.RELATIVE))
robot.chassis.move_to_relative_position(ChassisPosition(x=0.25, y=0.0, yaw=0.0))

```

##### `set_velocity(velocity)`

设置速度控制（需先设置VELOCITY模式），量子一号底盘只支持x方向（即前进/后退）的线速度控制

**参数**：

* `velocity`: `ChassisVelocity` - 速度 `(vel_x, vel_y, vel_yaw)`，单位 `m/s`，`rad/s`

**参数限制范围**：`[-2.0, 2.0]`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `chassis_control.py`）**：

```
# 设置速度：x方向0.25m/s，y方向0，转向0，持续2s
for i in range(40):
    cur_velocity = ChassisVelocity(vel_x=0.25, vel_y=0.0, vel_yaw=0.0)
    robot.chassis.set_velocity(cur_velocity)
    time.sleep(0.05)
time.sleep(0.5)

```

> **注意**：安全考虑，底盘的速度控制需要命令频率大于10HZ机器人才会响应，需要用户自主控制发送频率

##### `set_virtual_zero_point(position)`

设置虚拟零点（相对运动的原点）

**参数**：

* `position`: `ChassisPosition` - 目标位置 `(x, y, yaw)`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `chassis_control.py`）**：

```
current_position = robot.chassis.get_global_position()
print(f"全局位置: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")
robot.chassis.set_virtual_zero_point(current_position)

```

##### `get_virtual_zero_point()`

获取虚拟零点

**返回值**：`ChassisPosition`

**示例**：

```
position = robot.chassis.get_virtual_zero_point()

```

##### `get_global_position()`

获取全局位置

**返回值**：`ChassisPosition`

**示例**：

```
current_position = robot.chassis.get_global_position()
print(f"全局位置: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")

```

##### `get_relative_position()`

获取相对位置

**返回值**：`ChassisPosition`

**示例**：

```
current_position = robot.chassis.get_global_position()
print(f"全局位置: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")

```

> **⚠️ 文档核对勘误说明**：原 PDF 第 17 页此处示例代码误粘贴了 `get_global_position()`，实际调用应为 `robot.chassis.get_relative_position()`（参见第 5.1.2 节示例代码）。

##### `get_odometry()`

获取里程计

**返回值**：`Odometry`

**示例**：

```
# 伪代码
current_odometry = robot.chassis.get_odometry()
print(current_odometry)

```

##### `get_odometry_stream()`

获取里程计

**返回值**：`Odometry` 迭代器

**示例**：

```
# 伪代码
stream = robot.chassis.get_odometry_stream()
for msg in stream:
    print(msg)

```

##### `get_pose_stream()`

获取里程计 *(注：4.1.1 节中描述为“获取位置信息流”)*

**返回值**：`PoseStamped` 迭代器

**示例**：

```
# 伪代码
stream = robot.chassis.get_pose_stream()
for msg in stream:
    print(msg)

```

#### 4.2.2 头部控制接口

##### `set_pose(pose)`

设置头部姿态

**参数**：

* `pose`: `HeadPose` - 头部姿势 `(pitch, yaw)`

**参数限制范围**：

* `pitch`: `[-0.06 ~ 0.9]`

* `yaw`: `[-1.20 ~ 1.20]`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `head_control.py`）**：

```
robot.head.set_pose(HeadPose(yaw=0.0, pitch=0.0))

```

##### `get_pose()`

获取头部状态

**返回值**：`HeadPose`

**示例（参考 `examples.zip` 里的 `head_control.py`）**：

```
head_state = robot.head.get_pose()
print(head_state)

```

##### `reset()`

重置头部状态（`pitch=0.0, raw=0.0`） *(注：原 PDF 为 `raw=0.0`，应为 `yaw=0.0` 之笔误)*

**返回值**：`ExecutionResult`

**示例**：

```
robot.head.reset()

```

##### `get_motor_status()`

获取电机状态

**返回值**：`JointMotorStatus`

**示例（参考 `examples.zip` 里的 `head_control.py`）**：

```
head_motor_status = robot.head.get_motor_status()
if (head_motor_status.all_joints_healthy):
    print("All joints are healthy")
    for motor in head_motor_status.joint_motor_status:
        if motor.state_code == MotorStateCode.ENABLE:
            print(f"Joint {motor.joint_id} is enabled")
        else:
            print(f"Joint {motor.joint_id} is not enabled")
else:
    print("Some joints are not healthy")
    for motor in head_motor_status.joint_motor_status:
        if not motor.error_bit_code == MotorErrorCode.MOTOR_HEALTHY:
            print(f"Joint not healthy : {motor.error_bit_code}, state: {motor.state_code}")

```

##### `get_joint_states_stream()`

获取关节状态

**返回值**：`JointState` 迭代器

**示例**：

```
stream = robot.head.get_joint_states_stream()
for msg in stream:
    print(msg)

```

#### 4.2.3 机械臂控制接口

##### `set_manipulator_control_mode(mode)`

设置机器人手臂控制模式

**参数**：

* `ManipulatorControlModeParam.mode`: 关节控制模式

  * `MANIPULATOR_END_POSE`: 末端位姿控制模式，当设置SDK模式时，默认为该模式

  * `MANIPULATOR_JOINT_POSITIONS`: 关节角度控制模式

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `arm_control.py`）**：

```
robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_END_POSE))

```

> **提示**：当前不支持单独设置左臂或者右臂的控制模式，这里需要通过 `robot_control` 调用

> **注意**：不建议在运行过程中切换控制模式，会对电机有冲击

##### `get_manipulator_control_mode()`

获取手臂控制模式

**返回值**：`ManipulatorControlModeParam`

**示例（参考 `examples.zip` 里的 `arm_control.py`）**：

```
robot.robot_control.get_manipulator_control_mode()

```

##### `set_joint_positions(positions)`

控制关节角度，**需先设置为SDK工作模式和MANIPULATOR_JOINT_POSITIONS控制模式**

**参数**：

* `positions`: `JointPositions` - 6个关节角度（弧度）

**参数范围限制**：

关节顺序：从肩膀到手腕（以左手臂为例），右手就是 *(注：原 PDF 此处句子未写完，右臂同为 6 关节顺序)*：

1. `left_arm_joint1`: `[-2.792 ~ 2.792]`

2. `left_arm_joint2`: `[0.0 ~ 3.44]`

3. `left_arm_joint3`: `[-3.14 ~ 0.0]`

4. `left_arm_joint4`: `[-1.57 ~ 1.57]`

5. `left_arm_joint5`: `[-1.4 ~ 1.4]`

6. `left_arm_joint6`: `[-1.745 ~ 1.745]`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `arm_control.py`）**：

```
robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))

# set arm control mode to joint positions
result = robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS))
joint_state = robot.right_arm.get_joint_states()
print(joint_state)

# print(result)
joint1_pos = joint_state.position[0]
joint2_pos = joint_state.position[1]
joint3_pos = joint_state.position[2]
joint4_pos = joint_state.position[3]
joint5_pos = joint_state.position[4]
joint6_pos = joint_state.position[5]

print(f"joint6_pos:{joint6_pos}")
# MANIPULATOR_JOINT_POSITIONS  # 注：原PDF第22页第18行此处为孤立文本，已注释以保证语法正确
for i in range(10):
    joint_positions = JointPositions()
    joint6_pos += 0.01  # 移动6关节
    joint_positions.positions = [joint1_pos, joint2_pos, joint3_pos, joint4_pos, joint5_pos, joint6_pos]
    print(f"{joint6_pos}")
    result = robot.right_arm.set_joint_positions(joint_positions)
    time.sleep(0.1)
    print(result)

joint_state = robot.right_arm.get_joint_states()
# print(joint_state)
time.sleep(2)
joint6_pos = joint_state.position[5]
print(f"joint6_pos:{joint6_pos}")

```

> **注意**：注意设置关节角度时如果目标角度和当前角度距离过大，可能会引起较大的抖动，建议以当前位置为基础小幅度累加到目标位置附近

##### `set_end_pose(pose)`

控制末端执行器姿态，**需先设置为SDK工作模式和MANIPULATOR_END_POSE控制模式**

**参数**：

* `pose`: `Pose` - 目标姿态（位置+姿态）

**参数范围限制**：

* `position.x`: `[-5.0, 5.0]`

* `position.y`: `[-5.0, 5.0]`

* `position.z`: `[-5.0, 5.0]`

* `orientation.x`: `[-3.14, 3.14]`

* `orientation.y`: `[-3.14, 3.14]`

* `orientation.z`: `[-3.14, 3.14]`

* `orientation.w`: `[-3.14, 3.14]`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `arm_control.py`）**：

```
robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_END_POSE))
# 假设当前位姿是如下
pose = Pose()
pose.position = Point()
pose.position.x = 0.0
pose.position.y = 0.0
pose.position.z = 0.0
pose.orientation = Quaternion()
pose.orientation.x = 0.0
pose.orientation.y = 0.0
pose.orientation.z = 0.0
pose.orientation.w = 1.0
for i in range(1):
    pose.position.z += 0.03  # 以一个较小的偏移累加，否则会控制太快
    robot.right_arm.set_end_pose(pose)
    time.sleep(0.2)

```

> **注意**：注意设置关节位姿时如果目标位姿和当前位姿距离过大，可能会引起较大的抖动，建议以当前位姿为基础小幅度累加到目标位置附近

##### `get_joint_states()`

获取关节状态信息

**返回值**：`JointState`

**示例**：

```
joint_state = robot.left_arm.get_joint_states()
print(f"关节名称: {joint_state.name}")
print(f"关节位置: {joint_state.position}")
print(f"关节速度: {joint_state.velocity}")
print(f"关节力矩: {joint_state.effort}")

```

##### `get_end_pose()`

获取末端姿态

**返回值**：`PoseStamped`

**示例**：

```
cur_pose = robot.left_arm.get_end_pose()
print(f"current_position: {cur_pose}")  # 注：原PDF第24页末尾漏了右括号 )，此处已补全

```

##### `get_joint_states_stream()`

获取关节状态流

**返回值**：`JointState` 迭代器

**示例**：

```
stream = robot.left_arm.get_joint_states_stream()
for msg in stream:
    print(msg)

```

##### `get_end_pose_stream()`

获取末端位姿流

**返回值**：`PoseStamped` 迭代器

**示例**：

```
stream = robot.left_arm.get_end_pose_stream()
for msg in stream:
    print(msg)

```

#### 4.2.4 夹爪控制

##### `set_position(position)`

设置夹爪位置，电机旋转弧度值，**需先设置为SDK工作模式**

**参数**：

* `position`: `GripperPosition`

**参数范围限制**：

* `position`: `[0.0 ~ 4.5]`

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `gripper_control.py`）**：

```
robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))

robot.right_gripper.set_position(GripperPosition(position=0.5))
sleep(0.05)
position = robot.right_gripper.get_position()
print(position)

```

##### `get_position()`

获取夹爪位置

**返回值**：`GripperPosition`

**示例**：

```
position = robot.left_gripper.get_position()
print(position)

```

##### `get_joint_states_stream()`

获取关节状态

**返回值**：`JointState` *(注：返回迭代器)*

**示例**：

```
stream = robot.left_gripper.get_joint_states_stream()
for msg in stream:
    print(msg)

```

#### 4.2.5 腰部控制

##### `set_lift_position(position)`

设置升降位置，**需先设置为SDK工作模式**

**参数**：

* `position`: `LiftPosition`

**参数范围限制**：

* `position`: `[0.0 ~ 0.78]`

**返回值**：`ExecutionResult`

**示例**：

```
cur_position = robot.lift.get_lift_position()
print(f"current_position: {cur_position}")
lift_position = LiftPosition(position=cur_position.position + 0.2)
robot.lift.set_lift_position(lift_position)

```

##### `get_lift_position()`

获取升降位置

**返回值**：`LiftPosition`

**示例**：

```
position = robot.lift.get_lift_position()

```

##### `get_joint_states_stream()`

获取关节状态

**返回值**：`JointState` *(注：返回迭代器)*

**示例**：

```
stream = robot.lift.get_joint_states_stream()
for msg in stream:
    print(msg)

```

#### 4.2.6 头部相机系统

##### `get_rgb_image()`

获取单张RGB图像

**返回值**：`CompressedImage`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
image = robot.head_camera.get_rgb_image()
image_bytes = bytes(image.data)
is_depth = "depth" in image.format.lower()

if is_depth:
    image_bytes = image_bytes[12:]
np_arr = np.frombuffer(image_bytes, np.uint8)

if is_depth:
    frame = cv2.imdecode(np_arr, cv2.IMREAD_UNCHANGED)
else:
    frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

if frame is not None:
    display_frame = frame
    if is_depth:
        # Normalize the 16-bit depth image to an 8-bit grayscale image for visualization
        display_frame = cv2.normalize(frame, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
        # Apply a colormap for better visualization
        display_frame = cv2.applyColorMap(display_frame, cv2.COLORMAP_JET)

    cv2.imshow(source, display_frame)
    if is_stream:
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise KeyboardInterrupt("Stream stopped by user ('q' pressed).")
    else:
        print("-> Press any key in the image window or close it to continue.")
        while cv2.getWindowProperty(source, cv2.WND_PROP_VISIBLE) >= 1:
            if cv2.waitKey(100) != -1:
                break
else:
    print(f"Could not decode image from {source}.")

```

##### `get_depth_image()`

获取单张深度图像

**返回值**：`CompressedImage`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
image = robot.head_camera.get_depth_image()

```

##### `get_rgb_video_stream()`

获取RGB图像流

**返回值**：`Iterator[CompressedImage]`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
images = robot.head_camera.get_rgb_video_stream()
for image in images:
    # 处理响应
    pass

```

##### `get_depth_video_stream()`

获取深度图像流

**返回值**：`Iterator[CompressedImage]`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
images = robot.head_camera.get_depth_video_stream()
for image in images:
    # 处理响应
    pass

```

#### 4.2.7 左臂相机系统

> **⚠️ 文档核对勘误说明**：4.1.2 节接口分类和 5.2.1 节完整示例代码（`camera.py`）中，左/右臂相机的方法名为 `get_raw_image()` 和 `get_video_stream()`；而本节（4.2.7）与 4.2.8 节中写成了 `get_rgb_image()` 和 `get_rgb_video_stream()`。开发时请优先参考 5.2.1 节或实测 SDK 包内接口名。

##### `get_rgb_image()`

获取单张RGB图像

**返回值**：`CompressedImage`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
image = robot.left_arm_camera.get_rgb_image()

```

##### `get_rgb_video_stream()`

获取RGB图像流

**返回值**：`Iterator[CompressedImage]`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
images = robot.left_arm_camera.get_rgb_video_stream()
for image in images:
    # 处理响应
    pass

```

#### 4.2.8 右臂相机系统

##### `get_rgb_image()`

获取单张RGB图像

**返回值**：`CompressedImage`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
image = robot.right_arm_camera.get_rgb_image()

```

##### `get_rgb_video_stream()`

获取RGB图像流

**返回值**：`Iterator[CompressedImage]`

**示例（参考 `examples.zip` 里的 `camera.py`）**：

```
images = robot.right_arm_camera.get_rgb_video_stream()
for image in images:
    # 处理响应
    pass

```

#### 4.2.9 激光雷达传感器

##### `get_laser_scan()`

获取激光雷达扫描数据

**返回值**：`LaserScan`

**示例（参考 `examples.zip` 里的 `radar.py`）**：

```
scan_data = robot.radar.get_laser_scan()

print(f"Angle Range: [{scan_data.angle_min:.3f}, {scan_data.angle_max:.3f}] rad")
print(f"Angle Increment: {scan_data.angle_increment:.6f} rad")
print(f"Time Increment: {scan_data.time_increment:.9f} s")

```

##### `get_laser_scan_stream()`

获取激光雷达扫描流数据

**返回值**：`Iterator[LaserScan]`

**示例（参考 `examples.zip` 里的 `radar.py`）**：

```
for scan_data in robot.radar.get_laser_scan_stream():
    print(f"Angle Range: [{scan_data.angle_min:.3f}, {scan_data.angle_max:.3f}] rad")
    print(f"Angle Increment: {scan_data.angle_increment:.6f} rad")
    print(f"Time Increment: {scan_data.time_increment:.9f} s")

```

#### 4.2.10 IMU传感器

> **⚠️ 文档核对勘误说明**：本节接口标题及 5.1.4 节完整代码中的方法名为 `get_chassis_imu()` 和 `get_chassis_imu_stream()`，但本节下方伪代码中写成了 `robot.imu.get_imu()` 和 `robot.imu.get_imu_stream()`。开发时请以 `get_chassis_imu()` / `get_chassis_imu_stream()`（5.1.4 节）为准。

##### `get_chassis_imu()`

获取IMU数据

**返回值**：`Imu`

**示例（参考 `examples.zip` 里的 `imu.py`）**：

```
imu_data = robot.imu.get_imu()

# 伪代码
print(f"Orientation Quaternion: {imu_data.orientation}")
print(f"Angular Velocity: {imu_data.angular_velocity}")
print(f"Linear Acceleration: {imu_data.linear_acceleration}")

```

##### `get_chassis_imu_stream()`

获取IMU流数据

**返回值**：`Iterator[Imu]`

**示例（参考 `examples.zip` 里的 `imu.py`）**：

```
# 伪代码
for imu_data in robot.imu.get_imu_stream():
    print(f"Orientation Quaternion: {imu_data.orientation}")
    print(f"Angular Velocity: {imu_data.angular_velocity}")
    print(f"Linear Acceleration: {imu_data.linear_acceleration}")

```

##### `get_imu_sensor_status()` **暂不支持**

获取IMU传感器状态

**返回值**：`SensorStatus`

**示例（参考 `examples.zip` 里的 `imu.py`）**：

```
status = robot.imu.get_imu_sensor_status()
print(f"IMU Sensor Status Code: {status.state_code}, Error Bit Code: {status.error_bit_code}")

```

#### 4.2.11 TOF单点红外传感器

##### `get_chassis_tof_1()`，`get_chassis_tof_2()`

获取单点红外传感器数据

**返回值**：`Range`

**示例（参考 `examples.zip` 里的 `tof.py`）**：

```
range_data = robot.tof.get_chassis_tof_1()

print(f"  - Distance: {range_data.range:.3f} m")
print(f"  - Radiation Type: {range_data.radiation_type}")
print(f"  - Field of View: {range_data.field_of_view:.3f} rad ({math.degrees(range_data.field_of_view):.1f}°)")
print(f"  - Min Range: {range_data.min_range:.2f} m")
print(f"  - Max Range: {range_data.max_range:.2f} m")

```

##### `get_chassis_tof_1_stream()`，`get_chassis_tof_2_stream()`

获取单点红外传感器流数据

**返回值**：`Iterator[Range]`

**示例（参考 `examples.zip` 里的 `tof.py`）**：

```
for range_data in robot.tof.get_chassis_tof_1_stream():
    print(f"  - Distance: {range_data.range:.3f} m")
    print(f"  - Radiation Type: {range_data.radiation_type}")
    print(f"  - Field of View: {range_data.field_of_view:.3f} rad ({math.degrees(range_data.field_of_view):.1f}°)")
    print(f"  - Min Range: {range_data.min_range:.2f} m")
    print(f"  - Max Range: {range_data.max_range:.2f} m")

```

#### 4.2.12 Ultrasonic超声波传感器

##### `get_chassis_ultrasonic_1~4()`

获取超声波传感器数据

**返回值**：`Range`

**示例（参考 `examples.zip` 里的 `ultrasonic.py`）**：

```
range_data = robot.tof.get_chassis_ultrasonic_1()

print(f"  - Distance: {range_data.range:.3f} m")
print(f"  - Radiation Type: {range_data.radiation_type}")
print(f"  - Field of View: {range_data.field_of_view:.3f} rad ({math.degrees(range_data.field_of_view):.1f}°)")
print(f"  - Min Range: {range_data.min_range:.2f} m")
print(f"  - Max Range: {range_data.max_range:.2f} m")

```

##### `get_chassis_ultrasonic_1~4_stream()`

获取超声波传感器流数据

**返回值**：`Iterator[Range]`

**示例（参考 `examples.zip` 里的 `ultrasonic.py`）**：

```
for range_data in robot.tof.get_chassis_ultrasonic_1_stream():
    print(f"  - Distance: {range_data.range:.3f} m")
    print(f"  - Radiation Type: {range_data.radiation_type}")
    print(f"  - Field of View: {range_data.field_of_view:.3f} rad ({math.degrees(range_data.field_of_view):.1f}°)")
    print(f"  - Min Range: {range_data.min_range:.2f} m")
    print(f"  - Max Range: {range_data.max_range:.2f} m")

```

#### 4.2.13 DepthPoints深度相机系统

##### `get_chassis_depth_points()`

获取深度相机点云数据

**返回值**：`PointCloud2`

**示例（参考 `examples.zip` 里的 `depth_points.py`）**：

```
msg = robot.depth_points.get_chassis_depth_points()

# 伪代码
endian = ">" if msg.is_bigendian else "<"
byte_data = bytes(msg.data)
for i in range(msg.width * msg.height):
    point_start = i * msg.point_step
    point_data_bytes = byte_data[point_start : point_start + msg.point_step]

    x = struct.unpack_from(f"{endian}{formats['x']}", point_data_bytes, offsets["x"])[0]
    y = struct.unpack_from(f"{endian}{formats['y']}", point_data_bytes, offsets["y"])[0]
    z = struct.unpack_from(f"{endian}{formats['z']}", point_data_bytes, offsets["z"])[0]

    points.append(Point(x, y, z))

```

##### `get_chassis_depth_points_stream()`

获取深度相机点云流数据

**返回值**：`Iterator[PointCloud2]`

**示例（参考 `examples.zip` 里的 `depth_points.py`）**：

```
# 伪代码
for msg in robot.depth_points.get_chassis_depth_points_stream():
    pass

```

#### 4.2.14 系统管理接口

##### `set_work_mode(mode)`

设置机器人工作模式

**参数**：

* `mode`: `RobotWorkMode` - 工作模式 *(注：实际调用时需用 `RobotModeParam(mode=RobotWorkMode.SDK)` 包装，见下方示例)*

**工作模式**：

* `IDLE`：空闲模式，目前不支持，设置会报错

* `INFERE`：推理模式，目前不支持，设置会报错

* `COLLECT`：数据采集模式，目前不支持，设置会报错

* `SDK`：**SDK开发模式，目前只支持该模式**

> **提示**：
>
> * 二次开发者要对机器人进行控制，必须进入此模式才能控制
>
> * 当用户断开连接超过30s之后，机器人会自动退出SDK模式

**示例（参考 `examples.zip` 里的 `system.py`）**：

```
# 设置为SDK开发模式
mode_param = RobotModeParam(mode=RobotWorkMode.SDK)
result = robot.system.set_work_mode(mode_param)
print(result.is_success)

```

##### `emergency_stop()`

紧急停止

**返回值**：`ExecutionResult`

**示例**：

```
# 紧急停止所有运动
result = robot.system.emergency_stop()
print(result.is_success)

```

##### `get_static_info()`

获取机器人静态信息（包含型号，设备ID, 软件版本号，硬件版本号）

**返回值**：`RobotStaticInfo`

**示例**：

```
result = robot.system.get_static_info()
print(result)

```

##### `get_dynamic_info()`

获取系统动态信息（包含电源状态，CPU, 内存占用等）

**返回值**：`RobotDynamicInfo`

**示例**：

```
result = robot.system.get_dynamic_info()
print(result)

```

##### `quit_sdk_mode()`

用户显示调用退出SDK模式，退出SDK模式之后，机器人会切换到IDLE模式

**返回值**：`ExecutionResult`

**示例**：

```
result = robot.system.quit_sdk_mode()
print(result.is_success)

```

#### 4.2.15 导航模块接口

##### `start_mapping()`

开始建图

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `navigation.py`）**：

```
robot.navigation.start_mapping()

```

##### `stop_mapping()`

停止并保存建图

**参数**：`SaveMapParam`

* `map_name`：保存的地图名，目前只支持保存在机器人本体上

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `navigation.py`）**：

```
robot.navigation.stop_mapping(SaveMapParam(map_name="test"))

```

##### `set_navigation_mode()`

设置导航模式

**参数**：`NavigationModeParam`

* `mode`：导航模式

  * `BUILT_IN_NAVIGATION`：机器人内置导航模式

  * `USER_CUSTOM_NAVIGATION`：关闭内置导航，由用户自主实现导航控制

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `navigation.py`）**：

```
robot.navigation.set_navigation_mode(NavigationModeParam(mode=NavigationMode.USER_CUSTOM_NAVIGATION))

```

##### `start_localization()`

开启特定地图的定位

**参数**：`SaveMapParam`

* `map_name`：开启定位的地图名

**返回值**：`ExecutionResult`

**示例（参考 `examples.zip` 里的 `navigation.py`）**：

```
robot.navigation.start_localization(SaveMapParam(map_name="test"))

```

##### `stop_localization()`

停止定位

**参数**：无

**返回值**：`ExecutionResult`

**示例**：

```
robot.navigation.stop_localization()

```

### 4.3 数据类型说明

#### Header

```
class Header:
    stamp: builtin_interfaces_.Time  # 注：原PDF第39页写为 `builtin_interfaces_.Time
    frame_id: str

```

#### 4.3.1 位置姿态类

##### Point

```
class Point:
    x: float  # X坐标 (米)
    y: float  # Y坐标 (米)
    z: float  # Z坐标 (米)

```

##### Quaternion

```
class Quaternion:
    x: float  # 四元数X分量
    y: float  # 四元数Y分量
    z: float  # 四元数Z分量
    w: float  # 四元数W分量

```

##### Pose

```
class Pose:
    position: Point          # 位置
    orientation: Quaternion  # 姿态

```

##### PoseStamped

```
class PoseStamped:  # 注：原PDF第40页代码块内误写为 class Pose:
    header: Header
    pose: Pose  # 位置

```

##### PoseWithCovariance

```
class PoseWithCovariance:
    pose: Pose
    covariance: float

```

##### HeadPose

```
class HeadPose:
    pitch: float
    yaw: float

```

##### Vector3

```
class Vector3:
    x: float
    y: float
    z: float

```

##### Twist

```
class Twist:
    linear: Vector3
    angular: Vector3

```

##### TwistWithCovariance

```
class TwistWithCovariance:
    twist: Twist
    covariance: float

```

#### 4.3.2 控制参数类

##### ChassisPosition

```
class ChassisPosition:
    x: float    # X坐标 (米)
    y: float    # Y坐标 (米)
    yaw: float  # 偏航角 (弧度)

```

##### ChassisVelocity

```
class ChassisVelocity:
    vel_x: float    # X方向速度 (m/s)，正值前进
    vel_y: float    # Y方向速度 (m/s)
    vel_yaw: float  # 角速度 (rad/s)，正值：逆时针旋转

```

##### ChassisControlModeParam

```
class ChassisControlModeParam:
    mode: ChassisControlMode

```

##### JointPositions

```
class JointPositions:
    positions: list[float]  # 6个关节角度 (弧度)

```

##### Odometry

```
class Odometry:
    header: Header
    child_frame_id: str
    pose: PoseWithCovariance
    twist: TwistWithCovariance

```

##### GripperPosition

```
class GripperPosition:
    position: float  # 电机旋转角度，弧度

```

##### LiftPosition

```
class LiftPosition:
    position: float  # 正数上升，负数下降（米）

```

##### ManipulatorControlModeParam

```
class ManipulatorControlModeParam:
    mode: ManipulatorControlMode

```

#### 4.3.3 传感器数据类

##### CompressedImage

```
class CompressedImage:
    header: Header   # 消息头
    format: str      # 图像格式 ("jpeg", "png")
    data: list[int]  # 图像数据 (字节数组)

```

##### LaserScan

```
class LaserScan:
    header: Header
    angle_min: float         # 起始角度 (弧度)
    angle_max: float         # 终止角度 (弧度)
    angle_increment: float   # 角度增量 (弧度)
    range_min: float         # 最小距离 (米)
    range_max: float         # 最大距离 (米)
    ranges: list[float]      # 距离数据 (米)
    intensities: list[float] # 强度数据

```

##### Imu

```
class Imu:  # 注：原PDF第43页此处漏了冒号 :
    header: Header
    orientation: Quaternion                 # 姿态
    orientation_covariance: list[float]     # 姿态估计的协方差
    angular_velocity: Vector3               # 角速度 (rad/s)
    angular_velocity_covariance: list[float] # 角速度的协方差
    linear_acceleration: Vector3            # 线加速度 (m/s^2)
    linear_acceleration_covariance: list[float] # 线加速度的协方差

```

##### JointState

```
class JointState:
    header: Header
    name: list[str]       # 关节名称
    position: list[float] # 关节位置 (弧度)
    velocity: list[float] # 关节速度 (rad/s)
    effort: list[float]   # 关节力矩 (Nm)

```

##### Range

```
class Range:
    header: Header
    radiation_type: int    # 辐射类型 (例如: 0=超声波, 1=红外线)
    field_of_view: float   # 视场角 (弧度)
    min_range: float       # 最小测量距离 (米)
    max_range: float       # 最大测量距离 (米)
    range: float           # 当前测量距离 (米)
    variance: float        # 测量方差

```

##### PointCloud2

```
class PointCloud2:
    header: Header
    height: int               # 点云高度 (如果无序则为1)
    width: int                # 点云宽度 (点的总数)
    fields: list[PointField]  # 每个点的字段描述 (例如 x, y, z, rgb)
    is_bigendian: bool        # 数据是否为大端字节序
    point_step: int           # 单个点的字节长度
    row_step: int             # 一行数据的字节长度
    data: list[int]           # 原始点云数据 (字节数组)
    is_dense: bool            # 是否不包含无效点 (NaN/inf)

```

##### PointField

```
class PointField:
    # --- 数据类型常量 ---
    INT8    = 1
    UINT8   = 2
    INT16   = 3
    UINT16  = 4
    INT32   = 5
    UINT32  = 6
    FLOAT32 = 7
    FLOAT64 = 8

    # --- 字段定义 ---
    name: str     # 字段名称 (例如: "x", "y", "z", "rgb")
    offset: int   # 字段在单个点内的偏移量 (字节)
    datatype: int # 字段的数据类型 (使用上面的常量之一)
    count: int    # 字段包含的元素数量 (例如，对于'x'是1，对于'normal_x'也是1)

```

#### 4.3.4 系统状态类

##### PowerStatus

```
class PowerStatus:
    is_charging: bool  # 是否充电
    value: float       # 电量百分比 (0-100)

```

##### ExecutionResult

```
class ExecutionResult:
    is_success: bool       # 执行是否成功
    error_message: str     # 错误信息
    error_code: ErrorCode  # 错误代码

```

##### SensorStatus

```
class SensorStatus:
    class StateCode(enum.IntEnum):
        STATE_DISABLE = 0      # 禁用
        STATE_ENABLE = 1       # 启用
        STATE_STANDBY = 2      # 待机/低功耗模式
        STATE_CALIBRATING = 3  # 校准状态
        STATE_DEFAULT = 255    # 缺省，初始化前

    class ErrorCode(enum.IntEnum):
        ERROR_HEALTHY = 0              # 健康
        ERROR_OFFLINE = 1              # 离线
        ERROR_WARNING_TEMPERATURE = 2  # 警告温度
        ERROR_UNKNOWN = 254            # 未定义的错误
        ERROR_DEFAULT = 255            # 缺省状态，初始化前

```

##### JointMotorStatus

```
class JointMotorStatus:
    joint_motor_status: MotorStatus  # 注：4.2.2 节示例中作为可迭代列表遍历
    all_joints_healthy: bool

```

##### MotorStatus

```
class MotorStatus:
    state_code: int
    error_bit_code: int

```

##### RobotStaticInfo

```
class RobotStaticInfo:  # 注：原PDF第46页代码块内类名写为 class RobotstaticInfo:
    model_type: RobotModelType
    model: str
    robot_id: int
    device_sn: str
    device_name: str
    software_version: str
    hardware_version: str  # reserved
    device_ip: list[str]

```

##### RobotDynamicInfo

```
class RobotDynamicInfo:
    power_status: PowerStatus
    runtime_info: RobotRuntimeInfo

```

##### RobotRuntimeInfo

```
class RobotRuntimeInfo:
    cpu_load_percent: float
    gpu_load_percent: float
    memory_usage_mb: float
    core_temp_celsius: float  # 注：原PDF第47页此处漏写了类型注解 float

```

##### SaveMapParam

```
class SaveMapParam:
    map_name: str

```

#### 4.3.5 导航

##### NavigationModeParam

```
class NavigationModeParam:
    mode: NavigationMode

```

#### 4.3.6 数据采集配置

##### CollectionConfig

```
"""
Sensor Data Collection Configuration

Define all collectible sensor data streams and configuration options
"""

from dataclasses import dataclass, field
from typing import List, Optional

@dataclass
class CollectionConfig:
    """Sensor collection configuration"""

    # Joint states (slave arm joint states)
    slave_joint_names: Optional[List[str]] = None
    """Slave arm joint state name list, e.g.: ['left_arm_joint_states', 'right_arm_joint_states']
    If None or empty list, slave arm joint states are not collected
    Supported joint state names:
    - left_arm_joint_states: Left arm joint states
    - right_arm_joint_states: Right arm joint states
    - lift_joint_states: Lift joint states (quanta_x1)
    - waist_joint_states: Waist joint states (quanta_x2)
    - left_gripper_joint_states: Left gripper joint states
    - right_gripper_joint_states: Right gripper joint states
    - head_joint_states: Head joint states"""

    slave_action_names: Optional[List[str]] = None
    """Slave arm action name list, e.g.: ['left_arm_actions', 'right_arm_actions']
    If None, will be automatically generated from slave_joint_names (replace '_joint_states' with '_actions')
    If [], no action data will be collected"""

    # Image sensors (4 fixed types)
    enable_head_rgb_stream: bool = False
    """Enable head RGB video stream"""

    enable_head_depth_stream: bool = False
    """Enable head depth video stream"""

    enable_left_arm_rgb_stream: bool = False
    """Enable left arm RGB video stream"""

    enable_right_arm_rgb_stream: bool = False
    """Enable right arm RGB video stream"""

    # End pose
    enable_left_arm_end_pose: bool = False
    """Enable left arm end pose"""

    enable_right_arm_end_pose: bool = False
    """Enable right arm end pose"""

    enable_wrench_ext_world: bool = False
    """Enable wrist external force"""

    enable_wrench_ext_local: bool = False
    """Enable wrist local force"""

    enable_waist_end_pose: bool = False
    """Enable waist end pose"""

    enable_odometry: bool = False
    """Enable chassis odometry (odom)"""

    enable_pose: bool = False
    """Enable robot pose data (tracked_pose)"""

    enable_chassis_imu: bool = False
    """Enable chassis IMU data"""

    # Depth sensors
    enable_depth_points: bool = False
    """Enable chassis depth points"""

    enable_head_depth_video: bool = False
    """Enable head depth video stream"""

    # Laser scanner
    enable_laser_scan: bool = False
    """Enable laser scanner"""

    enable_left_gripper_position: bool = False
    """Enable left gripper position"""

    enable_right_gripper_position: bool = False
    """Enable right gripper position"""

    # Tactile sensors
    enable_left_gripper_tactile: bool = False
    """Enable left gripper tactile sensor"""

    enable_right_gripper_tactile: bool = False
    """Enable right gripper tactile sensor"""

    enable_left_hand_tactile: bool = False
    """Enable left hand tactile sensor"""

    enable_right_hand_tactile: bool = False
    """Enable right hand tactile sensor"""

    enable_tof_sensors: bool = False
    """Enable ToF sensors (2)"""

    enable_ultrasonic_sensors: bool = False
    """Enable ultrasonic sensors (4)"""

    enable_master_arm_data: bool = False
    """Enable master arm data, joint and gripper joint states"""

    def get_enabled_sensors(self) -> List[str]:
        """Get all enabled sensors list"""
        enabled = []
        for field_name, field_value in self.__dict__.items():
            if field_name.startswith('enable_') and field_value:
                sensor_name = field_name.replace('enable_', '')
                enabled.append(sensor_name)
        return enabled

    def get_camera_names(self) -> List[str]:
        """Get enabled camera names list"""
        cameras = []
        if self.enable_head_rgb_stream:
            cameras.append('head_rgb_stream')
        if self.enable_head_depth_stream:
            cameras.append('head_depth_stream')
        if self.enable_left_arm_rgb_stream:
            cameras.append('left_arm_rgb_stream')
        if self.enable_right_arm_rgb_stream:
            cameras.append('right_arm_rgb_stream')
        return cameras

```

### 4.4 枚举类型

#### 4.4.1 控制模式

##### ChassisControlMode

```
class ChassisControlMode:
    GLOBAL = 0    # 全局位置控制
    RELATIVE = 1  # 相对位置控制
    VELOCITY = 2  # 速度控制

```

##### ManipulatorControlMode

```
class ManipulatorControlMode:
    MANIPULATOR_JOINT_POSITIONS = 0  # 关节位置控制
    MANIPULATOR_END_POSE = 1         # 末端姿态控制

```

##### RobotWorkMode

```
class RobotWorkMode:
    IDLE = 0     # 空闲，暂不支持
    INFERE = 1   # 推理，暂不支持
    COLLECT = 2  # 采集，暂不支持
    SDK = 3      # SDK开发模式，目前只支持该模式

```

##### RobotModelType

```
class RobotModelType:
    CX001 = 0
    CX002 = 1
    EX001 = 2
    INVALID_MODEL = 255

```

#### 4.4.2 导航

##### NavigationMode

```
class NavigationMode:
    BUILT_IN_NAVIGATION = 0
    USER_CUSTOM_NAVIGATION = 1

```

## 5. 示例代码

### 5.1 Python接口使用示例

#### 5.1.1 获取机器人基本信息

```
from typing import Annotated
import typer
from x2robot import connect
from x2robot.sdk import RobotModeParam, RobotWorkMode

def main(
    server: Annotated[str, typer.Option(help="server address, e.g., localhost:50051")] = "localhost:50051",
):
    robot = connect(f"x2://{server}")

    result = robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
    print(result.is_success)

    result = robot.system.get_static_info()
    print(f"static_info: {result}")

    result = robot.system.get_dynamic_info()
    print(f"dynamic_info: {result.power_status.is_charging}, {result.power_status.value}, {result.runtime_info.cpu_load_percent}, {result.runtime_info.gpu_load_percent}, {result.runtime_info.memory_usage_mb}, {result.runtime_info.core_temp_celsius}")

if __name__ == "__main__":
    typer.run(main)

```

#### 5.1.2 底盘移动控制

```
from typing import Annotated
from x2robot.sdk import CoordinateSystemMode, CoordinateSystemModeParam
import typer
from x2robot import Robot, connect
from x2robot.sdk import ChassisControlMode, ChassisControlModeParam, ChassisPosition, ChassisVelocity
import time
from x2robot.sdk import SaveMapParam
from x2robot.sdk import NavigationMode, NavigationModeParam
import sys
import termios
import tty
import signal

def get_key():
    """Get single key input on Linux/Ubuntu platforms

    Note: In raw mode, Ctrl+C is read as a normal character (ASCII code 0x03)
    Special handling is required to support normal interrupt functionality
    """
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(sys.stdin.fileno())
        ch = sys.stdin.read(1)
        # Ctrl+C in raw mode is character '\x03'
        if ch == '\x03':  # Ctrl+C
            # Restore terminal settings
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            # Raise KeyboardInterrupt exception
            raise KeyboardInterrupt("User pressed Ctrl+C")
        elif ch:
            return ch.lower()
        else:
            return None
    finally:
        # Ensure terminal settings are restored (unless already restored due to Ctrl+C)
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        except:
            pass  # If already restored, ignore the error

def move_to_global_position(robot: Robot):
    # need to set control mode to global first
    current_position = robot.chassis.get_global_position()
    print(f"current global position: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")
    robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.GLOBAL))
    robot.chassis.move_to_global_position(ChassisPosition(x=1.2, y=-0.2, yaw=0.0))
    time.sleep(2.0)
    current_position = robot.chassis.get_global_position()
    print(f"current global position: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")

def move_to_relative_position(robot: Robot):
    # need to set control mode to relative first and set virtual zero point first
    current_position = robot.chassis.get_global_position()
    print(f"current global position: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")
    robot.chassis.set_virtual_zero_point(current_position)
    robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.RELATIVE))
    print(f"move to relative position 0.85 meters forward")
    robot.chassis.move_to_relative_position(ChassisPosition(x=0.85, y=0.0, yaw=0.0))
    time.sleep(2.0)
    current_position = robot.chassis.get_relative_position()
    print(f"current relative position: x={current_position.x}, y={current_position.y}, yaw={current_position.yaw}")

def move_by_velocity(robot: Robot):
    # need to set control mode to velocity first
    robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.VELOCITY))
    # velocity mode must send command in a rate of at least 10Hz
    # rotate yaw is negative, clockwise
    for i in range(300):
        cur_velocity = ChassisVelocity(vel_x=0.3, vel_y=0.0, vel_yaw=0)
        robot.chassis.set_velocity(cur_velocity)
        time.sleep(0.01)
    time.sleep(1.0)
    for i in range(800):
        cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=-0.4)
        robot.chassis.set_velocity(cur_velocity)
        time.sleep(0.01)
    time.sleep(1.0)
    print("rotate yaw to positive 0.4 rad/s")
    for i in range(800):
        cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.4)
        robot.chassis.set_velocity(cur_velocity)
        time.sleep(0.01)
    time.sleep(1.0)
    # stop, set all velocities to 0
    for i in range(100):
        cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.0)
        robot.chassis.set_velocity(cur_velocity)
        time.sleep(0.001)
    time.sleep(1.0)

def get_chassis_odometry(robot: Robot):
    current_odometry = robot.chassis.get_odometry()
    current_orientation = current_odometry.pose.pose.orientation
    print(current_orientation)
    current_velocity = current_odometry.twist.twist.linear
    print(current_velocity)
    current_angular_velocity = current_odometry.twist.twist.angular
    print(current_angular_velocity)
    current_position = current_odometry.pose.pose.position
    print(current_position)

def move_by_map(robot: Robot):
    result = robot.navigation.set_navigation_mode(NavigationModeParam(mode=NavigationMode.BUILT_IN_NAVIGATION))
    print(f"set built-in navigation mode success: {result.is_success}")

    coord_system_mode = CoordinateSystemModeParam(coordinate_system_mode=CoordinateSystemMode.MAP)
    result = robot.chassis.set_trajectory_coord_system_mode(coord_system_mode)
    print(f"set trajectory coord system mode success: {result.is_success}")

    result = robot.navigation.start_mapping()
    print(f"start mapping success: {result.is_success}")

    print(f"move around to build map...")
    # move around to build map
    move_by_velocity(robot)

    time.sleep(1.0)

    map_name = "test"
    result = robot.navigation.stop_mapping(SaveMapParam(map_name=map_name))
    print(f"stop mapping success: {result.is_success}")

    result = robot.navigation.start_localization(SaveMapParam(map_name=map_name))
    print(f"start localization success: {result.is_success}")

    time.sleep(2.0)

    move_to_relative_position(robot)

    get_chassis_odometry(robot)

def stop_chassis(robot: Robot):
    """Stop chassis movement"""
    # send velocity command to stop chassis
    for i in range(30):
        cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.0)
        robot.chassis.set_velocity(cur_velocity)
        time.sleep(0.01)

def move_by_keyboard(robot: Robot):
    """Control chassis velocity in real-time via keyboard

    Velocity mode requires continuous command sending (at least 10Hz),
    so continuous sending is used here.
    When arrow keys are pressed, velocity commands are continuously sent,
    and when released or other keys are pressed, movement stops.
    """
    # 设置速度控制模式
    robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.VELOCITY))

    # First ensure the robot is stopped
    print("Stopping chassis...")
    stop_chassis(robot)

    vel_x = 0.25
    vel_yaw = 0.3

    print("=" * 60)
    print("Keyboard Control Chassis Velocity")
    print("=" * 60)
    print("Direction Control:")
    print("  w - Forward")
    print("  s - Backward")
    print("  a - Turn left (counter-clockwise)")
    print("  d - Turn right (clockwise)")
    print("Speed Adjustment:")
    print("  i - Increase forward speed")
    print("  k - Decrease forward speed")
    print("  j - Increase rotation speed")
    print("  l - Decrease rotation speed")
    print("  space - Stop")
    print("  q - Quit")
    print("=" * 60)
    print(f"Current speed: vel_x={vel_x:.2f} m/s, vel_yaw={vel_yaw:.2f} rad/s")
    print("Waiting for key input...")

    current_vel_x = 0.0
    current_vel_y = 0.0
    current_vel_yaw = 0.0

    try:
        while True:
            key = get_key()
            if key is None:
                continue

            if key == 'w':
                # Forward: continuously send velocity commands
                print(f"Forward: vel_x={vel_x:.2f}")
                current_vel_x = vel_x
                current_vel_y = 0.0
                current_vel_yaw = 0.0
                # Continuously send commands until another key is pressed
                for _ in range(30):  # Send commands for 1 second
                    cur_velocity = ChassisVelocity(vel_x=current_vel_x, vel_y=current_vel_y, vel_yaw=current_vel_yaw)
                    robot.chassis.set_velocity(cur_velocity)
                    time.sleep(0.01)
                # Stop
                stop_chassis(robot)
                current_vel_x = 0.0

            elif key == 's':
                # Backward
                print(f"Backward: vel_x={-vel_x:.2f}")
                current_vel_x = -vel_x
                current_vel_y = 0.0
                current_vel_yaw = 0.0
                for _ in range(30):
                    cur_velocity = ChassisVelocity(vel_x=current_vel_x, vel_y=current_vel_y, vel_yaw=current_vel_yaw)
                    robot.chassis.set_velocity(cur_velocity)
                    time.sleep(0.01)
                stop_chassis(robot)
                current_vel_x = 0.0

            elif key == 'a':
                # Turn left (counter-clockwise, positive angular velocity)
                print(f"Turn left: vel_yaw={vel_yaw:.2f}")
                current_vel_x = 0.0
                current_vel_y = 0.0
                current_vel_yaw = vel_yaw
                for _ in range(30):
                    cur_velocity = ChassisVelocity(vel_x=current_vel_x, vel_y=current_vel_y, vel_yaw=current_vel_yaw)
                    robot.chassis.set_velocity(cur_velocity)
                    time.sleep(0.01)
                stop_chassis(robot)
                current_vel_yaw = 0.0

            elif key == 'd':
                # Turn right (clockwise, negative angular velocity)
                print(f"Turn right: vel_yaw={-vel_yaw:.2f}")
                current_vel_x = 0.0
                current_vel_y = 0.0
                current_vel_yaw = -vel_yaw
                for _ in range(30):
                    cur_velocity = ChassisVelocity(vel_x=current_vel_x, vel_y=current_vel_y, vel_yaw=current_vel_yaw)
                    robot.chassis.set_velocity(cur_velocity)
                    time.sleep(0.01)
                stop_chassis(robot)
                current_vel_yaw = 0.0

            elif key == 'i':
                vel_x += 0.05
                vel_x = max(0.0, min(vel_x, 1.0))  # Limit between 0-1
                print(f"Forward speed increased to: {vel_x:.2f} m/s")

            elif key == 'k':
                vel_x -= 0.05
                vel_x = max(0.0, min(vel_x, 1.0))
                print(f"Forward speed decreased to: {vel_x:.2f} m/s")

            elif key == 'j':
                vel_yaw += 0.05
                vel_yaw = max(0.0, min(vel_yaw, 2.0))  # Limit between 0-2
                print(f"Rotation speed increased to: {vel_yaw:.2f} rad/s")

            elif key == 'l':
                vel_yaw -= 0.05
                vel_yaw = max(0.0, min(vel_yaw, 2.0))
                print(f"Rotation speed decreased to: {vel_yaw:.2f} rad/s")

            elif key == ' ' or key == '\x20':  # Space key
                print("Stop")
                stop_chassis(robot)
                current_vel_x = 0.0
                current_vel_y = 0.0
                current_vel_yaw = 0.0

            elif key == 'q':
                print("Quit")
                stop_chassis(robot)
                break
            else:
                # ignore other invalid keys
                pass

    except KeyboardInterrupt:
        print("\nReceived interrupt signal, stopping chassis...")
        stop_chassis(robot)
    except Exception as e:
        print(f"Error occurred: {e}")
        import traceback
        traceback.print_exc()
        stop_chassis(robot)

def main(
    server: Annotated[str, typer.Option(help="server address, e.g., localhost:50051")] = "localhost:50051",
    control_mode: Annotated[str, typer.Option(help="control mode: map, keyboard")] = "keyboard",
):
    robot = connect(f"x2://{server}")

    # Note: In keyboard control mode, Ctrl+C is handled in get_key()
    # Set signal handler as backup (though it may not trigger in raw mode)
    def signal_handler(signum, frame):
        print("\nReceived interrupt signal, exiting...")
        exit(0)
    signal.signal(signal.SIGINT, signal_handler)

    if control_mode == "map":
        print("This example is going to move forward for 1m and then rotate the chassis for 8 seconds by 0.4 rad/s clockwise and counter-clockwise")
        print("Please make sure there is at least 2m distance between the robot and the obstacle!!!")
        print("Please make sure there is enough space around the robot to move!!!")
        if not input("continue? (y/n): ").lower() == "y":
            return
        move_by_map(robot)
    elif control_mode == "keyboard":
        print("Ready to start keyboard control, please ensure there is enough space!!!")
        if not input("continue? (y/n): ").lower() == "y":
            return
        move_by_keyboard(robot)
    else:
        print(f"unknown control mode: {control_mode}, please choose from map, or keyboard")
        return

if __name__ == "__main__":
    typer.run(main)

```

#### 5.1.3 机械臂控制

> **⚠️ 文档核对提示**：下方 `move_arm_joints_toppra` 示例代码第 54-56 行使用 `dt = 0.002`（500Hz），而第 7 章“开发注意事项”明确规定“调用控制接口的频率不要超过 200Hz”（`move_arm_endpose_toppra` 中为 `interval = 0.005` 即 200Hz）。实际开发建议控制发送频率不超过 200Hz。

```
import time
from typing import Annotated
import typer
from x2robot import Robot, connect
from x2robot.sdk import RobotModeParam, RobotWorkMode
from x2robot.sdk import ManipulatorControlModeParam, ManipulatorControlMode
from x2robot.geometry_msgs import Pose, Point, Quaternion
from x2robot.sdk import JointPositions

import numpy as np
import toppra as ta  # Requires toppra library
import toppra.constraint as constraint
import toppra.algorithm as algo
from scipy.spatial.transform import Rotation as R  # Requires scipy library
from scipy.spatial.transform import Slerp
from toppra.constraint import JointVelocityConstraint, JointAccelerationConstraint

def move_arm_joints_toppra(arm, target_positions: list, v_max=1.0, a_max=3):
    # 1. Define joint limits
    lower_limits = np.array([-2.792,  0.0, -3.14, -1.57, -1.4, -1.745])
    upper_limits = np.array([ 2.792, 3.44,   0.0,  1.57,  1.4,  1.745])

    # 2. Get current state
    current_state = arm.get_joint_states()
    q_start = np.array(current_state.position)
    q_end = np.array(target_positions)

    if np.any(q_end < lower_limits) or np.any(q_end > upper_limits):
        print("Error: Target position out of limits!")
        return
    # Clip current position (prevents sensor drift issues)
    q_start = np.clip(q_start, lower_limits, upper_limits)

    num_joints = len(q_start)

    # 3. Trajectory planning
    waypoints = np.stack([q_start, q_end])
    path = ta.SplineInterpolator([0, 1], waypoints)

    # 4. Build dynamic constraints (Velocity & Acceleration)
    pc_vel = JointVelocityConstraint([v_max] * num_joints)
    pc_acc = JointAccelerationConstraint([a_max] * num_joints)

    # 5. Solve
    # Note: If JointPositionConstraint is unavailable in the environment,
    # we rely on pc_vel and pc_acc for smoothness; position is guaranteed by the path.
    instance = algo.TOPPRA([pc_vel, pc_acc], path)
    traj = instance.compute_trajectory(0, 0)

    if traj is None:
        print("TOPP-RA planning failed.")
        return

    # 6. Execution (500Hz)
    duration = traj.duration
    dt = 0.002
    ts = np.arange(0, duration, dt)

    for t in ts:
        q_t = traj(t)
        # Extra safety: clip the command values
        q_t_safe = np.clip(q_t, lower_limits, upper_limits)

        joint_cmd = JointPositions()
        joint_cmd.positions = q_t_safe.tolist()
        arm.set_joint_positions(joint_cmd)
        time.sleep(dt)

    # Final forced alignment with target for precision
    final_cmd = JointPositions()
    final_cmd.positions = q_end.tolist()
    arm.set_joint_positions(final_cmd)
    print("Movement Finished.")

def move_by_joint_positions(robot: Robot, arm):
    # 1. Initialization and configuration
    robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
    # Set to joint position control mode
    robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS))

    # --- Task A: Joint Reset (All axes to zero) ---
    print("Starting joint reset...")
    zero_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    if (arm == "left"):
        move_arm_joints_toppra(robot.left_arm, zero_positions)
    elif (arm == "right"):
        move_arm_joints_toppra(robot.right_arm, zero_positions)
    else:
        print("Invalid arm")
        return

    time.sleep(1)

    # --- Task B: Move to specific joint angles ---
    # Convert angles to radians: deg * (pi/180)
    target_q = [-0.1486, 0.4707, -0.8101, 0.6350, 0.3164, 0.0]

    print(f"Moving to target joint angles: {target_q}")
    if (arm == "left"):
        move_arm_joints_toppra(robot.left_arm, target_q)
    elif (arm == "right"):
        move_arm_joints_toppra(robot.right_arm, target_q)
    else:
        print("Invalid arm")
        return

    time.sleep(2)
    print("Demo finished.")

# move by end pose
def move_arm_endpose_toppra(arm, target_pose, v_max=2.2, a_max=0.3):
    # 1. Get current real pose as the absolute starting point
    start_pose = arm.get_end_pose()

    p_start = np.array([start_pose.pose.position.x, start_pose.pose.position.y, start_pose.pose.position.z])
    p_end = np.array([target_pose.position.x, target_pose.position.y, target_pose.position.z])

    q_start = [start_pose.pose.orientation.x, start_pose.pose.orientation.y,
               start_pose.pose.orientation.z, start_pose.pose.orientation.w]
    q_end = [target_pose.orientation.x, target_pose.orientation.y,
             target_pose.orientation.z, target_pose.orientation.w]

    # 2. TOPP-RA Trajectory Planning
    dist = np.linalg.norm(p_end - p_start)
    path_len = dist if dist > 1e-6 else 1.0

    # Establish a 1D geometric path: moving from 0 to path_len
    path = ta.SplineInterpolator([0, 1], np.array([[0], [path_len]]))
    pc_vel = constraint.JointVelocityConstraint([v_max])
    pc_acc = constraint.JointAccelerationConstraint([a_max])

    instance = algo.TOPPRA([pc_vel, pc_acc], path)
    traj = instance.compute_trajectory(0, 0)

    if traj is None:
        print("TOPP-RA planning failed")
        return

    # 3. Prepare Orientation Interpolator (SLERP)
    # SLERP is based on the time axis [0, duration]
    key_rots = R.from_quat([q_start, q_end])
    slerp_func = Slerp([0, traj.duration], key_rots)

    # 4. Execute Movement
    duration = traj.duration
    interval = 0.005  # 200Hz
    ts = np.arange(0, duration, interval)

    print(f"Executing TOPP-RA smooth trajectory: Estimated duration {duration:.2f}s")

    for t in ts:
        # 1. Get the planned position s_t for the current time point (0 <= s_t <= path_len)
        s_t = traj(t)[0]

        # 2. Calculate nonlinear alpha ratio (this coefficient satisfies smooth accel/decel)
        # Even though the path is a straight line, the movement speed is now governed by TOPP-RA
        alpha = np.clip(s_t / path_len, 0, 1)

        pose = Pose()
        pose.position = Point()
        pose.orientation = Quaternion()

        # --- Position Interpolation: alpha now follows the velocity curve ---
        pose.position.x = p_start[0] + (p_end[0] - p_start[0]) * alpha
        pose.position.y = p_start[1] + (p_end[1] - p_start[1]) * alpha
        pose.position.z = p_start[2] + (p_end[2] - p_start[2]) * alpha

        # --- Orientation Interpolation (SLERP) ---
        curr_q = slerp_func(t).as_quat()
        pose.orientation.x = curr_q[0]
        pose.orientation.y = curr_q[1]
        pose.orientation.z = curr_q[2]
        pose.orientation.w = curr_q[3]

        # Send target command
        arm.set_end_pose(pose)
        time.sleep(interval)

    # 5. Print joint angles after movement finishes
    arm.set_end_pose(target_pose)  # Ensure precise alignment with the endpoint
    time.sleep(0.1)

    print("Movement Completed")

def move_by_end_pose(robot: Robot, arm):
    # 1. Initialization and configuration
    robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
    # Set to end pose control mode
    robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_END_POSE))

    # --- Task A: End Pose Reset (All axes to zero) ---
    print("Starting end pose reset...")
    zero_pose = Pose()
    zero_pose.position = Point(x=0.0, y=0.0, z=0.0)
    zero_pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    if (arm == "left"):
        move_arm_endpose_toppra(robot.left_arm, zero_pose)
    elif (arm == "right"):
        move_arm_endpose_toppra(robot.right_arm, zero_pose)
    else:
        print("Invalid arm")
        return
    time.sleep(2)

    # --- Task B: Move to specific end pose ---
    target = Pose()
    target.position = Point(x=0.0, y=0.0, z=0.2)
    target.orientation = Quaternion(x=-0.0076, y=0.0868, z=0.0868, w=0.9924)

    print("Executing TOPP-RA trajectory control...")
    if (arm == "left"):
        move_arm_endpose_toppra(robot.left_arm, target)
    elif (arm == "right"):
        move_arm_endpose_toppra(robot.right_arm, target)

def stream_arm_joint_states(robot: Robot, arm):
    print("Starting arm data streaming...")
    print("Press Ctrl+C to stop streaming")
    try:
        if arm == "left":
            for joint_state in robot.left_arm.get_joint_states_stream():
                print(f"joint_state: {joint_state}")
                time.sleep(0.1)
        elif arm == "right":
            for joint_state in robot.right_arm.get_joint_states_stream():
                print(f"joint_state: {joint_state}")
                time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nStopping streaming...")

def stream_arm_end_pose(robot: Robot, arm):
    print("Starting arm end pose streaming...")
    print("Press Ctrl+C to stop streaming")
    try:
        if arm == "left":
            for end_pose in robot.left_arm.get_end_pose_stream():
                print(f"end_pose: {end_pose}")
                time.sleep(0.1)
        elif arm == "right":
            for end_pose in robot.right_arm.get_end_pose_stream():
                print(f"end_pose: {end_pose}")
                time.sleep(0.1)
        else:
            print("Invalid arm. Valid options: left, right")
            return
    except KeyboardInterrupt:
        print("\nStopping streaming...")

def main(
    server: Annotated[str, typer.Option(help="server address")] = "localhost:50051",
    action: Annotated[str, typer.Option(help="action: move, stream")] = "move",
    mode: Annotated[str, typer.Option(help="mode: joint_pos, end_pose")] = "joint_pos",
    arm: Annotated[str, typer.Option(help="left or right arm")] = "left",
):
    print("this example is going to lift the arm to 0.2 meters up, please make sure the arm is not in the way")
    if not input("continue? (y/n): ").lower() == "y":
        return

    # Connect to the robot
    robot = connect(f"x2://{server}")

    if action == "move":
        if mode == "joint_pos":
            move_by_joint_positions(robot, arm)
        elif mode == "end_pose":
            move_by_end_pose(robot, arm)
        else:
            print("Invalid mode. Valid options: joint_pos, end_pose")
            return
    elif action == "stream":
        if mode == "joint_pos":
            stream_arm_joint_states(robot, arm)
        elif mode == "end_pose":
            stream_arm_end_pose(robot, arm)
        else:
            print("Invalid mode. Valid options: joint_pos, end_pose")
            return
    else:
        print("Invalid action. Valid options: move, stream")
        return

if __name__ == "__main__":
    typer.run(main)

```

#### 5.1.4 传感器数据处理

```
import math
from typing import Annotated
import typer
from x2robot import connect

def quaternion_to_euler(x, y, z, w):
    """
    Converts a quaternion to Euler angles (roll, pitch, yaw) in radians.
    """
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)  # Use 90 degrees if out of range
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw

def display_imu_data(imu_data):
    """
    Displays simplified IMU sensor data.
    """
    if not imu_data:
        print("Warning: Received empty IMU data message. Skipping.")
        return

    # Orientation (Euler Angles)
    if imu_data.orientation:
        q = imu_data.orientation
        roll, pitch, yaw = quaternion_to_euler(q.x, q.y, q.z, q.w)
        print(f"Orientation (Euler): Roll={math.degrees(roll):.2f}°, Pitch={math.degrees(pitch):.2f}°, Yaw={math.degrees(yaw):.2f}°")
    else:
        print("Orientation (Euler): Not available")

    # Angular Velocity
    if imu_data.angular_velocity:
        av = imu_data.angular_velocity
        print(f"Angular Velocity (rad/s): x={av.x:.3f}, y={av.y:.3f}, z={av.z:.3f}")
    else:
        print("Angular Velocity (rad/s): Not available")

    # Linear Acceleration
    if imu_data.linear_acceleration:
        la = imu_data.linear_acceleration
        print(f"Linear Acceleration (m/s²): x={la.x:.3f}, y={la.y:.3f}, z={la.z:.3f}")
    else:
        print("Linear Acceleration (m/s²): Not available")
    print("================================================")

def read_and_display_imu(robot, model):
    """
    Reads and displays data from the IMU sensor.
    """
    try:
        imu_data = robot.imu.get_chassis_imu()
        display_imu_data(imu_data)
        # todo: ex001 and ex002 have no sensor status publisher, topic /imu/sensor_status is not available
        if model != "ex001" and model != "cx002":
            status = robot.imu.get_imu_sensor_status()
            print(f"IMU Sensor Status: {status}")
    except Exception as e:
        print(f" Read failed: {e}")

def main(
    action: Annotated[
        str, typer.Option(help="Action to perform: single, stream")
    ] = "single",
    server: Annotated[
        str, typer.Option(help="Server address, e.g., localhost:50051")
    ] = "localhost:50051",
    model: Annotated[
        str, typer.Option(help="Model name, e.g., ex001")
    ] = "ex001",
):
    robot = connect(f"x2://{server}")

    print("Connected to robot, reading IMU sensor data...")
    print("=" * 80)

    try:
        if action == "stream":
            print("Starting IMU stream... Press Ctrl+C to stop.\n")
            for imu_data in robot.imu.get_chassis_imu_stream():
                display_imu_data(imu_data)
        elif action == "single":
            print("Performing a single read...")
            read_and_display_imu(robot, model)
            print("\n" + "=" * 80)
            print("Single read completed.")
        else:
            print(f"Unknown action: {action}")
            print("Valid actions: single, stream")

    except KeyboardInterrupt:
        print("\n\nStopped by user.")
    except Exception as e:
        print(f"\nAn error occurred: {type(e).__name__}: {e}")

if __name__ == "__main__":
    typer.run(main)

```

#### 5.1.5 数据采集示例

##### 5.1.5.1 采集数据

使用该示例采集的数据可以通过我们提供的转换脚本转成lerobot格式, 便于用户进行训练

```
"""
Data Collection Example

This script demonstrates how to use DataCollector to collect robot data
"""

import time
from typing import Annotated
from pathlib import Path
import typer
import signal
import sys

# Add current directory to Python path (to import data_collection module)
sys.path.insert(0, str(Path(__file__).parent))

from data_collection.data_collector import DataCollector
from data_collection.collection_config import CollectionConfig
from x2robot import connect

def signal_handler(sig, frame):
    """Handle Ctrl+C signal"""
    print("\n\nReceived interrupt signal, stopping...")
    # Note: DataCollector has already registered a signal handler to clean up temporary files
    # Just exit here, cleanup work is done by DataCollector's signal handler
    sys.exit(0)

def create_collection_config_for_quanta_x1() -> CollectionConfig:
    # Do not set SDK mode
    collection_config = CollectionConfig()

    collection_config.slave_joint_names = [
        'left_arm_joint_states',
        'right_arm_joint_states',
        'lift_joint_states',
        'left_gripper_joint_states',
        'right_gripper_joint_states',
        'head_joint_states'
    ]
    # action_names will be generated automatically from joint_names, or can be specified manually
    collection_config.enable_head_rgb_stream = True  # Collect head RGB video stream
    collection_config.enable_left_arm_rgb_stream = True  # Collect left arm RGB video stream
    collection_config.enable_right_arm_rgb_stream = True  # Collect right arm RGB video stream
    collection_config.enable_left_arm_end_pose = True  # Collect left arm end pose
    collection_config.enable_right_arm_end_pose = True  # Collect right arm end pose
    collection_config.enable_odometry = True  # Collect odometry data
    collection_config.enable_master_arm_data = True  # Collect master arm joint states and end pose
    collection_config.enable_wrench_ext_world = True  # Collect wrist external force
    collection_config.enable_wrench_ext_local = True  # Collect wrist local force

    return collection_config

def create_collection_config_for_quanta_x2() -> CollectionConfig:
    collection_config = CollectionConfig()
    collection_config.slave_joint_names = [
        'left_arm_joint_states',
        'right_arm_joint_states',
        'waist_joint_states',
        'head_joint_states'
    ]
    # action_names will be generated automatically from joint_names, or can be specified manually
    collection_config.enable_head_rgb_stream = True  # Collect head RGB video stream
    collection_config.enable_left_arm_rgb_stream = True  # Collect left arm RGB video stream
    collection_config.enable_right_arm_rgb_stream = True  # Collect right arm RGB video stream
    collection_config.enable_left_arm_end_pose = True  # Collect left arm end pose
    collection_config.enable_right_arm_end_pose = True  # Collect right arm end pose
    collection_config.enable_left_gripper_position = True  # Collect left gripper position
    collection_config.enable_right_gripper_position = True  # Collect right gripper position
    collection_config.enable_odometry = True  # Collect odometry data

    collection_config.enable_waist_end_pose = True  # Collect waist end pose

    # No master arm joint states and end pose
    # No wrist external and local force
    # Has tactile sensor data
    collection_config.enable_left_gripper_tactile = True  # Collect left finger tactile sensor data
    collection_config.enable_right_gripper_tactile = True  # Collect right finger tactile sensor data
    return collection_config

def create_collection_config_for_desktop() -> CollectionConfig:
    collection_config = CollectionConfig()
    # Collect slave arm joint states (Desktop model, only left and right arms)
    collection_config.slave_joint_names = [
        'left_arm_joint_states',
        'right_arm_joint_states',
        'left_gripper_joint_states',
        'right_gripper_joint_states'
    ]
    # action_names will be generated automatically from joint_names, or can be specified manually
    collection_config.enable_head_rgb_stream = True  # Collect head RGB video stream
    collection_config.enable_left_arm_rgb_stream = True  # Collect left arm RGB video stream
    collection_config.enable_right_arm_rgb_stream = True  # Collect right arm RGB video stream
    collection_config.enable_left_arm_end_pose = True  # Collect left arm end pose
    collection_config.enable_right_arm_end_pose = True  # Collect right arm end pose
    return collection_config

def main(
    server: Annotated[str, typer.Option(help="server address, e.g., localhost:50051")] = "localhost:50051",
):
    # Register signal handler
    signal.signal(signal.SIGINT, signal_handler)

    # Connect to robot
    print(f"Connecting to robot {server}...")
    robot = connect(f"x2://{server}")
    print("✓ Robot connected successfully")

    if robot.get_robot_model() == "quanta_x1":
        collection_config = create_collection_config_for_quanta_x1()
    elif robot.get_robot_model() == "quanta_x2":
        collection_config = create_collection_config_for_quanta_x2()
    elif robot.get_robot_model() == "desktop":
        collection_config = create_collection_config_for_desktop()
    else:
        raise ValueError(f"Invalid model: {robot.get_robot_model()}, valid models: quanta_x1, quanta_x2, Desktop")

    # Create data collector - optimize configuration to improve performance
    collector = DataCollector(
        robot=robot,
        output_dir="./collected_data",
        target_hz=30,                       # Target frequency (after downsampling)
        collection_config=collection_config,
        image_quality=95,                   # JPEG quality
        downsample_joint_states=True,       # Whether to downsample joint states, recommended to enable (eg: 500Hz -> target_hz=60Hz)
        use_video_storage=True
    )

    print("\n" + "="*60)
    print("Data collector is ready")
    print("="*60)
    print(f"Output directory: {collector.output_dir}")
    print(f"Target frequency: {collector.target_hz} Hz")
    print(f"Image storage: {'MP4 video' if collector.use_video_storage else 'JPG image'}")
    print("\nTips:")
    print("  - start_recording() will start all data collection threads automatically")
    print("  - stop_recording() will stop all threads automatically and save data")
    print("  - press Ctrl+C to interrupt the program at any time")
    print("="*60 + "\n")

    try:
        # Record multiple episodes
        episode_index = 0
        while True:
            # Show current episode number to record (based on number of existing episodes)
            current_episode_num = collector.episode_count
            print(f"\n{'='*60}")
            print(f"Ready to record Episode {current_episode_num}")
            print(f"{'='*60}")

            # Ask for task name
            task_name = input("Enter task name (e.g.: pick_trash, press Enter to use default name): ").strip()
            if not task_name:
                task_name = "pick_trash"

            print(f"\nTask name: {task_name}")
            print("Please prepare the robot, press Enter to start recording...")
            input()

            # Start recording (will start all data collection threads automatically)
            print("\n" + "="*60)
            print("Start recording...")
            print("="*60)
            collector.start_recording(task=task_name)

            print("\n✓ All data collection threads have been started")
            print("Recording in progress...")
            print("Tips: execute your task, press Enter to stop recording")
            print("      (or press Ctrl+C to interrupt current recording)\n")

            # Print statistics every second
            recording_interrupted = False
            while True:
                try:
                    # Non-blocking input detection
                    import select
                    if select.select([sys.stdin], [], [], 1)[0]:
                        input()  # Read input
                        break

                    # Print statistics
                    collector.print_stats()
                except KeyboardInterrupt:
                    print("\n\nReceived interrupt signal, stopping recording...")
                    recording_interrupted = True
                    break

            # Stop recording (will stop all data collection threads automatically)
            episode_info = None
            if collector.is_recording:
                episode_info = collector.stop_recording()

            if episode_info:
                episode_id = episode_info['episode_id']
                print(f"\n{'='*60}")
                print(f"✓ Episode {episode_id} recording completed!")
                print(f"{'='*60}")
                print(f"  - Episode ID: {episode_id}")
                print(f"  - Task name: {episode_info.get('task', task_name)}")
                print(f"  - Number of frames: {episode_info['num_frames']}")
                print(f"  - Duration: {episode_info['duration']:.2f}s")
                print(f"  - Save path: {episode_info['episode_dir']}")
            else:
                current_episode_num = collector.episode_count
                print(f"\n⚠️ Episode {current_episode_num} recording failed")

            if recording_interrupted:
                print("\nRecording interrupted")
                break

            # Ask whether to continue recording
            print("\n" + "-"*60)
            continue_recording = input("Continue recording next episode? (y/n, default n): ").strip().lower()
            if continue_recording != 'y':
                print("Stop recording")
                break

            episode_index += 1

    except KeyboardInterrupt:
        print("\n\nReceived interrupt signal, stopping...")
    except Exception as e:
        print(f"\nError: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Ensure stopping recording (if still recording)
        if collector.is_recording:
            print("\nStopping recording...")
            collector.stop_recording()

        print("\n" + "="*60)
        print("Data collection completed!")
        print("="*60)
        print(f"Total {collector.episode_count} episodes recorded")
        print(f"Data saved in: {collector.output_dir}")
        print(f"\nConvert to LeRobot format:")
        print(f"python3 tools/convert_to_lerobot.py \\")
        print(f"  --input-dir {collector.output_dir} \\")
        print(f"  --output-dir ./lerobot_data \\")
        print(f"  --repo-id my_robot/dataset \\")
        print(f"  --robot-type {robot.get_robot_model()} \\")
        print(f"  --use-videos")

if __name__ == "__main__":
    typer.run(main)

```

> **注意**：数据采集对网络带宽要求较高，请先按照第 3.2 节“局域网络配置指导”配置好有线网络后再进行数据采集

数采使用示例：

```
python3 examples/data_collection_example.py --server 192.168.10.1:50051

```

操作流程：

1. 提示输入任务名称：不输就是默认名称 `pick_trash`

2. 输入任务名称之后再次按 `Enter` 开始录制

3. 开始采集和录制一个 Episode，每秒更新一次统计

4. 再次按 `Enter` 键停止本 Episode 录制，提示 `Episode <N> recording completed!`（含 Episode ID、Task name、Number of frames、Duration、Save path）则表示当前 Episode 已经录制成功

5. 等待数据处理完成之后，可以选择继续录制下个 Episode（输入 `y`）或者停止录制（默认 `n`）

##### 5.1.5.2 数据回放

> **注意**：数据回放需要将主臂端切到空闲模式

成功切到空闲模式后，执行 `examples` 下面的 `data_replay_example.py` 脚本，可以指定要回放的 episode 和回放模式（关节位置控制还是末端位姿控制）

```
python3 examples/data_replay_example.py ./collected_data/episode_0003/ --server 192.168.10.1:50051 --mode end_pose

```

##### 5.1.5.3 转换数据到lerobot格式

我们提供了将通过 `DataCollector` 采集的数据转换成 lerobot 格式的脚本

使用该脚本之前需要先安装 lerobot 依赖：
https://github.com/huggingface/lerobot/releases/download/v0.4.2/lerobot-0.4.2-py3-none-any.whl

安装之前记得也要激活虚拟环境

```
pip install lerobot-0.4.2-py3-none-any.whl

```

安装需要一段时间，完成后使用 `convert_to_lerobot.py` 脚本进行转换

```
python3 convert_to_lerobot.py \
    --input-dir collected_data \
    --output-dir ./lerobot_data \
    --repo-id my_robot/dataset \
    --robot-type quanta_x1 \
    --use-videos

```

### 5.2 高级功能示例

#### 5.2.1 视频流处理

```
import typer
from typing_extensions import Annotated
from enum import Enum
import cv2
import numpy as np
from x2robot import connect
from x2robot.sensor_msgs import CompressedImage

def show_image(image: CompressedImage, source: str, is_stream: bool = False):
    """
    Decodes and displays a CompressedImage using OpenCV and prints metadata.
    """
    if not image or not image.data:
        print(f"Warning: Empty image received from {source}; skipping.")
        return

    try:
        image_bytes = bytes(image.data)
        is_depth = "depth" in image.format.lower()

        if is_depth:
            # Strip header before trying to decode.
            image_bytes = image_bytes[12:]

        np_arr = np.frombuffer(image_bytes, np.uint8)

        if is_depth:
            frame = cv2.imdecode(np_arr, cv2.IMREAD_UNCHANGED)
        else:
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        if frame is not None:
            display_frame = frame
            if is_depth:
                # Normalize the 16-bit depth image to an 8-bit grayscale image for visualization
                display_frame = cv2.normalize(frame, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
                # Apply a colormap for better visualization
                display_frame = cv2.applyColorMap(display_frame, cv2.COLORMAP_JET)

            cv2.imshow(source, display_frame)
            if is_stream:
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    raise KeyboardInterrupt("Stream stopped by user ('q' pressed).")
            else:
                print("-> Press any key in the image window or close it to continue.")
                while cv2.getWindowProperty(source, cv2.WND_PROP_VISIBLE) >= 1:
                    if cv2.waitKey(100) != -1:
                        break
        else:
            print(f"Could not decode image from {source}.")
    except Exception as e:
        print(f"OpenCV Error: {e}")

class HeadAction(str, Enum):
    rgb_image = "rgb-image"
    depth_image = "depth-image"
    rgb_stream = "rgb-stream"
    depth_stream = "depth-stream"

class ArmAction(str, Enum):
    raw_image = "raw-image"
    stream = "stream"

app = typer.Typer(help="A CLI to interact with the robot's cameras and display images.")

@app.command()
def head(
    action: Annotated[HeadAction, typer.Argument(help="The action to perform with the head camera.")],
    server: Annotated[str, typer.Option(help="Server address")] = "localhost:50051",
):
    robot = connect(f"x2://{server}")
    print(f"Connected to robot. Action: '{action.value}' on head camera.")

    try:
        if action == HeadAction.rgb_image:
            image = robot.head_camera.get_rgb_image()
            show_image(image, "Head RGB")
        elif action == HeadAction.depth_image:
            image = robot.head_camera.get_depth_image()
            show_image(image, "Head Depth")
        elif action == HeadAction.rgb_stream:
            print("Starting RGB video stream... Press 'q' or Ctrl+C to stop.")
            for image in robot.head_camera.get_rgb_video_stream():
                show_image(image, "Head RGB Stream", is_stream=True)
        elif action == HeadAction.depth_stream:
            print("Starting Depth video stream... Press 'q' or Ctrl+C to stop.")
            for image in robot.head_camera.get_depth_video_stream():
                show_image(image, "Head Depth Stream", is_stream=True)
    except KeyboardInterrupt:
        print("\n\n Stream stopped by user.")
    except Exception as e:
        print(f"\n An error occurred: {type(e).__name__}: {e}")
    finally:
        cv2.destroyAllWindows()

@app.command()
def left_arm(
    action: Annotated[ArmAction, typer.Argument(help="The action to perform.")],
    server: Annotated[str, typer.Option(help="Server address")] = "localhost:50051",
):
    robot = connect(f"x2://{server}")
    print(f"Connected to robot. Action: '{action.value}' on left arm camera.")

    try:
        if action == ArmAction.raw_image:
            image = robot.left_arm_camera.get_raw_image()
            show_image(image, "Left Arm")
        elif action == ArmAction.stream:
            print("Starting raw video stream... Press 'q' in the window or Ctrl+C to stop.")
            for image in robot.left_arm_camera.get_video_stream():
                show_image(image, "Left Arm Stream", is_stream=True)
    except KeyboardInterrupt:
        print("\n\n Stream stopped by user.")
    except Exception as e:
        print(f"\n An error occurred: {type(e).__name__}: {e}")
    finally:
        cv2.destroyAllWindows()

@app.command()
def right_arm(
    action: Annotated[ArmAction, typer.Argument(help="The action to perform.")],
    server: Annotated[str, typer.Option(help="Server address")] = "localhost:50051",
):
    robot = connect(f"x2://{server}")
    print(f"Connected to robot. Action: '{action.value}' on right arm camera.")

    try:
        if action == ArmAction.raw_image:
            image = robot.right_arm_camera.get_raw_image()
            show_image(image, "Right Arm")
        elif action == ArmAction.stream:
            print("Starting raw video stream... Press 'q' or Ctrl+C to stop.")
            for image in robot.right_arm_camera.get_video_stream():
                show_image(image, "Right Arm Stream", is_stream=True)
    except KeyboardInterrupt:
        print("\n\n Stream stopped by user.")
    except Exception as e:
        print(f"\n An error occurred: {type(e).__name__}: {e}")
    finally:
        cv2.destroyAllWindows()

if __name__ == "__main__":
    app()

```

#### 5.2.2 捡垃圾Sample

##### 概述

`samples/quanta_x1/` 目录提供 **Quanta_X1 机型** 的 X2Robot 模型服务示例客户端，用于演示 SDK 推理流程与交互方式。

> **注意**：该示例仅支持 **Quanta_X1 机型**

##### 环境要求

* 需在与 [sdk_robot](https://github.com/X-Square-Robot/sdk_robot#virtual-environment-setup) 的 **同一 Python 虚拟环境** 中完成安装

* 操作系统：Linux

* 网络：可访问模型服务

##### 场景部署说明

为确保示例运行效果，请以机器人基座中心为原点，参考以下文本描述摆放物体：

1. **垃圾桶位置**：放置在机器人正前方约 1.0 米处，保持开口朝上，位于工作区中心。

2. **垃圾位置**：散落在垃圾桶周围 30cm 半径范围内的地面，确保在机器人视野和机械臂可达范围内。

3. **环境要求**：测试区域光照充足，抓取路径上无其他遮挡物或障碍物。

##### 快速开始

1. **安装依赖**

```
source .venv/bin/activate
# 到执行的目录下：
cd open_sdk/samples/
pip install -r quanta_x1/requirements.txt

```

2. **启动 SDK 客户端**

使用提供的 Shell 脚本启动服务。脚本会自动加载配置并初始化推理与机器人连接。

```
bash quanta_x1/scripts/start_sdk_desktop.sh \
  "<MODEL_IP>" \
  "<MODEL_PORT>" \
  "<INSTRUCTION>" \
  "<CONTROL_MODE>" \
  "<INTERPOLATE>" \
  "<ROBOT_SDK_URL>"

```

运行示例：

```
bash quanta_x1/scripts/start_sdk_desktop.sh \
  "39.101.65.229" \
  30012 \
  "Pick up the trash." \
  "end_pose" \
  10 \
  "192.168.10.1:50051"

```

> **⚠️ 文档核对勘误说明**：原 PDF 第 82–83 页启动命令中使用的是 `quanta_x1/scripts/start_sdk_desktop.sh`，而下方“核心文件”表格中列出的启动脚本名为 `start_sdk_ex001.sh`；默认配置表中 `TERPOLATE_MULTIPLIER` 疑似 `INTERPOLATE_MULTIPLIER` 漏写前缀。实际运行请以仓库目录中的实际脚本名和变量名为准。

##### 默认配置

| 参数名 | 说明 | 默认值 | 
| ----- | ----- | ----- | 
| `MODEL_ADDRESS` | 模型服务 IP 地址 | `39.101.65.229` | 
| `MODEL_PORT` | 模型服务端口 | `30012` | 
| `INSTRUCTION` | 初始指令 | `Pick up the trash` | 
| `CONTROL_MODE` | 机器人控制模式 | `end_pose` | 
| `TERPOLATE_MULTIPLIER` | 动作插值倍率 | `20` | 
| `ROBOT_SDK_URL` | 机器人 SDK server地址 | `192.168.10.1:50051` | 

##### 核心文件

| 文件 | 说明 | 
| ----- | ----- | 
| `start_sdk_ex001.sh` | Shell 启动脚本 | 
| `ex001_sdk_client.py` | EX001 SDK 客户端 | 
| `inference_client.py` | 推理客户端 | 
| `robot_client_base.py` | 机器人客户端基类 | 
| `sdk_utils.py` | SDK 工具函数 | 

## 6. FAQ

### Q1：执行示例代码导包报错？

报错示例：

```
> python3 camera.py head rgb-stream --server 192.168.10.11:50051
Traceback (most recent call last):
  File "/home/ps/workspace/SDK_test/0204/camera.py", line 1, in <module>
    import typer
ModuleNotFoundError: No module named 'typer'

```

**A**：这种情况一般是没有 `source` 虚拟环境，用户请根据自己虚拟环境安装目录，执行以下命令：

```
source .venv/bin/activate

```

### Q2：运行回放脚本报错，运行推理脚本报错

**A**：

1. 在采的数据没问题的情况下，运行回放脚本报错，可能是当前模式为数采模式，切换成空闲模式才能回放

2. 推理脚本的运行也需要切换到空闲模式下，才能运行成功，否则报错如下：

```
grpc._channel._InactiveRpcError: <_InactiveRpcError of RPC that terminated with:
        status = StatusCode.UNKNOWN
        details = "Wrong control mode"
        debug_error_string = "UNKNOWN:Error received from peer {grpc_status:2, grpc_message:"Wrong control mode"}"
>
INFO:x2robot_client.robot_client_base:Executing safe stop...

```

运行脚本时，会把空闲模式切换成 SDK 模式。

### Q3：建图失败，机器人无法根据目标点定位导航

**A**：执行定位导航时，机器人不移动，并报错 `"map save failed"`：

```
grpc._channel._InactiveRpcError: <_InactiveRpcError of RPC that terminated with:
        status = StatusCode.UNKNOWN
        details = "Server sent unknown code None and details \"error: map save failed\""
        debug_error_string = "None"
>
INFO:x2robot_client.robot_client_base:Executing safe stop...

```

机器人为了保证定位导航的准确性，要求建图过程中移动距离**必须达到 3.5 m 或旋转角度达到 210 度**才会认为地图有效！建议执行开始建图后，在空旷场地下前后充分移动，再结束建图，参考示例代码 `chassis_control.py` *(注：原 PDF 拼写为 `chasisc_control.py`)*。

```
# 将control-mode切换成map，会执行先建图再用相对定位的方式导航到目标点
python3 chassis_control.py --server 192.168.10.11:50051 --control-mode map

```

### Q4：运行中过程中机器人双臂完全掉电

**A**：目前的机制是，整机电量**低于 7%** 时，手臂会优先**掉电**，**手臂关节电机全部自动松闸**，建议控制的程序中添加实时监控电量，获取当前电量的接口用法参考示例代码 `system.py`：

```
result = robot.system.get_dynamic_info()
print(f"dynamic_info:{result.power_status.value}")

```

### Q5：运行报错 `Connection reset by peer`？

若使用 SDK 时出现如下连接异常：

```
grpc._channel._InactiveRpcError: <_InactiveRpcError of RPC that terminated with:
        status = StatusCode.UNAVAILABLE
        details = "recvmsg:Connection reset by peer"
        debug_error_string = "UNKNOWN:Error received from peer {grpc_message:"recvmsg:Connection reset by peer", grpc_status:14}"
>
INFO:x2robot_client.robot_client_base:Executing safe stop...

```

**A**：请排查本机代理设置，确认代理是关闭的。排查网络代理请参照第 3.5 节。

部分企业终端安全软件（如 `qzhddr` 等）会将所有外网连接强制走代理。在高频、大流量的数据传输场景下，这类代理性能不足，容易导致连接超时或中断。在测试或使用 SDK 时暂时关闭代理，以排除网络环境对连接稳定性的影响。

## 7. 开发注意事项

* **版本兼容**：请使用匹配的固件和SDK版本

* **环境限制**：请在满足要求的软件环境下运行SDK

* **频率限制**：调用控制接口的频率不要超过200HZ

* **规格限制**：调用控制接口的参数不得超过各关节的位置限制规格

* **异常处理**：请正确处理接口异常，调用接口出现问题时请参考FAQ或者联系技术支持解决

© 2026 自变量公司 量子1号 SDK 开发指南
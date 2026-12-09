# EX001 宿主机 SDK executor 接入计划

**目标**　在宿主机 Conda `robot` 中，通过 X2Robot SDK 控制选中的机械臂和夹爪，将 `grasp_box_bringup` 输出的四段 TCP 路点执行到取盒退出。应用运行时直接连接厂商 SDK Server，运行命令不需要 Docker、colcon、ROS overlay 或 MoveIt 客户端。机器人侧沿用已经部署的 SDK Server 和底层驱动。

**接入方式**　在 `grasp_box_executor` 增加 SDK 控制实现，保留原有 ROS 键盘入口。由 bringup 的薄适配器实现 `ArmExecutorBase`，继续使用 `execute_pick_sequence` 编排动作。首版覆盖左右选臂、单臂 TCP 运动和夹爪，沿用现有流水线的固定升降高度。整条在线流水线还需要可用的双目来源和现有 Ada5000 服务。

## 已核查

| 项目 | 2026-12-08 在本机核查的结果 |
| --- | --- |
| 旧执行器 | 包初始化直接导入 ROS 节点、消息和服务。两个后端分别通过 ROS 笛卡尔控制器和 MoveIt 执行。 |
| bringup | 已有 `prepare / set_gripper / move_tcp / shutdown` 和执行器注入。当前 CLI 未注入执行器时会回退到 dry-run。 |
| SDK | 隔离 ROS 的 Python 路径后，`robot` 环境可导入 `x2robot==1.0.9`。本地 gRPC 服务报告 EX001。左右臂各读到六个关节、各自 neutral 系的末端位姿，以及左右夹爪位置。探测时操纵器处于关节模式，两臂电机状态查询在 5 s 内均超时。 |
| 坐标链 | 用 SDK 订阅动态和静态 TF，读到了从 `base_link` 到两侧 `*_arm_link6` 以及头部 RGB 光学系的链路。此次采样树里没有 `*_arm_neutral`。本机夹爪标定文件可读，法兰到 TCP 的平移为 (0.215, 0, −0.01) m。 |
| 在线视觉与环境 | 头部 RGB RPC 有图像数据。左右眼 RPC 均返回 `UNIMPLEMENTED`。当前在线相机 TF 使用 `rclpy/tf2_ros`，双目 `auto` 在设备读取失败后可能走 `docker exec`。宿主机有 `/dev/HeadStereoRGB` 设备节点，独立出帧待测。干净的 `robot` 环境缺少运行依赖 `requests`、`lz4` 和测试依赖 `pytest`。 |

## 实施顺序

- [ ] **1. 打通宿主机入口。** 在 `grasp_box_executor/grasp_box_executor/__init__.py` 延迟加载旧 ROS 导出，检查 `setup.py` 的 Conda 安装方式、配置文件查找和旧键盘入口。从仓库根目录启动时显式验证双层同名包的解析。补齐 bringup 的 HTTP 和压缩依赖，验收 `python -m grasp_box_bringup.run_grasp --help` 及 SDK 后端导入在干净的 `robot` 环境成功，且不导入 ROS 模块。
- [ ] **2. 实现 SDK 会话与只读坐标查询。** 在执行包新增 `sdk_controller.py`、`sdk_tf.py`。订阅 `robot.tf.subscribe_tf_static` 和 `subscribe_tf`，缓存带时间戳的变换，供相机查询和手臂复用。校验变换方向、动态数据时效及采样时间差。用同一时刻的 TF 法兰位姿、SDK neutral 法兰反馈及原厂 TCP 标定，复用 `tcp_kinematics.py` 将 base 下的指尖目标换算到命令系。左右臂分别验证“当前 TCP 作为目标，换算后等于当前末端读数”，并验证旋转后工具偏置的方向。首轮实机微动再验证写入端的坐标约定。
- [ ] **3. 实现运动和夹爪闭环。** 在首次操作员确认后进入 SDK 工作模式，设置并读回末端控制模式。区分整机工作模式、操纵器模式及本次会话对它们的所有权。对指尖路径限速、插值，逐点通过选中臂的 `set_end_pose` 发送。复用软围栏、首帧及单步跳变限制，验证从当前姿态到预抓点的进场路径。SDK 笛卡尔流不提供旧 MoveIt 的货架避碰保证，首版使用经过验证的进场区域。每段均检查 RPC 业务结果、实际跟踪和到位误差。用 `set_position/get_position` 控夹爪，按本机标定限幅，验证末端模式下的开合及夹到盒子后的反馈判据。若需切换模式，验证切换期间保持当前臂姿。查清电机状态超时与 SDK 可用健康反馈；反馈失效、命令被拒或超时时停止后续动作，带阶段名报错。收尾按实际持有的控制权释放资源，抓住物体后保留夹持。
- [ ] **4. 接入现有抓取流程。** 在 `grasp_box_bringup/executor_adapter.py` 增加 `SdkArmExecutor`，在 `run_grasp.py` 和 `config/grasp_pipeline.yaml` 加后端选择。建议保留默认 dry-run，通过 `--executor sdk` 显式选真机。保留 `--dry-run` 和现有测试注入。输入无目标、取消、离线回放、SDK 失败与真实执行成功应能区分。离线记录或示例外参用于回放时，仅走模拟执行。真机沿用一次确认及“开爪 → 预抓 → 接近 → 合爪 → 微抬 → 退出”，失败后只收尾，不继续下一阶段。
- [ ] **5. 验收在线链路的 Docker 依赖。** 让在线相机外参通过同一 SDK TF 查询获取，按采图时间选择变换。双目优先验证现有 `v4l2` 后端在厂商服务正常运行时能否独立取得正确尺寸和左右顺序的帧；使用明确的设备源，禁用容器回退。如果设备被独占，则在线取盒还需要可由宿主机读取的双目流，或支持双目 RPC 的厂商服务版本。保留现有 Ada5000 分割、视差、几何和可视化流程。
- [ ] **6. 分层验收。** 先在 `robot` 运行原有几何、执行序列和 TCP 换算测试，新增假 SDK 覆盖左右臂路由、时序、夹持反馈、TF 过期、RPC 拒绝、取消和超时。再通过已录图像回放四段流程。在线阶段先验收采图和只读 TF，随后现场确认并以低速分别检查零增量、小位移、空载开合及整段空走，最后用真实盒子验证抓取退出。记录请求编号、所选臂、各段目标和实测 TCP、夹爪读数与结果。验收宿主机进程全程无 Docker 调用。

本次仅做代码、依赖和真机只读 RPC 检查。模式切换、运动方向、夹持、直接双目出帧和完整在线抓取均留到实施验收。

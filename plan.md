# `grasp_box` 端云协同抓取系统架构规划（x2robot 工控机 + Ada5000 双服务推理机）

> **定位**：基于已有标定 [head_camera_calibration.yaml](config/head_camera_calibration.yaml) 与货架几何 [coffee_shelf_layout.yaml](config/coffee_shelf_layout.yaml)，实现职责清晰、零耦合的端云协同抓取架构：
> - **x2robot 工控机（宿主机纯 Python，不走 Docker / 不做 `colcon` 编包）**：统一通过 **X2Robot SDK** 采集单目 RGB 与独立双目图像，仅以**只读**方式通过宿主机 ROS 2 查 TF 树（`base_link ← camera_head_front_color_optical_frame`）；负责双目鱼眼极线校正、通道透视变换（现阶段支持手动点 4 角+宽高比开关，后续无缝切换 AprilTag）、本地唯一标定 3D 对齐、正面点云 RANSAC+SVD 平面拟合、6DoF 抓姿与 4 段路点生成、2D+3D 交互验收可视化（机械臂执行器现阶段留抽象接口占位，后续迁移至 SDK）。
> - **Ada5000 推理机（同仓库、双独立 FastAPI 服务进程，零 ROS / 零标定 / 零 3D 点云）**：将「2D 选盒与分割」和「双目视差估计」按端口彻底解耦，互不阻塞重启、方便无头常驻与按需并发。

---

## 一、端到端数据流（双服务解耦调用）

```text
[x2robot 工控机（宿主机纯 Python）]
   │  1. SDK 同步采图：单目原视角 orig_rgb (1280×720) + 独立双目 (2×1280×960)
   │  2. 鱼眼极线校正 (cv2.fisheye.initUndistortRectifyMap + remap) → (left_rect, right_rect)
   │  3. 只读系统 ROS 2 TF 树 → T_base_cam (base_link ← camera_head_front_color_optical_frame)
   │  4. 通道透视变换：
   │     - manual_lane_corners=true：弹窗顺时针点 4 角 + 输入宽/高比(默认读货架yaml) → 固定长边(640px)生成 lane_warp_rgb 与 H(orig→warp)
   │     - manual_lane_corners=false：AprilTag 定位货架 + 货架 yaml 投影通道四角 → 生成 lane_warp_rgb 与 H
   │
   ├─► [请求 1] POST http://<Ada5000>:8000/api/v1/target_mask
   │    发送：lane_warp_rgb + orig_rgb + meta(homography_H, request_id, ...)
   │                                              └─► [Ada5000 服务一：mask_app :8000]
   │                                                   1. Ultralytics YOLO（或 yolo.enabled=false 时弹窗人工拉框）→ 3×3 可配比例槽位映射
   │                                                   2. box_selector 按优先级选单盒（默认 7→8→9→4→5→6→1→2→3）
   │                                                   3. 若空料道：直接返回 has_target=False（跳过 H⁻¹ 与 SAM2）
   │                                                   4. 若有目标：经 H⁻¹ 还原单框 → orig_rgb 外接框 bbox_orig + 四边形中心点
   │                                                   5. Ultralytics SAM2（bbox_orig + 中心正样本点）→ target_mask_orig
   │   ◄── 返回：slots(9格) + has_target + target_slot_id + target_quad/bbox/center_orig + target_mask_orig(PNG Base64) ──┘
   │
   ├─► 若 has_target=True，继续 [请求 2] POST http://<Ada5000>:8001/api/v1/disparity（同 request_id；全自动模式可改为与请求1并发）
   │    发送：left_rect + right_rect + meta(request_id, ...)
   │                                              └─► [Ada5000 服务二：stereo_app :8001（无头常驻）]
   │                                                   FoundationStereo（原分辨率 1280×960 + FP16）→ 左目视差图 disparity
   │   ◄── 返回：disparity (float16 + LZ4 Base64) + disparity_shape ──┘
   │
   ├─► [工控机本地 3D 几何（纯 NumPy + SciPy）]
   │    1. disparity + Q 矩阵 → rectified_left 3D 点云 → 左乘 rgb_from_rectified_left 转单目 RGB 系
   │    2. cv2.projectPoints(含8参畸变) 投影至单目像素系 → 轻腐蚀 target_mask_orig 筛出目标正面 3D 点云
   │    3. 去噪 → 向量化 RANSAC + 内点 SVD 精修拟合平面法线（强制指向盒内）
   │    4. mask 质心周围比例小方块（默认 20%）内点投影到拟合平面取中位数 → 正面中点 center_cam
   │
   ├─► [6DoF 合成与验收]
   │    1. 经 T_base_cam 转 base_link → 构 6DoF（TCP +X 沿法线入盒，TCP +Z 对齐 [0,0,1]）
   │    2. 叠加 z_offset_m（沿 base_link +Z）与 normal_push_offset_m（沿法线入盒）→ 生成 4 段安全路点
   │    3. OpenCV 2D 重投影叠加图 + 3D 交互弹窗（Matplotlib/Open3D）验收 + 落盘 debug_dumps/
   │
   └─► 终端确认后调用执行器抽象接口（现阶段 DryRunExecutor 占位，后续接入 SDK 机械臂执行）
```

### 关键设计要点
1. **单目 RGB + 独立双目对齐全在工控机（标定仅维护一份）**：
   - 硬件固定为**单目 RGB**（1280×720）+ **独立鱼眼双目**（左右各 1280×960，`equidistant`），标定真源唯一存放在 `config/head_camera_calibration.yaml`。
   - 鱼眼极线校正必须使用 `cv2.fisheye.initUndistortRectifyMap`，3D 对齐直接使用预计算的 `rectification.Q` 与 `extrinsics.rgb_from_rectified_left`。
2. **双服务端口解耦优势**：
   - `:8001`（`stereo_app`）纯无头后台常驻，加载 FoundationStereo 后长期无需重启；
   - `:8000`（`mask_app`）独立进程，修改 `yolo.enabled`、切换人工拉框弹窗或更新 YOLO 权重时秒级重启；
   - 默认串行调用（空料道直接跳过 `:8001` 省算力），全自动 YOLO 阶段可通过配置一键切换并发调用 `:8000` 与 `:8001`。
3. **SAM2 提示策略与槽位比例**：
   - 3×3 槽位映射按 `server.yaml` 配置比例划分，默认宽 `[0.35, 0.30, 0.35]`（左→右）、高 `[0.40, 0.30, 0.30]`（上→下，顶 7/8/9、中 4/5/6、底 1/2/3）。
   - `H⁻¹` 将选中框还原为原图斜四边形，取其外接矩形 `bbox_orig` 并附带四边形中心正样本点 `(cx, cy)` 喂给 Ultralytics SAM2，防止蹭到相邻咖啡盒。

---

## 二、x2robot 工控机项目框架（`/home/xr/seu_ws/src/grasp_box/`）

宿主机纯 Python 模块化组织（零 Docker、零 `colcon` 编包），已有 `grasp_box_executor/` 保持原样不动：

```text
/home/xr/seu_ws/src/grasp_box/
├── config/
│   ├── coffee_shelf_layout.yaml       # [已有] 货架 4×8 通道与 AprilTag 尺寸真源
│   ├── head_camera_calibration.yaml   # [已有] 1280×960 鱼眼双目极线校正 + Q + rgb_from_rectified_left 真源
│   └── grasp_pipeline.yaml            # [新增] 双服务地址/超时、SDK采图、手动4角开关、3D拟合与6DoF偏置配置
│
├── grasp_box_vision/                  # 【模块1：采图、鱼眼极线校正、通道透视变换】
│   ├── __init__.py
│   ├── camera_capture.py              # SDK 同步采集单目 RGB 与双目图（预留回退后端）+ 鱼眼极线校正
│   ├── shelf_locator.py               # 只读宿主机 ROS 2 TF 查 T_base_cam；预留 AprilTag 定位与通道投影
│   └── lane_warper.py                 # 手动弹窗点 4 角 + 输入宽/高比 → 固定长边(640px)生成 lane_warp_rgb 与 H(orig→warp)
│
├── grasp_box_remote/                  # 【模块2：Ada5000 双服务 FastAPI 客户端】
│   ├── __init__.py
│   ├── client.py                      # 对接 :8000 (target_mask / debug) 与 :8001 (disparity)，支持串行/并发调度
│   └── codec.py                       # 图像无损 PNG 编码 + Base64 PNG mask 解码 + float16 LZ4 视差解压校验
│
├── grasp_box_geometry/                # 【模块3：本地 3D 对齐、平面拟合、6DoF 与可视化】
│   ├── __init__.py
│   ├── rgbd_align.py                  # disparity+Q → rectified_left 点云 → 转单目 RGB 投影 → 腐蚀 mask 筛正面点云
│   ├── plane_fitting.py               # 纯 NumPy+SciPy：去噪 → 向量化 RANSAC + 内点 SVD 精修 → 20% 中心小方块求正面中点
│   ├── pose_builder.py                # T_base_cam 转 base_link → 构 6DoF(TCP +X入盒/+Z朝上) → 叠加偏置 → 4段路点与自动选臂
│   └── visualizer.py                  # OpenCV 2D 重投影叠加图弹窗+落盘 + 交互式 3D 点云/平面/法线/抓姿窗口
│
├── grasp_box_executor/                # [已有，保持原样不动；机械臂执行器后续迁移至 SDK]
│
├── grasp_box_bringup/                 # 【模块4：端到端总控编排与 CLI 入口】
│   ├── __init__.py
│   ├── executor_adapter.py            # 抽象执行器接口 ArmExecutorBase + DryRunExecutor 占位（4段流程与执行前确认）
│   └── run_grasp.py                   # 主程序 CLI（支持在线联调、--dry-run、--offline-dir 离线自测）
│
└── tests/                             # 单元测试（鱼眼校正、透视闭环、编解码、合成 3D 几何精度验收）
```

---

## 三、Ada5000 推理机项目框架（同仓库、双独立 FastAPI 进程）

纯 Python + FastAPI，零 ROS、零相机标定、零 3D 点云，通过双端口彻底解耦两个模型服务：

```text
grasp_inference_server/
├── configs/
│   └── server.yaml                     # 双服务配置(mask_server :8000 / stereo_server :8001) + yolo/grid/selector/sam2/stereo 参数
├── app/                                # 【双独立 Web 服务进程】
│   ├── __init__.py
│   ├── mask_app.py                     # 服务一 (:8000)：仅加载 YoloSlotDetector + SAM2Segmenter（严禁导入 FoundationStereo）
│   ├── stereo_app.py                   # 服务二 (:8001)：仅加载 StereoDepthEstimator（纯无头常驻，零 GUI/YOLO/SAM2 依赖）
│   └── schemas.py                      # 两个服务的请求/响应 Pydantic 数据模型
├── pipelines/                          # 【推理编排层】
│   ├── __init__.py
│   ├── box_selector.py                 # 按优先级选盒（默认 7→8→9→4→5→6→1→2→3）+ H⁻¹ 将单框还原为原图四边形/外接框/中心点
│   └── mask_pipeline.py                # 服务一流水线：YOLO/人工拉框 → 选单盒 → H⁻¹ 还原 → SAM2 单框+中心点分割 + 调试落盘
├── models/                             # 【纯模型推理层】
│   ├── __init__.py
│   ├── yolo_detector.py                # Ultralytics YOLO 推理 + 按比例 3×3 槽位映射 + yolo.enabled=false 弹窗人工拉框模式
│   ├── sam2_segmenter.py               # Ultralytics 内置 SAM2 单框+中心点分割（输出 uint8 0/255 mask）
│   └── stereo_depth.py                 # FoundationStereo 封装（原分辨率 + FP16，返回 float16 视差图）
├── third_party/
│   └── FoundationStereo/               # FoundationStereo 官方源码固定位置
├── weights/
│   ├── foundation_stereo/              # FoundationStereo 权重目录
│   ├── yolo/                           # YOLO 权重目录
│   └── sam2/                           # SAM2 权重目录（如 sam2.1_b.pt）
├── scripts/
│   ├── smoke_test_foundation_stereo.py # FoundationStereo 独立冒烟脚本
│   └── test_server_api.py              # 双服务健康检查、单接口验证与 --mode full 串联演示脚本
├── debug_dumps/                        # 按 request_id 留存 01_lane_slots.png / 02_orig_prompt_mask.png / 03_disparity_vis.png
└── README.md                           # 双服务启动命令、接口文档、解码示例与 yolo.enabled 切换说明
```

---

## 四、两端 FastAPI 双服务接口契约

### 服务一：2D 选盒与分割服务（`mask_app`，默认 `:8000`）

| 接口 | 工控机传入 | Ada5000 返回 |
| :--- | :--- | :--- |
| `GET /health` | 无 | `service: "box_mask"`, GPU 信息, `yolo_mode` (`"ultralytics"` / `"manual_gui"`), `yolo_ready`, `sam2_ready` |
| `POST /api/v1/target_mask` | `multipart/form-data`: `lane_warp_rgb` + `orig_rgb`（无损 PNG）+ `meta` JSON（`homography_H` `orig→warp`、可选 `target_slot_id` / `priority_order` / `request_id` / `save_debug`） | `ok`, `request_id`, `has_target`, `yolo_mode`, `slots`(9格), `target_slot_id`, `target_bbox_warp`, `target_quad_orig`, `target_bbox_orig`, `target_center_orig`, `target_mask_orig_png_b64`, `mask_shape`, `timing_ms`（空料道返回 `has_target=False`；强制指定未占用槽位返回 HTTP 422） |
| `POST /api/v1/debug/yolo` | `lane_warp_rgb` (+ 可选 `meta`) | `slots`(9格) + 默认选出的 `target_slot_id` |
| `POST /api/v1/debug/sam2` | `orig_rgb` + `meta`（`bbox_orig` + 可选 `center_point`） | `target_mask_orig_png_b64`, `mask_shape`, `timing_ms` |

### 服务二：双目视差算子服务（`stereo_app`，默认 `:8001`）

| 接口 | 工控机传入 | Ada5000 返回 |
| :--- | :--- | :--- |
| `GET /health` | 无 | `service: "stereo_disparity"`, GPU 信息, `stereo_ready`, `ckpt_path`, `valid_iters`, `fp16` |
| `POST /api/v1/disparity` | `multipart/form-data`: 极线校正 `left_rect` + `right_rect`（无损 PNG）+ 可选 `meta` JSON（`request_id`, `save_debug`） | `ok`, `request_id`, `disparity_lz4_b64`, `disparity_shape`, `disparity_dtype: "float16"`, `timing_ms` |

> **工程落地要点**：
> 1. **双目图无损传输**：千兆局域网下全部采用无损 PNG 传图，避免 JPEG 伪影破坏 FoundationStereo 视差精度；
> 2. **超时配置**：工控机调 `:8000` 默认配长超时（如 `180s`），兼容人工拉框弹窗交互；调 `:8001` 配 `60s`；
> 3. **同一 `request_id` 贯穿双端**：工控机生成一次 `request_id` 同时发给 `:8000` 与 `:8001`，两端 `debug_dumps/<request_id>/` 自动汇总到同一目录，排错极其方便。

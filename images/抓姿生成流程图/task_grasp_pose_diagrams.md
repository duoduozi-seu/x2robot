# 货架抓姿生成流程图

五张 PNG 使用内置 ImageGen 生成。图中相机视图、掩膜、点云和抓姿均用于说明数据流，部分参考画面来自不同采集场次。

RGB 分支按自动检测路径绘制。料道正视图用于 YOLO 选盒，将框经 H⁻¹ 还原到单目原图后调用 SAM2。鱼眼双目经极线校正、视差估计和 Q 重投影得到点云，使用校正左目到 RGB 的外参变换并投影至单目原图。掩膜筛出目标点，RANSAC 与 SVD 拟合盒面，中心区域的内点估计正面中心。转到 base_link 后，TCP +X 指向盒内，结合基座竖直参考构造其余坐标轴。抓点叠加竖直和沿法线的偏置，生成预抓、抓取、微抬、退出四个路点。

运行入口见 grasp_box_bringup/run_grasp.py，几何步骤见 grasp_box_geometry/{rgbd_align,plane_fitting,pose_builder}.py。两路箭头表示数据依赖；当前配置按顺序请求选盒与双目视差。

## 生成提示词

### 01 铅笔手账

Draw one beautiful HAND-DRAWN Chinese notebook page by a robotics engineer, landscape 3:2. Entire thing drawn in pen, including shelf, sensors and boxes, inspired by the attached shelf and sample box. Distinctive expressive graphite contours, handwritten labels, brick-red arrows, faint squared notebook paper, little taped-in disparity thumbnail. Strongly differentiate from a typeset journal. Use ONLY these exact short captions for a clean page. Title "货架取盒：抓姿是怎样算出来的？". Two clean lines merging in middle: “单目 RGB” → “料道透视校正 H” → “YOLO 选盒” → “框映回原图 H⁻¹” → “SAM2 盒面掩膜”; “鱼眼双目” → “极线校正” → “FoundationStereo 视差” → “Q 重建场景点云” → “投影到 RGB” (small pencil label next to this last box “左目到 RGB 外参”). Both connect to “掩膜筛点” → “RANSAC + SVD 拟合盒面” → “中心与入盒法线” → “基座系变换与抓取偏置” → “6-DoF 抓姿”. A small footer “预抓 → 抓取 → 微抬 → 退出”. Illustrate front mask by filled single white quadrilateral on black; cloud by sketched shelf-wide stippling before filtering and a small face after filtering. Hero ink illustration a SINGLE transparent horizontal long box in TRUE SIDE VIEW: near end is the left vertical edge, far end at the right, red arrow points horizontally right from left edge midpoint inside the box. Label “TCP +X”. No other text. Large, legible handwritten labels, arranged as TWO rows converging to a short third row. No duplicate nodes or supplementary legends.

### 02 至 05 共用内容

Create a polished standalone wide scientific flow diagram, landscape format, using the four supplied thumbnails as pictorial references in this exact role order: (1) full monocular RGB coffee-box shelf, (2) pseudocolour disparity map, (3) fronto-parallel view of a shelf lane, (4) YOLO green outline around a small blue box end face. Focus on clarity of dataflow. Use realistic small insets and geometric sketches for the rest. Use legible meaningful labels, uncluttered layout and whitespace.
Two short input strips converge into the same geometric node and continue as one output strip. 
• Upper input path: monocular RGB → perspective warp H of target lane → YOLO + slot selection → box back to RGB (H⁻¹) → SAM2 mask. The SAM2 tile must be a BINARY silhouette: a single small filled solid WHITE quadrilateral against an entirely BLACK background and NOTHING else. Never use a pose overlay or a bounding box for that tile.
• Lower input path: independent fisheye stereo L/R (use two lens icons as input) → epipolar rectification → FoundationStereo disparity (use provided blue/purple scene) → Q reprojection yielding FULL SCENE point cloud (speckled rack with its two shelf levels) → project 3D points into RGB. Add the small unobtrusive directly attached text "左目→RGB 外参" / "rectified-left to RGB extrinsics" beneath this last node only: no dashed linking arrow to other stages. 
• The SAM2 mask and the projected points each feed ONE filtering operation “掩膜筛点” / "Mask filtering". Its output is now a small flat rectangular patch of green points representing the vertical target box front. Then "RANSAC + SVD" plane fit → front center and inward normal → transform to base_link and apply offsets → 6-DoF TCP pose. Finish with small waypoint sequence pre-grasp → grasp → lift → retreat. Do NOT draw anything about execution. No made-up measurements or plot data.
Make final inward normal geometry unambiguously correct with a schematic ORTHOGRAPHIC SIDE SECTION rather than a perspective triad: the near/front face is a vertical line on LEFT, and a horizontal long black box extends RIGHT from that face. A clear red arrow with its tail at the midpoint of the LEFT vertical front edge is horizontal and points RIGHT, strictly inside the shaded long rectangle along its length; label “TCP +X”. Blue +Z is up. Omit the out-of-page axis. Keep this small diagram readable and separated from any photo. Avoid random numbers/rotations; keep formulas sparse. Do not draw axes on any input photos. For Chinese use 料道 (shelf lane), 鱼眼双目, 极线校正, 入盒法线, 预抓 → 抓取 → 微抬 → 退出. Ensure horizontal flow order never reverses; only two-input convergence is used. Distinguish dimensionless image warp H from 3D calibration.

### 02-手绘框图

Simplified Chinese, beautiful hand-lettering and hand-drawn arrow boxes on white paper, teaching whiteboard flowchart; blue and orange accents. Title "货架取盒的抓姿生成".

### 03-中文论文主图

Chinese only, crisp scientific sans-serif typesetting, borderless robotics research article illustration. Restrained teal, black and rust. Title "基于盒面几何的抓姿生成".

### 04-双语论文主图

English only, disciplined two-column robotics journal methods figure; crisp white paper, muted ochre and marine blue, very fine keyed arrows. Main heading "Shelf-box grasp pose generation".

### 05-工程剖面蓝图

Simplified Chinese dark indigo drafting blueprint, bright cyan and amber paths, architectural/technical lettering and thin white drafting lines. Main title "从货架图像到抓取位姿".


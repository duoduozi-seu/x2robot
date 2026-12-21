"""模块 4：端到端抓取纯函数接口、会话级执行器抽象与 CLI 入口。"""

from .executor_adapter import (
    ArmExecutorBase,
    DryRunExecutor,
    MoveItPickExecutor,
    format_grasp_plan_summary,
    offset,
    pick_sequence,
)
from .pipeline_api import (
    SurfaceObservation,
    build_arm_pick_plan,
    build_executor_from_config,
    load_pipeline_config,
    perceive_box_surface,
    save_and_show_debug,
)

__all__ = [
    "ArmExecutorBase",
    "DryRunExecutor",
    "MoveItPickExecutor",
    "SurfaceObservation",
    "build_arm_pick_plan",
    "build_executor_from_config",
    "format_grasp_plan_summary",
    "load_pipeline_config",
    "offset",
    "perceive_box_surface",
    "pick_sequence",
    "save_and_show_debug",
]

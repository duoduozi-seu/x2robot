"""模块 4：端到端总控编排、执行器抽象接口与 CLI 入口。"""

from .executor_adapter import (
    ArmExecutorBase,
    DryRunExecutor,
    MoveItPickExecutor,
    execute_pick_sequence,
    offset,
    pick_sequence,
)

__all__ = [
    "ArmExecutorBase",
    "DryRunExecutor",
    "MoveItPickExecutor",
    "execute_pick_sequence",
    "offset",
    "pick_sequence",
]

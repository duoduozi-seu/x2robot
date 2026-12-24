"""状态机专项单元测试（seu_task_manager.task_fsm + MoveItPickExecutor 会话生命周期）。

重点覆盖：
1. auto 首选臂规划失败后，不重新采图自动切换另一只手规划并执行成功，且全程仅创建/关闭 1 次 ArmControl；
2. 显式传入 --arm left / --arm right 作为首选臂失败后，同样自动切换另一只手规划成功；
3. 传入 --no-switch-arm 时，首选臂失败不换手直接安全中止；
4. 左右手均达到最大尝试次数规划失败时，不触发 execute、正常落盘 debug_dumps 并返回 ok=False；
5. 空料道 has_target=False 时直接干净退出，不触发任何规划。
"""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from grasp_box_bringup import pipeline_api, run_grasp
from grasp_box_bringup.executor_adapter import MoveItPickExecutor
from grasp_box_geometry.plane_fitting import fit_front_plane
from grasp_box_geometry.pose_builder import Pose6D
from grasp_box_geometry.rgbd_align import align_disparity_to_rgb_mask
from grasp_box_vision.camera_capture import CaptureBundle, load_head_camera_calibration
from seu_task_manager.run_task import run_task_from_args
from seu_task_manager.task_fsm import TaskState, TaskStateMachine
from test_geometry_e2e import _ex001_T_base_cam, _synthesize_coffee_box_scene


@pytest.fixture(scope="module")
def synthetic_left_side_observation(calibration_path):
    """构造位于 base_link 左侧 (y > 0，auto 默认首选 left) 的合成盒面观测。"""
    cal = load_head_camera_calibration(calibration_path)
    t_base_cam = _ex001_T_base_cam()
    orig_rgb, mask_rgb, disp_f16, *_ = _synthesize_coffee_box_scene(
        cal,
        p_front_base=np.array([0.82, 0.12, 1.18], dtype=np.float64),
        n_in_base=np.array([1.0, 0.0, 0.0], dtype=np.float64),
        T_base_cam=t_base_cam,
    )
    aligned = align_disparity_to_rgb_mask(disp_f16, mask_rgb, cal)
    plane_fit = fit_front_plane(aligned.points_cam, aligned.pixels_uv, mask_rgb)
    bundle = CaptureBundle(orig_rgb, orig_rgb, orig_rgb, 0.0)
    return pipeline_api.SurfaceObservation(
        request_id="ut_fsm_box",
        has_target=True,
        bundle=bundle,
        t_base_cam=t_base_cam,
        calibration=cal,
        plane_fit=plane_fit,
        target_mask_orig=mask_rgb,
        disparity=disp_f16,
    )


def _make_base_cfg(pipeline_config_path: Path, tmp_path: Path, *, save_debug: bool = False) -> dict:
    cfg = pipeline_api.load_pipeline_config(pipeline_config_path)
    cfg["executor"]["backend"] = "moveit"
    cfg["executor"]["plan_attempts_per_arm"] = 3
    cfg["executor"]["auto_switch_arm"] = True
    cfg["visualization"]["save_debug"] = save_debug
    cfg["visualization"]["debug_dir"] = str(tmp_path / "fsm_dumps")
    return cfg


def test_auto_primary_fails_switches_to_other_arm_single_arm_control_session(
    pipeline_config_path, tmp_path, monkeypatch, synthetic_left_side_observation
):
    """auto 首选 left 失败后，不重新采图自动切换 right 规划并执行成功，且只创建/关闭 1 次 ArmControl。"""
    import grasp_box_vision.camera_capture as cam_mod
    import seu_moveit_bringup as control_pkg

    cfg = _make_base_cfg(pipeline_config_path, tmp_path, save_debug=True)

    perceive_calls = 0

    def _fake_perceive(*args, **kwargs):
        nonlocal perceive_calls
        perceive_calls += 1
        return synthetic_left_side_observation

    monkeypatch.setattr("seu_task_manager.task_fsm.perceive_box_surface", _fake_perceive)
    monkeypatch.setattr("grasp_box_place.place.get_place_pose", lambda *args: Pose6D(0.5, 0, 1, 0, 0, 0, 1))
    monkeypatch.setattr(cam_mod, "import_x2robot", lambda *a, **kw: None)
    monkeypatch.setattr("grasp_box_bringup.executor_adapter.time.sleep", lambda _: None)

    lifecycle = {"created": 0, "closed": 0, "plan_calls": [], "executed": [], "homed": []}

    class _FakeSdkTypes:
        class ChassisControlMode:
            VELOCITY = 2

        class ChassisControlModeParam:
            def __init__(self, mode):
                self.mode = mode

        class ChassisVelocity:
            def __init__(self, vel_x, vel_y, vel_yaw):
                self.vel_x, self.vel_y, self.vel_yaw = vel_x, vel_y, vel_yaw

    class _SessionArmControl:
        def __init__(self, **kwargs):
            lifecycle["created"] += 1
            self.closed = False
            self._sdk = SimpleNamespace(
                prepare=lambda: None,
                _robot=SimpleNamespace(
                    chassis=SimpleNamespace(
                        set_control_mode=lambda *a, **kw: SimpleNamespace(
                            is_success=True, error_message=""
                        ),
                        set_velocity=lambda *a, **kw: SimpleNamespace(
                            is_success=True, error_message=""
                        ),
                    )
                ),
                _types=_FakeSdkTypes,
            )

        def gripper_max_rad(self, arm):
            return 4.5

        def plan_sequence(self, arm, sequence, **kwargs):
            assert not self.closed
            lifecycle["plan_calls"].append((arm, kwargs.get("attempts"), len(sequence)))
            if arm == "left":
                raise RuntimeError("insert 规划失败，MoveIt=-1")
            return SimpleNamespace(arm=arm, steps=[], gripper_max_rad=4.5)

        def execute_sequence(self, seq_plan):
            assert not self.closed
            lifecycle["executed"].append(seq_plan.arm)

        def move_home(self, group):
            assert not self.closed
            lifecycle["homed"].append(group)

        def close(self):
            self.closed = True
            lifecycle["closed"] += 1

    monkeypatch.setattr(control_pkg, "ArmControl", _SessionArmControl)

    fsm = TaskStateMachine(
        cfg,
        backend="moveit",
        arm="auto",
        no_gui_vis=True,
        no_confirm=True,
    )
    assert isinstance(fsm.executor, MoveItPickExecutor)
    res = fsm.run()

    assert res["ok"] is True
    assert res["planned"] is True
    assert res["executed"] is True
    assert res["arm"] == "right"
    assert res["holding_arm"] == "right"
    assert res["switched_arm"] is True
    assert perceive_calls == 1, "换手规划不得重新采图"
    assert lifecycle["created"] == 1, "全程只能初始化 1 次 ArmControl"
    assert lifecycle["closed"] == 1, "退出状态机时统一关闭 1 次 ArmControl"
    assert lifecycle["plan_calls"] == [("left", 3, 6), ("right", 3, 6), ("right", 3, 1)]
    assert lifecycle["executed"] == ["right", "right"]
    assert lifecycle["homed"] == ["right_arm", "right_arm"]
    assert res["state_history"] == [
        TaskState.NAV_TO_PICK,
        TaskState.PERCEIVE,
        TaskState.PLAN_PRIMARY_ARM,
        TaskState.PLAN_SECONDARY_ARM,
        TaskState.EXECUTE_PICK,
        TaskState.RETREAT,
        TaskState.NAV_TO_PLACE,
        TaskState.PLACE,
        TaskState.DONE,
    ]
    summary_file = Path(res["debug_dir"]) / "result_summary.json"
    assert summary_file.is_file()
    saved = json.loads(summary_file.read_text(encoding="utf-8"))
    assert saved["grasp_plan"]["arm"] == "right"


@pytest.mark.parametrize(
    ("forced_primary", "expected_winner"),
    [("left", "right"), ("right", "left")],
)
def test_explicit_arm_flag_also_switches_to_other_arm_on_failure(
    pipeline_config_path,
    tmp_path,
    monkeypatch,
    synthetic_left_side_observation,
    forced_primary,
    expected_winner,
):
    """显式传 --arm left 或 --arm right 作为首选臂失败时，同样自动换另一只手规划成功。"""
    import seu_moveit_bringup as control_pkg

    cfg = _make_base_cfg(pipeline_config_path, tmp_path, save_debug=False)
    monkeypatch.setattr(
        "seu_task_manager.task_fsm.perceive_box_surface",
        lambda *a, **kw: synthetic_left_side_observation,
    )

    plan_order = []

    class _SwitchArmControl:
        def __init__(self, **kwargs):
            pass

        def gripper_max_rad(self, arm):
            return 4.5

        def plan_sequence(self, arm, sequence, **kwargs):
            plan_order.append(arm)
            if arm == forced_primary:
                raise RuntimeError(f"{arm} 首选臂不可达")
            return SimpleNamespace(arm=arm, steps=[], gripper_max_rad=4.5)

        def close(self):
            pass

    monkeypatch.setattr(control_pkg, "ArmControl", _SwitchArmControl)

    args = run_grasp.build_arg_parser().parse_args(
        ["--plan-only", "--arm", forced_primary, "--no-gui-vis", "--no-confirm"]
    )
    res = run_task_from_args(cfg, args)

    assert res["ok"] is True
    assert res["planned"] is True
    assert res["executed"] is False
    assert res["switched_arm"] is True
    assert res["arm"] == expected_winner
    assert res["holding_arm"] == expected_winner
    assert plan_order == [forced_primary, expected_winner]


def test_no_switch_arm_flag_aborts_immediately_after_primary_failure(
    pipeline_config_path, tmp_path, monkeypatch, synthetic_left_side_observation
):
    """传入 --no-switch-arm 时，首选臂失败后禁止换手，落盘 debug 并直接安全中止。"""
    import seu_moveit_bringup as control_pkg

    cfg = _make_base_cfg(pipeline_config_path, tmp_path, save_debug=True)
    monkeypatch.setattr(
        "seu_task_manager.task_fsm.perceive_box_surface",
        lambda *a, **kw: synthetic_left_side_observation,
    )

    tried_arms = []
    executed = []

    class _PrimaryFailOnly:
        def __init__(self, **kwargs):
            self.closed = False

        def gripper_max_rad(self, arm):
            return 4.5

        def plan_sequence(self, arm, sequence, **kwargs):
            tried_arms.append(arm)
            raise RuntimeError("pre 规划失败")

        def execute_sequence(self, seq_plan):
            executed.append(seq_plan)

        def close(self):
            self.closed = True

    monkeypatch.setattr(control_pkg, "ArmControl", _PrimaryFailOnly)

    args = run_grasp.build_arg_parser().parse_args(
        ["--executor", "moveit", "--arm", "left", "--no-switch-arm", "--no-gui-vis", "--no-confirm"]
    )
    res = run_task_from_args(cfg, args)

    assert res["ok"] is False
    assert res["planned"] is False
    assert res["executed"] is False
    assert res["switched_arm"] is False
    assert res["holding_arm"] is None
    assert tried_arms == ["left"]
    assert executed == []
    assert res["state_history"] == [
        TaskState.NAV_TO_PICK,
        TaskState.PERCEIVE,
        TaskState.PLAN_PRIMARY_ARM,
        TaskState.ABORT,
    ]
    assert res["debug_dir"] is not None
    assert (Path(res["debug_dir"]) / "result_summary.json").is_file()


def test_both_arms_fail_saves_debug_skips_execute_and_returns_not_ok(
    pipeline_config_path, tmp_path, monkeypatch, synthetic_left_side_observation
):
    """左右手均试满 plan_attempts_per_arm 失败时，不触发确认与执行，正常落盘并返回 ok=False。"""
    import seu_moveit_bringup as control_pkg

    cfg = _make_base_cfg(pipeline_config_path, tmp_path, save_debug=True)
    monkeypatch.setattr(
        "seu_task_manager.task_fsm.perceive_box_surface",
        lambda *a, **kw: synthetic_left_side_observation,
    )

    stats = {"created": 0, "closed": 0, "calls": [], "executed": 0}

    class _BothFailArmControl:
        def __init__(self, **kwargs):
            stats["created"] += 1

        def gripper_max_rad(self, arm):
            return 4.5

        def plan_sequence(self, arm, sequence, **kwargs):
            stats["calls"].append((arm, kwargs.get("attempts")))
            raise RuntimeError(f"{arm} retreat 规划失败")

        def execute_sequence(self, seq_plan):
            stats["executed"] += 1

        def close(self):
            stats["closed"] += 1

    monkeypatch.setattr(control_pkg, "ArmControl", _BothFailArmControl)

    res = TaskStateMachine(
        cfg,
        backend="moveit",
        arm="auto",
        no_gui_vis=True,
        no_confirm=False,
        input_fn=lambda _: pytest.fail("双臂规划均失败时绝不能进入终端确认"),
    ).run()

    assert res["ok"] is False
    assert res["planned"] is False
    assert res["executed"] is False
    assert res["holding_arm"] is None
    assert stats["created"] == 1
    assert stats["closed"] == 1
    assert stats["calls"] == [("left", 3), ("right", 3)]
    assert stats["executed"] == 0
    assert res["state_history"] == [
        TaskState.NAV_TO_PICK,
        TaskState.PERCEIVE,
        TaskState.PLAN_PRIMARY_ARM,
        TaskState.PLAN_SECONDARY_ARM,
        TaskState.ABORT,
    ]
    dump_path = Path(res["debug_dir"])
    assert (dump_path / "result_summary.json").is_file()
    assert (dump_path / "overlay_2d.png").is_file()
    assert (dump_path / "scene_3d.png").is_file()


def test_empty_lane_exits_cleanly_without_any_planning(
    pipeline_config_path, calibration_path, tmp_path, monkeypatch
):
    """空料道 has_target=False 时直接干净退出，不触发任何规划。"""
    import seu_moveit_bringup as control_pkg

    cfg = _make_base_cfg(pipeline_config_path, tmp_path, save_debug=True)
    cal = load_head_camera_calibration(calibration_path)
    rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
    empty_obs = pipeline_api.SurfaceObservation(
        request_id="ut_empty_lane",
        has_target=False,
        bundle=CaptureBundle(rgb, rgb, rgb, 0.0),
        t_base_cam=_ex001_T_base_cam(),
        calibration=cal,
        skipped_stereo=True,
    )
    monkeypatch.setattr("seu_task_manager.task_fsm.perceive_box_surface", lambda *a, **kw: empty_obs)

    plan_called = False

    class _IdleArmControl:
        def __init__(self, **kwargs):
            self.closed = False

        def plan_sequence(self, *args, **kwargs):
            nonlocal plan_called
            plan_called = True

        def close(self):
            self.closed = True

    idle_ctrl = _IdleArmControl()
    monkeypatch.setattr(control_pkg, "ArmControl", lambda **kw: idle_ctrl)

    res = TaskStateMachine(cfg, backend="moveit", no_gui_vis=True).run()
    assert res["ok"] is True
    assert res["has_target"] is False
    assert res["planned"] is False
    assert res["executed"] is False
    assert res["holding_arm"] is None
    assert res["skipped_stereo"] is True
    assert plan_called is False
    assert idle_ctrl.closed is True
    assert res["state_history"] == [
        TaskState.NAV_TO_PICK,
        TaskState.PERCEIVE,
        TaskState.DONE,
    ]

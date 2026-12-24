from unittest.mock import Mock

import pytest

from grasp_box_geometry.pose_builder import Pose6D
from grasp_box_place import place


@pytest.mark.parametrize("failures", [0, 2, 4, 5])
def test_place_height_search(monkeypatch, failures):
    target = Pose6D(0.5, -0.2, 0.8, 0, 0, 0, 1)
    monkeypatch.setattr(place, "get_place_pose", lambda *args: target)
    executor = Mock()
    executor.plan.side_effect = [RuntimeError("不可达")] * failures + ["plan"]

    place.place({}, None, executor, "right", 2)

    calls = executor.plan.call_args_list
    assert len(calls) == min(failures + 1, 5)
    for step, call in enumerate(calls):
        arm, [(mode, name, pose)] = call.args
        assert (arm, mode, name) == ("right", "MoveJ", "place")
        assert pose.position == pytest.approx([0.5, -0.2, 0.8 + 0.02 * step])
        assert pose.quat_xyzw == pytest.approx(target.quat_xyzw)
    if failures == 5:
        executor.execute.assert_not_called()
        executor.go_home.assert_not_called()
    else:
        executor.execute.assert_called_once_with("plan")
        executor.go_home.assert_called_once_with("right")

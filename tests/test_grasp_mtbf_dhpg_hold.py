"""大寰搬箱持箱子树的离线回归。"""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from py_trees.blackboard import Blackboard, Client
from py_trees.common import Status

from core.domain.result import Result
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes import get_arm_joint, timed_multi_command
from orchestration.utils.blackboard_utils import apply_blackboard_data_from_json

pytestmark = pytest.mark.unit
_SCENARIO = Path(__file__).resolve().parents[1] / "orchestration/scenarios/grasp_mtbf_dhpg"


@pytest.fixture
def hold_tree(monkeypatch, tmp_path):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr(Blackboard, "storage", {})
    getter = Mock()
    hardware = getter.return_value
    hardware.set_arm_control_mode.return_value = Result.ok()
    hardware.timed_multi_command.return_value = Result.ok(data={"actual_time": 0})
    hardware.set_focus_ee.return_value = hardware.set_focus_z.return_value = Result.ok()
    monkeypatch.setattr("orchestration.shared_hardware._shared_hardware", hardware)
    monkeypatch.setattr(get_arm_joint, "get_shared_hardware", getter)
    monkeypatch.setattr(timed_multi_command, "get_shared_hardware", getter)

    board = Client(name="dhpg_hold")
    apply_blackboard_data_from_json(board, str(_SCENARIO / "board.json"))
    root = tmp_path / "hold.json"
    root.write_text('{"tree": {"name": "hold_one.json", "label": "hold_one"}}')
    factory = BehaviorTreeFactory(board, enable_parallel_loading=False,
                                  subtree_json_path=str(_SCENARIO / "py_tree_child.json"))
    return factory.load_tree_from_json(str(root)), getter


def test_hold_locks_current_joints_once_per_round(hold_tree, monkeypatch):
    tree, getter = hold_tree
    hardware = getter.return_value
    now = 0
    monkeypatch.setattr("skills.skill_base.time", SimpleNamespace(time=lambda: now, monotonic=lambda: now))
    hardware.timed_multi_command.return_value = Result.ok(data={"actual_time": 1})
    Blackboard.set("hold_torso_duration", Blackboard.get("hold_duration") + 1)
    for offset, sync in ((0, True), (14, False)):
        hardware.reset_mock()
        joints = list(range(offset, offset + 14))
        hardware.get_arm_joint.return_value = Result.ok(data=joints)
        Blackboard.set("is_sync", sync)
        tree.tick()
        assert tree.root.status == Status.RUNNING
        hardware.get_arm_joint.assert_not_called()
        hold = [dict(cmd, desire_time=Blackboard.get("hold_duration")) for cmd in Blackboard.get("hold")]
        hardware.timed_multi_command.assert_called_once_with(commands=hold, is_sync=sync)

        if offset:
            Blackboard.set("hold_torso_pose", Blackboard.get("pick_observe"))
        now += 1
        tree.tick()
        assert tree.root.status == Status.RUNNING
        assert Blackboard.get("hold_arm_joints") == joints
        now += 1
        tree.tick()
        assert tree.root.status == Status.SUCCESS
        hardware.get_arm_joint.assert_called_once_with()
        assert hardware.set_arm_control_mode.call_args_list == [call(2), call(2)]
        targets = [(2, Blackboard.get("hold_torso_pose")), (8, joints[:7]), (9, joints[7:])]
        assert Blackboard.get("hold_torso") == [dict(planner_index=i, cmd_vec=v) for i, v in targets]
        locked = [dict(planner_index=i, cmd_vec=v, desire_time=Blackboard.get("hold_torso_duration"))
                  for i, v in targets]
        assert hardware.timed_multi_command.call_args_list == [
            call(commands=hold, is_sync=sync), call(commands=locked, is_sync=sync),
        ]


@pytest.mark.parametrize("result", [
    Result.fail("no feedback"), Result.ok(data=None), Result.ok(data=list(range(13))),
    Result.ok(data=list(range(15))), Result.ok(data=[float("nan")] * 14), Result.ok(data=[True] * 14),
])
def test_bad_feedback_stops_before_torso_command(hold_tree, result):
    tree, getter = hold_tree
    hardware = getter.return_value
    Blackboard.set("hold_arm_joints", list(range(14)))
    hardware.get_arm_joint.return_value = result
    tree.tick()
    assert tree.root.status == Status.FAILURE
    hardware.get_arm_joint.assert_called_once_with()
    hardware.timed_multi_command.assert_called_once()
    hardware.set_arm_control_mode.assert_called_once_with(2)


def test_hold_dry_run_skips_hardware(hold_tree, monkeypatch):
    tree, getter = hold_tree
    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    tree.tick()
    assert tree.root.status == Status.SUCCESS
    assert Blackboard.get("hold_arm_joints") is None
    assert Blackboard.get("hold_torso") == [
        {"planner_index": 2, "cmd_vec": Blackboard.get("hold_torso_pose")},
        *Blackboard.get("initial")[1:],
    ]
    getter.assert_not_called()

"""组合 TimedCmd 的离线回归，使用合成数据和 Mock。"""

import importlib
import importlib.util
import json
import math
from itertools import combinations
from pathlib import Path
from unittest.mock import Mock, call

import pytest
from py_trees.blackboard import Blackboard, Client
from py_trees.common import Status

from core.domain.result import Result
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes import timed_multi_command as node_module
from skills.atomic.refactored_sdk.timed_multi_command import TimedMultiCommandParams, TimedMultiCommandSkill

pytestmark = pytest.mark.unit

_MIXIN_PATH = Path(__file__).resolve().parents[1] / "adapters/hardware/leju_wheeled/mixins/timedcmd_mixin.py"
_SPEC = importlib.util.spec_from_file_location("timed_multi_command_mixin_test", _MIXIN_PATH)
_MIXIN = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_MIXIN)

_DIMENSIONS = {
    2: (4, 2), 3: (4, 0), 4: (6, 3), 5: (6, 3),
    6: (6, 3), 7: (6, 3), 8: (7, 0), 9: (7, 0),
}


def _command(index):
    size, _ = _DIMENSIONS[index]
    return dict(planner_index=index, cmd_vec=list(range(1, size + 1)))


@pytest.mark.parametrize("torso", [2, 3])
@pytest.mark.parametrize("arms", [
    (4,), (5,), (4, 5),
    (6,), (7,), (6, 7),
    (8,), (9,), (8, 9),
    (4, 9), (8, 5), (6, 9), (8, 7),
])
def test_adapter_sends_one_request_for_every_supported_combination(torso, arms):
    adapter = _MIXIN.TimedCmdMixin()
    adapter._angle_unit = "rad"
    adapter._timed_ros_manager = Mock()
    result = Result.ok(data={"actual_time": 4.5})
    adapter._timed_ros_manager.send_multi_commands.return_value = result
    indices = (*arms, torso)
    commands = [_command(index) for index in indices]
    commands[0]["desire_time"] = 3.0

    assert adapter.timed_multi_command(commands, desire_time=2.0, is_sync=False) is result
    expected = []
    for position, index in enumerate(indices):
        size, linear = _DIMENSIONS[index]
        vector = list(range(1, size + 1))
        expected.append(dict(
            planner_index=index, desire_time=3.0 if position == 0 else 2.0,
            cmd_vec=vector[:linear] + [math.radians(value) for value in vector[linear:]],
        ))
    adapter._timed_ros_manager.send_multi_commands.assert_called_once_with(commands=expected, is_sync=False)
    assert commands == [dict(_command(indices[0]), desire_time=3.0)] + [
        _command(index) for index in indices[1:]
    ]


@pytest.mark.parametrize("commands, duration, is_sync", [
    ([], 2.0, True),
    ([_command(2), _command(3), _command(4)], 2.0, True),
    ([_command(2)], 2.0, True),
    ([_command(3)], 2.0, True),
    ([_command(4), _command(5)], 2.0, True),
    ([_command(2), _command(4), _command(7)], 2.0, True),
    ([_command(3), _command(6), _command(5)], 2.0, True),
    ([_command(2), _command(9), _command(9)], 2.0, True),
    ([_command(2), dict(_command(4), planner_index=10)], 2.0, True),
    ([_command(2), dict(_command(4), planner_index=4.0)], 2.0, True),
    ([_command(2), dict(_command(5), cmd_vec=[1] * 7)], 2.0, True),
    ([dict(_command(3), cmd_vec=[1, 2, 3, True]), _command(4)], 2.0, True),
    ([dict(_command(3), cmd_vec=[1, 2, 3, math.inf]), _command(4)], 2.0, True),
    ([dict(_command(2), desire_time=None), _command(4)], 2.0, True),
    ([_command(2), _command(4)], None, True),
    ([_command(2), _command(4)], -2.0, True),
    ([_command(2), _command(4)], 2.0, 1),
    *[
        ([_command(2), _command(first), _command(second)], 2.0, True)
        for arm_indices in ((4, 6, 8), (5, 7, 9))
        for first, second in combinations(arm_indices, 2)
    ],
])
def test_invalid_batch_cannot_reach_manager_or_mode_preparation(commands, duration, is_sync):
    adapter = _MIXIN.TimedCmdMixin()
    adapter._timed_ros_manager = Mock()
    assert not adapter.timed_multi_command(commands, duration, is_sync).success
    adapter._timed_ros_manager.send_multi_commands.assert_not_called()
    hardware = Mock()
    skill = TimedMultiCommandSkill(hardware)
    assert not skill.initialize(TimedMultiCommandParams(
        commands=commands, desire_time=duration, is_sync=is_sync,
    )).success
    assert not skill.execute().success
    assert hardware.mock_calls == []


@pytest.mark.parametrize("mode_ok", [True, False])
def test_skill_prepares_mode_and_caches_result(mode_ok, monkeypatch):
    monkeypatch.setattr("time.sleep", Mock(side_effect=AssertionError("must not wait for motion")))
    hardware = Mock()
    mode_result = Result.ok() if mode_ok else Result.fail("mode rejected")
    send_result = Result.ok(data={"actual_time": 9.0})
    hardware.set_arm_control_mode.return_value = mode_result
    hardware.timed_multi_command.return_value = send_result
    commands = [_command(2), _command(6), dict(_command(9), desire_time=3.0)]
    skill = TimedMultiCommandSkill(hardware)
    assert skill.initialize(TimedMultiCommandParams(
        commands=commands, desire_time=2.0, wait_for_duration=False,
    )).success
    expected_commands = [dict(commands[0], desire_time=2.0), dict(commands[1], desire_time=2.0), commands[2]]
    commands[1]["cmd_vec"][0] = 99
    expected_commands[1]["cmd_vec"] = _command(6)["cmd_vec"]

    result = skill.execute()
    assert result is (send_result if mode_ok else mode_result)
    assert skill.execute() is result
    assert skill.is_finished()
    expected_calls = [call.set_arm_control_mode(2)]
    if mode_ok:
        expected_calls.append(call.timed_multi_command(commands=expected_commands, is_sync=True))
    assert hardware.mock_calls == expected_calls


def test_skill_stops_submission_if_configured_focus_fails():
    hardware = Mock()
    hardware.set_arm_control_mode.return_value = Result.ok()
    hardware.set_focus_ee.return_value = Result.ok()
    failure = Result.fail("focus rejected")
    hardware.set_focus_z.return_value = failure
    skill = TimedMultiCommandSkill(hardware)
    assert skill.initialize(TimedMultiCommandParams(
        commands=[_command(2), _command(6)], desire_time=2.0, focus_ee=False, focus_z=True,
    )).success
    assert skill.execute() is failure
    assert skill.execute() is failure
    assert hardware.mock_calls == [call.set_arm_control_mode(2), call.set_focus_ee(False), call.set_focus_z(True)]


@pytest.mark.parametrize("dry_run, actual_time", [(True, None), (False, 4.5), (False, None)])
def test_node_reads_board_and_writes_duration(monkeypatch, tmp_path, dry_run, actual_time):
    monkeypatch.setattr(Blackboard, "storage", {})
    monkeypatch.setenv("STUDIO_DRY_RUN", "1" if dry_run else "0")
    hardware = Mock()
    hardware.timed_multi_command.return_value = Result.ok(data={} if actual_time is None else {"actual_time": actual_time})
    getter = Mock(return_value=hardware)
    monkeypatch.setattr(node_module, "get_shared_hardware", getter)
    Blackboard.set("targets", {"combination": [_command(3), dict(_command(5), desire_time=3.0)]})
    tree_config = tmp_path / "tree.json"
    tree_config.write_text(json.dumps({"tree": {
        "name": "TimedMultiCommand",
        "params": {
            "commands": {"source": "READ_BOARD", "board_key": "targets.combination"},
            "desire_time": "2.0",
            "prepare_arm_control": False,
            "wait_for_duration": False,
            "actual_time_output_key": "duration",
        },
    }}))
    tree = BehaviorTreeFactory(Client(name="test")).load_tree_from_json(str(tree_config))
    node = tree.root
    tree.tick()
    assert node.status == Status.SUCCESS
    assert Blackboard.get("duration") == (3.0 if actual_time is None else actual_time)
    if dry_run:
        getter.assert_not_called()
    else:
        getter.assert_called_once()
        hardware.timed_multi_command.assert_called_once()
    hardware.set_arm_control_mode.assert_not_called()

    Blackboard.set("targets", {"combination": [_command(2), _command(4), _command(7)]})
    tree.tick()
    assert node.status == Status.FAILURE
    assert Blackboard.get("duration") is None
    assert getter.call_count == (0 if dry_run else 1)


@pytest.mark.parametrize("layer", ["adapters", "skills", "nodes"])
def test_manual_scripts_require_input_and_run_against_mock(layer, monkeypatch):
    module = importlib.import_module(f"apps.test_internal.{layer}.timed_multi_command")
    factory = importlib.import_module("adapters.hardware.factory").HardwareFactory
    shared = importlib.import_module("orchestration.shared_hardware")
    fake = Mock()
    fake.initialize.return_value = Result.ok()
    fake.set_arm_control_mode.return_value = Result.ok()
    fake.timed_multi_command.return_value = Result.ok(data={"actual_time": 4.5})
    create = Mock(return_value=fake)
    monkeypatch.setattr(factory, "create_hardware", create)
    monkeypatch.setattr(shared, "_shared_hardware", None)
    monkeypatch.setattr(shared, "_config_override", None)
    monkeypatch.setattr(Blackboard, "storage", {})
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr(module, "init_logging", lambda: None)
    monkeypatch.setattr(module, "COMMANDS", [])
    assert module.main() == 1
    create.assert_not_called()

    monkeypatch.setattr(module, "COMMANDS", [
        dict(_command(2), desire_time=2.0), dict(_command(4), desire_time=3.0),
    ])
    monkeypatch.setattr(module, "DESIRE_TIME", None)
    assert module.main() == 0
    create.assert_called_once()
    fake.initialize.assert_called_once()
    fake.timed_multi_command.assert_called_once()
    fake.shutdown.assert_called_once()
    if layer == "adapters":
        fake.set_arm_control_mode.assert_not_called()
    else:
        fake.set_arm_control_mode.assert_called_once_with(2)

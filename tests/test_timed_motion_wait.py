"""TimedCmd waiting in the public skills and behavior nodes, with a virtual clock."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from py_trees.blackboard import Blackboard
from py_trees.common import Status

from core.domain.result import Result
from orchestration.nodes import (
    timed_arm_joint, timed_arm_pose, timed_multi_command, timed_torso_joint, timed_torso_pose,
)
from skills import skill_base

pytestmark = pytest.mark.unit


@pytest.fixture(params=[
    pytest.param((timed_arm_joint, "TimedArmJoint", "timed_arm_joint", {
        "left_arm_joint": [0.0] * 7, "desire_time": 2.5,
    }), id="arm_joint"),
    pytest.param((timed_arm_pose, "TimedArmPose", "timed_arm_pose", {
        "left_pose": [0.1, 0.1, 1.0, 0.0, 0.0, 0.0], "desire_time": 2.5,
    }), id="arm_pose"),
    pytest.param((timed_torso_joint, "TimedTorsoJoint", "timed_torso_joint", {
        "joint": [0.0] * 4, "desire_time": 2.5,
    }), id="torso_joint"),
    pytest.param((timed_torso_pose, "TimedTorsoPose", "timed_torso_pose", {
        "pose": [0.1, 1.0, 0.0, 0.0], "desire_time": 2.5,
    }), id="torso_pose"),
    pytest.param((timed_multi_command, "TimedMultiCommand", "timed_multi_command", {
        "commands": [
            {"planner_index": 2, "cmd_vec": [0.1, 1.0, 0.0, 0.0]},
            {"planner_index": 8, "cmd_vec": [0.0] * 7, "desire_time": 2.5},
        ],
        "desire_time": 1.5,
    }), id="multi"),
])
def motion(request, monkeypatch):
    monkeypatch.setattr(Blackboard, "storage", {})
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr("time.sleep", Mock(side_effect=AssertionError("TimedCmd wait must not block")))
    module, name, method, params = request.param
    return getattr(module, name), module, method, params


@pytest.fixture
def clock(monkeypatch):
    clock = SimpleNamespace(now=10.0)
    monkeypatch.setattr(skill_base, "time", SimpleNamespace(
        monotonic=lambda: clock.now, time=lambda: clock.now,
    ))
    return clock


@pytest.mark.parametrize("reply, duration", [
    ({"actual_time": 4.0}, 4.0),
    ({"actual_time": 0.5}, 0.5),
    ({"actual_time": 0.0}, 0.0),
    ({}, 2.5),
])
def test_timed_motion_waits_by_default_from_service_acknowledgment(motion, clock, monkeypatch, reply, duration):
    node_class, module, method, params = motion
    hardware = Mock()
    getter = Mock(return_value=hardware)
    monkeypatch.setattr(module, "get_shared_hardware", getter)
    send = getattr(hardware, method)

    def acknowledge(**_kwargs):
        clock.now = 15.0
        return Result.ok(data=reply)

    send.side_effect = acknowledge
    node_params = {**params, "prepare_arm_control": False}
    records_time = module is not timed_arm_pose
    if records_time:
        node_params["actual_time_output_key"] = "planned_seconds"
    node = node_class("timed", "timed", "/", node_params)

    node.tick_once()
    if duration > 0:
        assert node.status == Status.RUNNING, node.feedback_message
        if records_time:
            assert Blackboard.get("planned_seconds") is None
        clock.now = 15.0 + duration - 0.125
        node.tick_once()
        assert node.status == Status.RUNNING, node.feedback_message
        clock.now = 15.0 + duration
        node.tick_once()
    assert node.status == Status.SUCCESS, node.feedback_message
    if records_time:
        assert Blackboard.get("planned_seconds") == duration
    getter.assert_called_once()
    send.assert_called_once()


def test_timed_skill_waits_by_default(motion, clock):
    node_class, module, method, params = motion
    hardware = Mock()
    send = getattr(hardware, method)
    send.return_value = Result.ok(data={"actual_time": 4.0})
    skill = getattr(module, node_class.__name__ + "Skill")(hardware)
    settings = getattr(module, node_class.__name__ + "Params")(
        **params, prepare_arm_control=False, timeout=1.0,
    )

    assert skill.initialize(settings).success
    assert skill.execute().success
    assert not skill.is_finished()
    clock.now += 2.0
    assert skill.execute().success
    assert not skill.is_finished()
    clock.now += 2.0
    assert skill.execute().success
    assert skill.is_finished()
    send.assert_called_once()


def test_timed_node_accepts_wait_override_from_blackboard(motion, monkeypatch):
    node_class, module, method, params = motion
    hardware = Mock()
    send = getattr(hardware, method)
    send.return_value = Result.ok(data={"actual_time": 4.0})
    monkeypatch.setattr(module, "get_shared_hardware", lambda: hardware)
    Blackboard.set("timed_wait", False)
    node = node_class("timed", "timed", "/", {
        **params, "prepare_arm_control": False,
        "wait_for_duration__board_key": "timed_wait",
    })

    node.tick_once()
    assert node.status == Status.SUCCESS
    send.assert_called_once()


@pytest.mark.parametrize("invalid", [None, True, -1.0, float("nan"), float("inf")])
def test_waiting_rejects_invalid_controller_duration_without_retry(motion, clock, monkeypatch, invalid):
    node_class, module, method, params = motion
    hardware = Mock()
    monkeypatch.setattr(module, "get_shared_hardware", lambda: hardware)
    send = getattr(hardware, method)
    send.return_value = Result.ok(data={"actual_time": invalid})
    node = node_class("timed", "timed", "/", {
        **params, "prepare_arm_control": False,
    })

    node.tick_once()
    assert node.status == Status.FAILURE
    assert "规划时长无效" in node.feedback_message
    assert node.update() == Status.FAILURE
    send.assert_called_once()


def test_stopping_timed_motion_cancels_only_the_wait(motion, clock, monkeypatch):
    node_class, module, method, params = motion
    hardware = Mock()
    monkeypatch.setattr(module, "get_shared_hardware", lambda: hardware)
    getattr(hardware, method).return_value = Result.ok(data={"actual_time": 3.0})
    node = node_class("timed", "timed", "/", {
        **params, "prepare_arm_control": False, "wait_for_duration": True,
    })

    node.tick_once()
    assert node.status == Status.RUNNING
    calls = list(hardware.mock_calls)
    node.stop(Status.INVALID)
    assert node._skill.is_finished()
    assert not node._skill.execute().success
    assert hardware.mock_calls == calls


def test_waiting_timed_motion_still_dry_runs_in_one_tick(motion, monkeypatch):
    node_class, module, _, params = motion
    getter = Mock(side_effect=AssertionError("dry run must not initialise hardware"))
    monkeypatch.setattr(module, "get_shared_hardware", getter)
    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    node = node_class("timed", "timed", "/", params)

    node.tick_once()
    assert node.status == Status.SUCCESS
    getter.assert_not_called()

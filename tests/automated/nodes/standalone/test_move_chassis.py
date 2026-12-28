"""Offline tests for the MoveChassis enable switch."""

from unittest.mock import Mock

from py_trees.blackboard import Blackboard
from py_trees.common import Status

from core.domain.result import Result
from orchestration.nodes import move_chassis


def test_disabled_navigation_skips_hardware_and_target_validation(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    hardware_factory = Mock()
    monkeypatch.setattr(move_chassis, "get_shared_hardware", hardware_factory)
    node = move_chassis.MoveChassis("nav", "nav", None, {"enable": False})

    node.tick_once()

    assert node.status == Status.SUCCESS
    assert "跳过" in node.feedback_message
    hardware_factory.assert_not_called()


def test_navigation_reads_enable_on_each_node_entry(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr(Blackboard, "storage", {})
    monkeypatch.setattr(Blackboard, "metadata", {})
    Blackboard.set("navigation_config", {"enable": False})
    hardware = Mock()
    hardware.get_chassis_control_mode.return_value = Result.ok(data={"mode": 0})
    hardware.move_chassis.return_value = Result.ok(data={"task_id": "task-1"})
    hardware.check_chassis_arrived.return_value = Result.ok(data={"arrived": True})
    hardware_factory = Mock(return_value=hardware)
    monkeypatch.setattr(move_chassis, "get_shared_hardware", hardware_factory)
    node = move_chassis.MoveChassis(
        "nav", "nav", None,
        {"enable": True, "enable__board_key": "navigation_config.enable",
         "mode": "map", "x": 1.0, "y": 2.0, "theta": 30.0},
    )

    node.tick_once()
    assert node.status == Status.SUCCESS
    hardware_factory.assert_not_called()

    Blackboard.set("navigation_config", {"enable": True})
    node.tick_once()

    assert node.status == Status.SUCCESS
    hardware_factory.assert_called_once_with()
    hardware.move_chassis.assert_called_once()
    assert Blackboard.get("chassis_task_id") == "task-1"
    assert Blackboard.get("chassis_arrived") is True

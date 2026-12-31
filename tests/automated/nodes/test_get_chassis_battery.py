"""底盘电量节点仅写入本次查询结果，跳过或失败时清除上一轮读数。"""

import time
from unittest.mock import Mock

import pytest
from py_trees.blackboard import Blackboard
from py_trees.common import Status

from core.domain.result import Result
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes import get_chassis_battery

pytestmark = pytest.mark.unit


@pytest.fixture
def hardware_factory(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    factory = Mock()
    monkeypatch.setattr(get_chassis_battery, "get_shared_hardware", factory)
    return factory


@pytest.mark.parametrize("name", ["GetChassisBattery", "get_chassis_battery"])
def test_discovery_and_dry_run(name, hardware_factory, monkeypatch):
    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    factory = BehaviorTreeFactory(blackboard_client=None)
    node = factory._create_node_instance(name, "获取底盘电量", None, {})
    assert isinstance(node, get_chassis_battery.GetChassisBattery)
    assert {p.name: p.default for p in node._manifest.params} == {"enable": True, "timeout": 10.0}
    assert [(o.name, o.default_key) for o in node._manifest.outputs] == [("chassis_battery", "chassis_battery")]
    Blackboard.set("chassis_battery", 12.0)
    node.tick_once()
    assert node.status == Status.SUCCESS
    hardware_factory.assert_not_called()
    assert Blackboard.get("chassis_battery") is None


def test_skip_clears_previous_reading_without_hardware(hardware_factory):
    Blackboard.set("chassis_battery", 12.0)
    node = get_chassis_battery.GetChassisBattery("battery", "电量", None, {"enable": False})
    node.tick_once()
    assert node.status == Status.SUCCESS
    hardware_factory.assert_not_called()
    assert Blackboard.get("chassis_battery") is None


def test_pending_then_new_reading_then_failure(hardware_factory):
    read = hardware_factory.return_value.get_chassis_battery
    read.return_value = Result.fail("等待", error_code="BATTERY_PENDING")
    Blackboard.set("chassis_battery", 12.0)
    node = get_chassis_battery.GetChassisBattery("battery", "电量", None, {})
    node.tick_once()
    assert node.status == Status.RUNNING
    assert Blackboard.get("chassis_battery") is None
    read.return_value = Result.ok(data={"percentage": 29, "received_at": time.monotonic()})
    node.tick_once()
    assert node.status == Status.SUCCESS
    assert Blackboard.get("chassis_battery") == 29.0
    assert isinstance(Blackboard.get("chassis_battery"), float)
    read.return_value = Result.fail("offline")
    node.tick_once()
    assert node.status == Status.FAILURE
    assert Blackboard.get("chassis_battery") is None


def test_timeout_from_blackboard(hardware_factory, monkeypatch):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hardware_factory.return_value.get_chassis_battery.return_value = Result.fail("等待", error_code="BATTERY_PENDING")
    Blackboard.set("config", {"timeout": 1.5})
    node = get_chassis_battery.GetChassisBattery("battery", "电量", None, {"timeout__board_key": "config.timeout"})
    node.tick_once()
    assert node.status == Status.RUNNING
    clock.return_value = 101.5
    node.tick_once()
    assert node.status == Status.FAILURE
    assert Blackboard.get("chassis_battery") is None


def test_initialization_failure_clears_previous_reading(hardware_factory):
    hardware_factory.side_effect = RuntimeError("offline")
    Blackboard.set("chassis_battery", 12.0)
    node = get_chassis_battery.GetChassisBattery("battery", "电量", None, {})
    node.tick_once()
    assert node.status == Status.FAILURE
    assert Blackboard.get("chassis_battery") is None

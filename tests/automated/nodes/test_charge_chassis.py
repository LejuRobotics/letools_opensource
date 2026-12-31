"""离线验证回充节点的流程阶段、等待退桩和资源释放。"""

import time
from unittest.mock import Mock

import pytest
from py_trees.blackboard import Blackboard
from py_trees.common import Status

from core.domain.result import Result
from core.interfaces.i_hardware import IHardware
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes import charge_chassis

pytestmark = pytest.mark.unit


def _battery(percentage=29.9):
    return Result.ok(data={"percentage": percentage, "received_at": time.monotonic()})


@pytest.fixture
def hardware_factory(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    for field in ("storage", "metadata", "clients"):
        monkeypatch.setattr(Blackboard, field, {})
    hardware = Mock(spec=IHardware)
    hardware.get_chassis_battery.side_effect = _battery
    hardware.get_chassis_control_mode.return_value = Result.ok(data={"mode": 0})
    hardware.set_chassis_control_mode.return_value = Result.ok(data={"mode": 1})
    hardware.prepare_chassis_charge.return_value = Result.ok()
    hardware.charge_chassis.return_value = Result.ok()
    hardware.check_chassis_charge.return_value = Result.ok(data={"charging": False})
    hardware.check_chassis_undock.return_value = Result.fail("等待反馈", error_code="UNDOCK_PENDING")
    hardware.close_chassis_charge.return_value = Result.ok()
    factory = Mock(return_value=hardware)
    monkeypatch.setattr(charge_chassis, "get_shared_hardware", factory)
    return factory


@pytest.fixture
def clock(monkeypatch):
    now = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", now)
    return now


def _undock(*, start=None, done=False):
    return Result.ok(data={
        "percentage": 100.0, "received_at": time.monotonic(),
        "undock_started_at": start, "undocked": done,
    })


@pytest.mark.parametrize("name", ["ChargeChassis", "charge_chassis"])
def test_discovery_and_dry_run(name, hardware_factory, monkeypatch):
    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    factory = BehaviorTreeFactory(blackboard_client=None)
    node = factory._create_node_instance(name, "回充", None, {})
    assert isinstance(node, charge_chassis.ChargeChassis)
    assert {p.name: p.default for p in node._manifest.params} == {
        "enable": True, "dock_timeout": 300.0, "undock_timeout": 300.0,
        "chassis_battery_low": 30.0,
    }
    assert [(o.name, o.type, o.default_key) for o in node._manifest.outputs] == [
        ("chassis_status", "string", "chassis_status"),
    ]
    Blackboard.set("chassis_status", "UNDOCKED")
    node.tick_once()
    assert node.status == Status.SUCCESS
    assert Blackboard.get("chassis_status") == "UNKNOWN"
    hardware_factory.assert_not_called()


@pytest.mark.parametrize("percentage,threshold", [
    (30.0, 30.0), (30.1, 30.0), (0.0, 0.0), (100.0, 100.0),
])
def test_charge_only_below_threshold_and_rereads_it_each_round(hardware_factory, percentage, threshold):
    hw = hardware_factory.return_value
    hw.get_chassis_battery.side_effect = lambda: _battery(percentage)
    Blackboard.set("config", {"threshold": threshold})
    node = charge_chassis.ChargeChassis("charge", "回充", None, {
        "chassis_battery_low__board_key": "config.threshold",
    })
    node.tick_once()
    assert node.status == Status.SUCCESS and Blackboard.get("chassis_status") == "NOT_REQUIRED"
    hw.get_chassis_battery.assert_called_once_with()
    hw.prepare_chassis_charge.assert_not_called()
    hw.get_chassis_control_mode.assert_not_called()
    hw.set_chassis_control_mode.assert_not_called()
    hw.charge_chassis.assert_not_called()
    hw.close_chassis_charge.assert_not_called()

    Blackboard.get("config")["threshold"] = 40.0
    hw.get_chassis_battery.side_effect = lambda: _battery(39.9)
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "DOCKING"
    assert hw.get_chassis_battery.call_count == 2
    hw.prepare_chassis_charge.assert_called_once_with(wait_for_undock=True)
    hw.charge_chassis.assert_called_once()


@pytest.mark.parametrize("threshold", [-0.1, 100.1, True, float("nan"), float("inf"), "invalid"])
def test_invalid_threshold_fails_before_battery_query(hardware_factory, threshold):
    node = charge_chassis.ChargeChassis("charge", "回充", None, {"chassis_battery_low": threshold})
    node.tick_once()
    assert node.status == Status.FAILURE and Blackboard.get("chassis_status") == "FAILED"
    assert not hardware_factory.return_value.mock_calls


@pytest.mark.parametrize("timeout", [False, True], ids=["fresh_low_battery", "no_new_reading"])
def test_wait_for_new_battery_before_preparing_charge(hardware_factory, clock, timeout):
    hw = hardware_factory.return_value
    hw.get_chassis_battery.side_effect = [
        Result.fail("等待电量", error_code="BATTERY_PENDING"),
        Result.ok(data={"percentage": 1.0, "received_at": 99.0}),
    ]
    Blackboard.set("chassis_status", "UNDOCKED")
    node = charge_chassis.ChargeChassis("charge", "回充", None, {"dock_timeout": 1.0})
    for now in (100.0, 109.0):
        clock.return_value = now
        node.tick_once()
        assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "UNKNOWN"
        hw.prepare_chassis_charge.assert_not_called()
        hw.get_chassis_control_mode.assert_not_called()
        hw.set_chassis_control_mode.assert_not_called()
        hw.charge_chassis.assert_not_called()

    hw.get_chassis_battery.side_effect = _battery
    clock.return_value = 110.0 if timeout else 109.5
    node.tick_once()
    if timeout:
        assert node.status == Status.FAILURE and Blackboard.get("chassis_status") == "FAILED"
        hw.prepare_chassis_charge.assert_not_called()
        hw.charge_chassis.assert_not_called()
        hw.close_chassis_charge.assert_not_called()
    else:
        assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "DOCKING"
        hw.prepare_chassis_charge.assert_called_once_with(wait_for_undock=True)
        hw.charge_chassis.assert_called_once()


def test_status_tracks_phases_and_waits_for_standstill(hardware_factory, clock):
    hw = hardware_factory.return_value
    node = charge_chassis.ChargeChassis("charge", "回充", None, {})
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "DOCKING"
    hw.prepare_chassis_charge.assert_called_once_with(wait_for_undock=True)
    hw.check_chassis_undock.assert_not_called()

    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    clock.return_value = 100.1
    node.tick_once()
    hw.check_chassis_charge.assert_called_once_with()
    clock.return_value = 100.2
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "CHARGING"
    hw.check_chassis_undock.assert_called_once_with()

    # 电量达到 100% 仍需等待底盘发出退桩信号。
    clock.return_value = 101.0
    hw.check_chassis_undock.return_value = _undock()
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "CHARGING"

    clock.return_value += 1
    started = clock.return_value
    hw.check_chassis_undock.return_value = _undock(start=started)
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == "UNDOCKING"
    hw.close_chassis_charge.assert_not_called()

    clock.return_value += 1
    hw.check_chassis_undock.return_value = _undock(start=started, done=True)
    node.tick_once()
    assert node.status == Status.SUCCESS and Blackboard.get("chassis_status") == "UNDOCKED"
    hw.get_chassis_battery.assert_called_once_with()
    hw.charge_chassis.assert_called_once()
    hw.set_chassis_control_mode.assert_not_called()
    hw.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("phase", ["CHARGING", "UNDOCKING"])
def test_feedback_gap_preserves_phase_until_ten_seconds(hardware_factory, clock, phase):
    hw = hardware_factory.return_value
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    hw.check_chassis_undock.return_value = _undock(start=clock.return_value if phase == "UNDOCKING" else None)
    node = charge_chassis.ChargeChassis("charge", "回充", None, {})
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == phase
    hw.check_chassis_undock.return_value = Result.fail("等待反馈", error_code="UNDOCK_PENDING")
    clock.return_value = 109.9
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == phase
    hw.close_chassis_charge.assert_not_called()
    clock.return_value = 110.0
    node.tick_once()
    assert node.status == Status.FAILURE and Blackboard.get("chassis_status") == "FAILED"
    hw.set_chassis_control_mode.assert_not_called()
    hw.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("phase", ["dock", "undock"])
def test_rereads_enable_and_timeouts_from_blackboard(hardware_factory, clock, phase):
    hw = hardware_factory.return_value
    Blackboard.set("config", {"enable": False})
    Blackboard.set("chassis_status", "UNDOCKED")
    node = charge_chassis.ChargeChassis("charge", "回充", None, {
        "enable__board_key": "config.enable",
        "dock_timeout__board_key": "config.dock",
        "undock_timeout__board_key": "config.undock",
    })
    node.tick_once()
    assert node.status == Status.SUCCESS and Blackboard.get("chassis_status") == "UNKNOWN"
    hardware_factory.assert_not_called()

    Blackboard.set("config", {"enable": True, "dock": 1.0, "undock": 2.0})
    if phase == "undock":
        hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
        hw.check_chassis_undock.return_value = _undock(start=clock.return_value)
    node.tick_once()
    assert node.status == Status.RUNNING
    clock.return_value += 1
    node.tick_once()
    if phase == "undock":
        assert node.status == Status.RUNNING
        clock.return_value += 1
        node.tick_once()
        hw.set_chassis_control_mode.assert_not_called()
    else:
        hw.set_chassis_control_mode.assert_called_once_with(mode=1)
    assert node.status == Status.FAILURE and Blackboard.get("chassis_status") == "FAILED"
    hw.close_chassis_charge.assert_called_once_with()


def test_rejected_request_clears_previous_status(hardware_factory):
    hw = hardware_factory.return_value
    hw.charge_chassis.return_value = Result.fail("拒绝回充")
    Blackboard.set("chassis_status", "UNDOCKED")
    node = charge_chassis.ChargeChassis("charge", "回充", None, {})
    node.tick_once()
    assert node.status == Status.FAILURE and "拒绝回充" in node.feedback_message
    assert Blackboard.get("chassis_status") == "FAILED"
    hw.check_chassis_charge.assert_not_called()
    hw.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("phase", ["DOCKING", "CHARGING", "UNDOCKING"])
def test_interruption_cancels_once(hardware_factory, clock, phase):
    hw = hardware_factory.return_value
    if phase != "DOCKING":
        hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    if phase == "UNDOCKING":
        hw.check_chassis_undock.return_value = _undock(start=clock.return_value)
    node = charge_chassis.ChargeChassis("charge", "回充", None, {})
    node.tick_once()
    assert node.status == Status.RUNNING and Blackboard.get("chassis_status") == phase
    node.stop(Status.INVALID)
    node.stop(Status.INVALID)
    assert Blackboard.get("chassis_status") == "FAILED"
    hw.close_chassis_charge.assert_called_once_with()
    if phase == "DOCKING":
        hw.set_chassis_control_mode.assert_called_once_with(mode=1)
    else:
        hw.set_chassis_control_mode.assert_not_called()

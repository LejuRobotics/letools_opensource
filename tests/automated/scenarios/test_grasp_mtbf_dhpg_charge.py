"""用实际搬箱循环与回充节点验证每轮放箱后的低电量处理。"""

import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from py_trees.behaviours import Success
from py_trees.blackboard import Blackboard, Client
from py_trees.common import Status

from core.domain.result import Result
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes.charge_chassis import ChargeChassis
from orchestration.nodes.control.run_if_blackboard import RunIfBlackboard
from orchestration.nodes.get_chassis_battery import GetChassisBattery
from orchestration.utils.blackboard_utils import apply_blackboard_data_from_json

pytestmark = pytest.mark.unit
_SCENARIO = Path(__file__).resolve().parents[3] / "orchestration/scenarios/grasp_mtbf_dhpg"


@pytest.fixture
def scene(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    for field in ("storage", "metadata", "clients"):
        monkeypatch.setattr(Blackboard, field, {})
    state = SimpleNamespace(now=100.0, soc=29.9, events=[], hardware=Mock(),
                            undock_started_at=None, undocked=False)
    monkeypatch.setattr(time, "monotonic", lambda: state.now)
    hw = state.hardware
    monkeypatch.setattr("orchestration.shared_hardware._shared_hardware", hw)

    def read_battery():
        state.events.append("battery")
        return Result.ok(data={"percentage": state.soc, "received_at": state.now})

    def read_undock():
        return Result.ok(data={
            "percentage": state.soc, "received_at": state.now,
            "undock_started_at": state.undock_started_at, "undocked": state.undocked,
        })

    hw.get_chassis_battery.side_effect = read_battery
    hw.get_chassis_control_mode.return_value = Result.ok(data={"mode": 0})
    hw.set_chassis_control_mode.return_value = Result.ok()
    hw.prepare_chassis_charge.return_value = hw.charge_chassis.return_value = Result.ok()
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": False})
    hw.close_chassis_charge.return_value = Result.ok()
    hw.check_chassis_undock.side_effect = read_undock

    board = Client(name="dhpg_charge")
    apply_blackboard_data_from_json(board, str(_SCENARIO / "board.json"))
    factory = BehaviorTreeFactory(board, enable_parallel_loading=False,
                                  subtree_json_path=str(_SCENARIO / "py_tree_child.json"))
    create = factory._create_node_instance

    def offline_leaf(name, label, namespace, params):
        if name in ("GetChassisBattery", "ChargeChassis"):
            return create(name, label, namespace, params)
        # 保留实际子树、循环和并行结构，搬箱动作仅记录执行顺序。
        node = Success(name=label)
        node.initialise = lambda: state.events.append(label)
        return node

    monkeypatch.setattr(factory, "_create_node_instance", offline_leaf)
    state.root = factory.load_tree_from_json(str(_SCENARIO / "py_tree.json")).root
    yield state
    # 回充和退桩共用一次反馈订阅。
    hw.start_chassis_undock_monitor.assert_not_called()
    hw.close_chassis_undock_monitor.assert_not_called()


def test_only_charge_node_after_reset(scene):
    reset, charge = scene.root.decorated.children[-2:]
    assert reset.name == "move_to_initial"
    assert isinstance(charge, ChargeChassis)
    assert charge.params["chassis_battery_low__board_key"] == "charge_config.low_battery_pct"
    assert not any(isinstance(n, (GetChassisBattery, RunIfBlackboard)) for n in scene.root.iterate())
    assert not Blackboard.exists("chassis_battery")
    assert "battery_timeout" not in Blackboard.get("charge_config")


def test_charge_once_after_placing_and_resume_only_after_undock(scene):
    root, hw = scene.root, scene.hardware
    root.tick_once()
    assert scene.events[-3:] == ["move_to_place_retreat", "move_to_initial", "battery"]
    hw.prepare_chassis_charge.assert_called_once_with(wait_for_undock=True)
    hw.charge_chassis.assert_called_once()
    hw.check_chassis_undock.assert_not_called()
    hw.get_chassis_battery.assert_called_once_with()
    assert Blackboard.get("chassis_status") == "DOCKING"
    assert root.status == Status.RUNNING and root.iterations == 0

    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    for count, percentage in enumerate((31.0, 80.0, 99.9, 100.0), start=1):
        scene.soc = percentage
        # 累计充电时间超过反馈超时，只要持续收到新帧就继续等待。
        scene.now += 6
        root.tick_once()
        assert root.status == Status.RUNNING and root.iterations == 0
        assert hw.check_chassis_undock.call_count == count
        assert Blackboard.get("chassis_status") == "CHARGING"
        # 充电过程中不重新触发电量查询，电量回升不提前结束本轮。
        hw.get_chassis_battery.assert_called_once_with()
        hw.close_chassis_charge.assert_not_called()

    scene.now += 1
    scene.undock_started_at = scene.now
    root.tick_once()
    assert root.status == Status.RUNNING and root.iterations == 0
    assert Blackboard.get("chassis_status") == "UNDOCKING"
    hw.close_chassis_charge.assert_not_called()

    scene.now += 1
    scene.undocked = True
    scene.soc = 99.9  # 离桩后电量回落，已确认退桩就可以继续。
    root.tick_once()
    assert root.status == Status.RUNNING and root.iterations == 1
    assert Blackboard.get("chassis_status") == "UNDOCKED"
    hw.prepare_chassis_charge.assert_called_once_with(wait_for_undock=True)
    hw.close_chassis_charge.assert_called_once_with()
    hw.set_chassis_control_mode.assert_not_called()
    assert scene.events.count("nav_to_pick") == scene.events.count("open_dhpg_for_place") == 1
    scene.now += 1
    scene.soc = 30.0
    root.tick_once()
    assert root.iterations == 2 and scene.events.count("nav_to_pick") == 2
    assert scene.events[-1] == "battery"
    assert hw.get_chassis_battery.call_count == 2
    assert Blackboard.get("chassis_status") == "NOT_REQUIRED"
    hw.charge_chassis.assert_called_once()


def test_threshold_is_strict_and_reread_each_round(scene):
    scene.soc = 30.0
    scene.root.tick_once()
    assert scene.root.iterations == 1
    assert Blackboard.get("chassis_status") == "NOT_REQUIRED"
    scene.hardware.charge_chassis.assert_not_called()
    scene.hardware.prepare_chassis_charge.assert_not_called()
    scene.hardware.get_chassis_control_mode.assert_not_called()
    Blackboard.get("charge_config")["low_battery_pct"] = 40.0
    scene.now += 1
    scene.root.tick_once()
    assert scene.root.iterations == 1 and scene.root.status == Status.RUNNING
    scene.hardware.charge_chassis.assert_called_once()
    scene.hardware.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    scene.soc = 35.0
    scene.now += 1
    scene.root.tick_once()
    assert scene.hardware.get_chassis_battery.call_count == 2
    assert Blackboard.get("chassis_status") == "CHARGING"


def test_rejected_charge_fails_round(scene):
    scene.hardware.charge_chassis.return_value = Result.fail("拒绝回充")
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.root.iterations == 0
    assert scene.events.count("nav_to_pick") == 1
    scene.hardware.check_chassis_charge.assert_not_called()
    scene.hardware.check_chassis_undock.assert_not_called()
    scene.hardware.close_chassis_charge.assert_called_once_with()


def test_dock_timeout_stops_navigation_and_fails_round(scene):
    Blackboard.get("charge_config")["dock_timeout"] = 4.0
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING
    scene.now += 4.1
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.root.iterations == 0
    assert scene.events.count("nav_to_pick") == 1
    scene.hardware.charge_chassis.assert_called_once()
    scene.hardware.check_chassis_undock.assert_not_called()
    scene.hardware.set_chassis_control_mode.assert_called_once_with(mode=1)
    scene.hardware.close_chassis_charge.assert_called_once_with()


def test_timeout_runs_from_undock_event_not_monitor_start_or_first_poll(scene):
    Blackboard.get("charge_config")["undock_timeout"] = 4.0
    scene.hardware.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    scene.root.tick_once()
    scene.now += 6
    scene.soc = 90.0
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING

    # 底盘开始退桩一秒后，上层首次读到退桩信号。
    scene.now += 2
    scene.soc = 100.0
    scene.undock_started_at = scene.now - 1
    scene.root.tick_once()
    scene.now += 2.5
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING and scene.root.iterations == 0
    scene.now += 0.6
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.events.count("nav_to_pick") == 1
    scene.hardware.charge_chassis.assert_called_once()
    scene.hardware.close_chassis_charge.assert_called_once_with()
    scene.hardware.set_chassis_control_mode.assert_not_called()


@pytest.mark.parametrize("exit_signal", [False, True], ids=["still_charging", "late_exit"])
def test_first_full_reading_limits_wait_even_with_fresh_feedback(scene, exit_signal):
    Blackboard.get("charge_config")["undock_timeout"] = 4.0
    hw = scene.hardware
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    scene.root.tick_once()

    # 首次满电后每秒都有新反馈。电量波动和较晚的退桩信号都不能延长时限。
    for elapsed, percentage in enumerate((100.0, 99.0, 100.0, 99.0)):
        scene.now += 1
        scene.soc = percentage
        if exit_signal and elapsed == 3:
            scene.undock_started_at = scene.now
        scene.root.tick_once()
        assert scene.root.status == Status.RUNNING and scene.root.iterations == 0
        expected = "UNDOCKING" if scene.undock_started_at is not None else "CHARGING"
        assert Blackboard.get("chassis_status") == expected

    scene.now += 1
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.root.iterations == 0
    assert Blackboard.get("chassis_status") == "FAILED"
    assert scene.events.count("nav_to_pick") == 1
    hw.charge_chassis.assert_called_once()
    hw.close_chassis_charge.assert_called_once_with()
    hw.set_chassis_control_mode.assert_not_called()


def test_bms_fault_during_undock_blocks_next_pick(scene):
    hw = scene.hardware
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    scene.root.tick_once()
    scene.now += 1
    scene.soc = 100.0
    scene.undock_started_at = scene.now
    scene.root.tick_once()
    assert Blackboard.get("chassis_status") == "UNDOCKING"

    hw.check_chassis_undock.side_effect = None
    hw.check_chassis_undock.return_value = Result.fail("BMS error_code=1")
    scene.now += 1
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.root.iterations == 0
    assert Blackboard.get("chassis_status") == "FAILED"
    assert scene.events.count("nav_to_pick") == 1
    hw.charge_chassis.assert_called_once()
    hw.close_chassis_charge.assert_called_once_with()
    hw.set_chassis_control_mode.assert_not_called()


def test_previous_undock_cannot_finish_this_round(scene):
    hw = scene.hardware
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    hw.check_chassis_undock.side_effect = None
    hw.check_chassis_undock.return_value = Result.ok(data={
        "percentage": 100.0, "received_at": scene.now - 1,
        "undock_started_at": scene.now - 2, "undocked": True,
    })
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.root.iterations == 0
    assert scene.events.count("nav_to_pick") == 1
    assert Blackboard.get("chassis_status") == "FAILED"
    hw.close_chassis_charge.assert_called_once_with()
    hw.set_chassis_control_mode.assert_not_called()


@pytest.mark.parametrize("pending", [False, True], ids=["repeated_full_reading", "no_feedback"])
def test_no_fresh_feedback_cannot_start_another_pick(scene, pending):
    scene.hardware.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    monitor = scene.hardware.check_chassis_undock
    monitor.side_effect = None
    if pending:
        monitor.return_value = Result.fail("等待底盘反馈", error_code="UNDOCK_PENDING")
    else:
        monitor.return_value = Result.ok(data={
            "percentage": 100.0, "received_at": scene.now,
            "undock_started_at": None, "undocked": False,
        })
    scene.root.tick_once()
    scene.now += 1
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING and scene.root.iterations == 0
    scene.now += 9.0
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE and scene.events.count("nav_to_pick") == 1
    scene.hardware.charge_chassis.assert_called_once()
    scene.hardware.close_chassis_charge.assert_called_once_with()
    scene.hardware.set_chassis_control_mode.assert_not_called()


def test_charge_with_navigation_disabled(scene):
    Blackboard.get("navigation_config")["enable"] = False
    scene.root.tick_once()
    scene.hardware.charge_chassis.assert_called_once()
    assert Blackboard.get("chassis_status") == "DOCKING"


@pytest.mark.parametrize("skip", ["dry_run", "charge_disabled"])
def test_skip_battery_and_charge(scene, skip, monkeypatch):
    Blackboard.set("chassis_battery", 1.0)
    if skip == "dry_run":
        monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    else:
        Blackboard.get("charge_config")["enable"] = False
    scene.root.tick_once()
    assert scene.root.iterations == 1
    assert Blackboard.get("chassis_battery") == 1.0
    assert Blackboard.get("chassis_status") == "UNKNOWN"
    assert not scene.hardware.mock_calls


def test_stop_requested_during_place_skips_docking(scene):
    def request_stop():
        Blackboard.set("mtbf_stop_requested", True)
        return Status.SUCCESS

    retreat = next(n for n in scene.root.iterate() if n.name == "move_to_place_retreat")
    retreat.update = request_stop
    scene.root.tick_once()
    assert scene.root.status == Status.SUCCESS and scene.root.iterations == 1
    assert scene.events[-1] == "move_to_initial"
    assert not scene.hardware.mock_calls


def test_stop_requested_while_waiting_for_battery_skips_docking(scene):
    hw = scene.hardware
    hw.get_chassis_battery.side_effect = None
    hw.get_chassis_battery.return_value = Result.fail("等待电量", error_code="BATTERY_PENDING")
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING and scene.root.iterations == 0
    Blackboard.set("mtbf_stop_requested", True)
    scene.now += 1
    scene.root.tick_once()
    assert scene.root.status == Status.SUCCESS and scene.root.iterations == 1
    assert not Blackboard.exists("chassis_battery")
    hw.get_chassis_battery.assert_called_once_with()
    hw.prepare_chassis_charge.assert_not_called()
    hw.charge_chassis.assert_not_called()


def test_stop_requested_after_battery_read_skips_new_charge(scene):
    # 模拟低电量读数到达后、回充预检开始前收到停止请求。
    def read_and_stop():
        Blackboard.set("mtbf_stop_requested", True)
        return Result.ok(data={"percentage": scene.soc, "received_at": scene.now})

    hw = scene.hardware
    hw.get_chassis_battery.side_effect = read_and_stop
    scene.root.tick_once()
    assert scene.root.status == Status.SUCCESS and scene.root.iterations == 1
    hw.get_chassis_battery.assert_called_once_with()
    hw.prepare_chassis_charge.assert_not_called()
    hw.charge_chassis.assert_not_called()
    hw.set_chassis_control_mode.assert_not_called()


def test_stop_during_charge_preflight_releases_session_without_taking_control(scene):
    def prepare(*, wait_for_undock):
        assert wait_for_undock is True
        Blackboard.set("mtbf_stop_requested", True)
        return Result.ok()

    hw = scene.hardware
    hw.prepare_chassis_charge.side_effect = prepare
    scene.root.tick_once()
    assert scene.root.status == Status.SUCCESS and scene.root.iterations == 1
    assert Blackboard.get("chassis_status") == "UNKNOWN"
    hw.get_chassis_control_mode.assert_not_called()
    hw.set_chassis_control_mode.assert_not_called()
    hw.charge_chassis.assert_not_called()
    hw.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("restore_ok", [True, False])
def test_stop_during_mode_switch_returns_control_and_reports_restore_failure(scene, restore_ok):
    def switch(mode):
        if mode == 0:
            Blackboard.set("mtbf_stop_requested", True)
        elif not restore_ok:
            return Result.fail("交还控制权失败")
        return Result.ok(data={"mode": mode})

    hw = scene.hardware
    hw.get_chassis_control_mode.return_value = Result.ok(data={"mode": 1})
    hw.set_chassis_control_mode.side_effect = switch
    scene.root.tick_once()
    assert scene.root.status == (Status.SUCCESS if restore_ok else Status.FAILURE)
    assert Blackboard.get("chassis_status") == ("UNKNOWN" if restore_ok else "FAILED")
    assert hw.set_chassis_control_mode.call_args_list == [call(mode=0), call(mode=1)]
    hw.charge_chassis.assert_not_called()
    hw.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("phase", ["DOCKING", "CHARGING", "UNDOCKING"])
def test_normal_stop_waits_until_undocked_without_new_pick(scene, phase):
    hw = scene.hardware
    scene.root.tick_once()
    if phase == "DOCKING":
        Blackboard.set("mtbf_stop_requested", True)
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    scene.now += 1
    scene.root.tick_once()
    assert Blackboard.get("chassis_status") == "CHARGING"
    if phase == "CHARGING":
        Blackboard.set("mtbf_stop_requested", True)
    scene.now += 1
    scene.soc = 100.0
    scene.undock_started_at = scene.now
    scene.root.tick_once()
    if phase == "UNDOCKING":
        Blackboard.set("mtbf_stop_requested", True)
    scene.now += 1
    scene.root.tick_once()
    assert Blackboard.get("chassis_status") == "UNDOCKING"
    assert scene.root.status == Status.RUNNING and scene.root.iterations == 0
    hw.close_chassis_charge.assert_not_called()

    scene.undocked = True
    scene.now += 1
    scene.root.tick_once()
    assert scene.root.status == Status.SUCCESS and scene.root.iterations == 1
    assert scene.events.count("nav_to_pick") == 1
    assert Blackboard.get("chassis_status") == "UNDOCKED"
    hw.charge_chassis.assert_called_once()
    hw.close_chassis_charge.assert_called_once_with()
    hw.set_chassis_control_mode.assert_not_called()


def test_waiting_for_battery_obeys_own_timeout(scene):
    Blackboard.get("charge_config")["dock_timeout"] = 1.0
    hw = scene.hardware
    hw.get_chassis_battery.side_effect = None
    hw.get_chassis_battery.return_value = Result.fail("等待新帧", error_code="BATTERY_PENDING")
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING
    scene.now += 9.9
    scene.root.tick_once()
    assert scene.root.status == Status.RUNNING
    assert Blackboard.get("chassis_status") == "UNKNOWN"
    scene.now += 0.1
    scene.root.tick_once()
    assert scene.root.status == Status.FAILURE
    assert Blackboard.get("chassis_status") == "FAILED"
    assert not Blackboard.exists("chassis_battery")
    hw.prepare_chassis_charge.assert_not_called()


@pytest.mark.parametrize("phase", ["docking", "charging", "undocking"])
def test_tree_interruption_only_stops_navigation_before_docking(scene, phase):
    hw = scene.hardware
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": phase != "docking"})
    scene.root.tick_once()
    if phase == "undocking":
        scene.now += 1
        scene.soc = 100.0
        scene.undock_started_at = scene.now
        scene.root.tick_once()
    assert scene.root.status == Status.RUNNING and scene.root.iterations == 0
    hw.close_chassis_charge.assert_not_called()
    scene.root.stop(Status.INVALID)
    assert Blackboard.get("chassis_status") == "FAILED"
    assert scene.events.count("nav_to_pick") == 1
    hw.charge_chassis.assert_called_once()
    hw.close_chassis_charge.assert_called_once_with()
    if phase == "docking":
        hw.set_chassis_control_mode.assert_called_once_with(mode=1)
    else:
        hw.set_chassis_control_mode.assert_not_called()

"""回充流程只使用模拟的 IHardware 和单调时钟。"""

import inspect
import time
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from unittest.mock import ANY, Mock, call

import pytest

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.motion.charge_chassis import ChargeChassisParams, ChargeChassisSkill

pytestmark = pytest.mark.unit


@pytest.fixture
def hardware():
    hw = Mock(spec=IHardware)
    hw.get_chassis_battery.side_effect = lambda: Result.ok(data={
        "percentage": 29.9, "received_at": time.monotonic(),
    })
    hw.prepare_chassis_charge.return_value = Result.ok()
    hw.get_chassis_control_mode.return_value = Result.ok(data={"mode": 0})
    hw.set_chassis_control_mode.side_effect = lambda mode: Result.ok(data={"mode": mode})
    hw.charge_chassis.return_value = Result.ok()
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": False})
    hw.close_chassis_charge.return_value = Result.ok()
    return hw


@pytest.mark.parametrize("params", [
    SkillParams(), ChargeChassisParams(enable=1), ChargeChassisParams(dock_timeout=False),
    ChargeChassisParams(dock_timeout=float("inf")), ChargeChassisParams(dock_timeout=0),
    ChargeChassisParams(undock_timeout=float("nan")), ChargeChassisParams(undock_timeout=-1),
    ChargeChassisParams(chassis_battery_low=True), ChargeChassisParams(chassis_battery_low=-0.01),
    ChargeChassisParams(chassis_battery_low=100.1), ChargeChassisParams(chassis_battery_low=float("nan")),
])
def test_invalid_params_never_access_hardware(hardware, params):
    skill = ChargeChassisSkill(hardware)
    assert not skill.initialize(params).success
    assert not skill.execute().success
    assert not hardware.mock_calls


def test_charge_inputs_include_percentage_threshold():
    assert list(inspect.signature(ChargeChassisParams).parameters) == [
        "enable", "dock_timeout", "undock_timeout", "chassis_battery_low",
    ]
    assert ChargeChassisParams().chassis_battery_low == 30.0


def test_disabled_charge_never_touches_hardware(hardware):
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams(enable=False)).success
    assert skill.start().success and skill.execute().success and skill.is_finished()
    assert skill.execute().data == {"chassis_status": "UNKNOWN"}
    assert not hardware.mock_calls


def test_wait_for_new_reading_then_skip_only_this_round(hardware, monkeypatch):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hardware.get_chassis_battery.side_effect = [
        Result.ok(data={"percentage": 0.0, "received_at": 99.5}),
        Result.fail("等待新帧", error_code="BATTERY_PENDING"),
        Result.ok(data={"percentage": 30.0, "received_at": 101.0}),
        Result.ok(data={"percentage": 29.99, "received_at": 102.0}),
    ]
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    assert skill.start().data == {"chassis_status": "UNKNOWN"}
    assert not skill.initialize(ChargeChassisParams()).success
    assert skill.execute().success and not skill.is_finished()
    clock.return_value = 101.0
    skipped = skill.execute()
    assert skipped.success and skipped.data == {"chassis_status": "NOT_REQUIRED"}
    assert skill.is_finished() and skill.start() is skipped and skill.execute() is skipped
    assert hardware.mock_calls == [call.get_chassis_battery()] * 3

    clock.return_value = 102.0
    assert skill.initialize(ChargeChassisParams()).success
    assert skill.execute().data == {"chassis_status": "DOCKING"}
    assert hardware.get_chassis_battery.call_count == 4
    hardware.charge_chassis.assert_called_once()
    assert skill.cancel().success


@pytest.mark.parametrize("reading", [
    Result.fail("传感器离线", error_code="OFFLINE"), RuntimeError("offline"),
    Result.ok(data={"percentage": float("nan"), "received_at": 100}),
])
def test_battery_errors_do_not_start_charge(hardware, reading):
    hardware.get_chassis_battery.side_effect = [reading]
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    result = skill.execute()
    assert not result.success and result.data == {"chassis_status": "FAILED"}
    assert skill.is_finished() and skill.execute() is result
    assert hardware.mock_calls == [call.get_chassis_battery()]


def test_cancel_while_waiting_for_battery_does_not_take_control(hardware):
    hardware.get_chassis_battery.side_effect = [Result.fail("等待电量", error_code="BATTERY_PENDING")]
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    assert skill.execute().success and not skill.is_finished()
    assert skill.cancel().success
    assert not skill.execute().success and skill.is_finished()
    assert hardware.mock_calls == [call.get_chassis_battery()]


def test_start_once_poll_until_confirmed_and_keep_navigation(hardware, monkeypatch):
    now = [10.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    hardware.get_chassis_control_mode.return_value = Result.ok(data={"mode": 1})
    skill = ChargeChassisSkill(hardware)
    params = ChargeChassisParams()
    assert skill.initialize(params).success
    assert skill.start().data == {"chassis_status": "DOCKING"}
    assert skill.start().success
    assert not skill.initialize(params).success
    assert hardware.mock_calls == [
        call.get_chassis_battery(), call.prepare_chassis_charge(wait_for_undock=True),
        call.get_chassis_control_mode(),
        call.set_chassis_control_mode(mode=0), call.charge_chassis(cancelled=ANY),
    ]
    assert skill.execute().data == {"chassis_status": "DOCKING"}
    hardware.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    hardware.check_chassis_undock.return_value = Result.fail("等待反馈", error_code="UNDOCK_PENDING")
    now[0] += 0.1
    assert skill.execute().success and not skill.is_finished()
    hardware.check_chassis_charge.assert_called_once_with()
    now[0] += 0.5
    assert skill.execute().data == {"chassis_status": "CHARGING"} and not skill.is_finished()
    hardware.close_chassis_charge.assert_not_called()
    now[0] += 1
    hardware.check_chassis_undock.return_value = Result.ok(data={
        "percentage": 99.0, "received_at": now[0],
        "undock_started_at": now[0] - 0.1, "undocked": True,
    })
    done = skill.execute()
    assert done.success and done.data == {"chassis_status": "UNDOCKED"} and skill.is_finished()
    assert skill.execute() is done and skill.cancel().success
    hardware.charge_chassis.assert_called_once()
    hardware.set_chassis_control_mode.assert_called_once_with(mode=0)
    hardware.close_chassis_charge.assert_called_once_with()


def test_preflight_failure_does_not_take_over_another_session(hardware):
    hardware.prepare_chassis_charge.return_value = Result.fail("busy")
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    assert not skill.execute().success and skill.is_finished()
    assert not skill.start().success
    assert hardware.mock_calls == [call.get_chassis_battery(), call.prepare_chassis_charge(wait_for_undock=True)]


@pytest.mark.parametrize("mode", [2, None, False, "0"])
def test_unknown_mode_must_not_submit_charge(hardware, mode):
    hardware.get_chassis_control_mode.return_value = Result.ok(data={"mode": mode})
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    assert not skill.execute().success
    hardware.set_chassis_control_mode.assert_not_called()
    hardware.charge_chassis.assert_not_called()
    hardware.close_chassis_charge.assert_called_once_with()


def test_timeout_precedes_next_poll_and_cannot_resubmit(hardware, monkeypatch):
    now = [0.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams(dock_timeout=0.1)).success
    assert skill.execute().success
    now[0] = 0.1
    result = skill.execute()
    assert not result.success and "超时" in result.message
    assert result.data == {"chassis_status": "FAILED"}
    assert skill.is_finished() and skill.execute() is result
    assert skill.cancel().success
    hardware.set_chassis_control_mode.assert_called_once_with(mode=1)
    hardware.charge_chassis.assert_called_once()
    hardware.check_chassis_charge.assert_called_once_with()
    hardware.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("checked", [
    Result.fail("broken"), Result.ok(data={"charging": 1}), Result.ok(),
    Result.ok(data={"success": False, "charging": True}), RuntimeError("offline"),
])
def test_bad_feedback_terminates_once_and_reports_stop_error(hardware, checked):
    hardware.check_chassis_charge.side_effect = [checked]
    hardware.set_chassis_control_mode.side_effect = [Result.fail("stop failed")]
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    result = skill.execute()
    assert not result.success and "stop failed" in result.message
    assert skill.is_finished() and not skill.cancel().success
    hardware.set_chassis_control_mode.assert_called_once_with(mode=1)
    hardware.close_chassis_charge.assert_called_once_with()


def test_ambiguous_submission_and_interrupted_wait_do_not_retry(hardware):
    skill = ChargeChassisSkill(hardware)
    hardware.charge_chassis.side_effect = [Result.fail("lost", data={"uncertain": True}), Result.ok()]
    assert skill.initialize(ChargeChassisParams()).success
    assert not skill.start().success and not skill.execute().success
    hardware.charge_chassis.assert_called_once()
    hardware.set_chassis_control_mode.assert_called_once_with(mode=1)
    assert skill.initialize(ChargeChassisParams()).success
    hardware.check_chassis_charge.side_effect = KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt):
        skill.execute()
    assert skill.is_finished() and not skill.execute().success
    assert hardware.close_chassis_charge.call_count == 2
    assert hardware.set_chassis_control_mode.call_args_list == [call(mode=1)] * 2


def test_missing_mode_readback_cannot_authorize_charge(hardware):
    hardware.get_chassis_control_mode.side_effect = [Result.ok(data={"mode": 1}), Result.fail("offline")]
    hardware.set_chassis_control_mode.side_effect = [
        Result.ok(data={"mode": 0, "state_after": None}), Result.ok(data={"mode": 1}),
    ]
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    assert not skill.execute().success
    hardware.charge_chassis.assert_not_called()
    assert hardware.set_chassis_control_mode.call_args_list == [call(mode=0), call(mode=1)]
    hardware.close_chassis_charge.assert_called_once_with()


def test_cancel_during_preflight_never_switches_or_submits(hardware):
    skill = ChargeChassisSkill(hardware)
    assert skill.initialize(ChargeChassisParams()).success
    started = Event()

    def wait_for_cancel(*, wait_for_undock):
        assert wait_for_undock is True
        started.set()
        assert skill._cancelled.wait(2)
        return Result.ok()

    hardware.prepare_chassis_charge.side_effect = wait_for_cancel
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(skill.execute)
        assert started.wait(2)
        assert skill.cancel().success
        assert not pending.result().success
    hardware.get_chassis_control_mode.assert_not_called()
    hardware.charge_chassis.assert_not_called()
    hardware.close_chassis_charge.assert_called_once_with()

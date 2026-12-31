"""用模拟硬件验证从回充到自动退桩的完整流程。"""

import time
from unittest.mock import ANY, Mock, call

import pytest

from core.domain.result import Result
from core.interfaces.i_hardware import IHardware
from skills.motion.charge_chassis import ChargeChassisParams, ChargeChassisSkill

pytestmark = pytest.mark.unit


@pytest.fixture
def monitor(monkeypatch):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hw = Mock(spec=IHardware)
    hw.get_chassis_battery.side_effect = lambda: Result.ok(data={
        "percentage": 29.9, "received_at": time.monotonic(),
    })
    hw.prepare_chassis_charge.return_value = Result.ok()
    hw.get_chassis_control_mode.return_value = Result.ok(data={"mode": 0})
    hw.charge_chassis.return_value = Result.ok()
    hw.check_chassis_charge.return_value = Result.ok(data={"charging": True})
    hw.close_chassis_charge.return_value = Result.ok()
    hw.check_chassis_undock.return_value = Result.fail("等待反馈", error_code="UNDOCK_PENDING")
    yield ChargeChassisSkill(hw), hw, clock
    hw.set_chassis_control_mode.assert_not_called()


def snapshot(stamp=100.0, start=None, undocked=False, pct=100.0):
    return Result.ok(data={"percentage": pct, "received_at": stamp,
                           "undock_started_at": start, "undocked": undocked})


@pytest.mark.parametrize("params", [
    {"undock_timeout": 0}, {"undock_timeout": True}, {"undock_timeout": float("inf")},
])
def test_invalid_wait_settings_do_not_open_monitor(monitor, params):
    skill, hw, _ = monitor
    assert not skill.initialize(ChargeChassisParams(**params)).success
    assert not skill.execute().success
    assert not hw.mock_calls


def test_feedback_received_between_submission_and_confirmation_is_valid(monitor):
    skill, hw, clock = monitor
    assert skill.initialize(ChargeChassisParams()).success
    assert skill.start().success
    clock.return_value = 101.0
    hw.check_chassis_undock.return_value = snapshot(100.5, pct=32)
    progress = skill.execute()
    assert progress.success and progress.data == {"chassis_status": "CHARGING"}
    assert skill.charging_confirmed and not skill.is_finished()
    assert skill.cancel().success
    hw.close_chassis_charge.assert_called_once_with()


def test_undock_timeout_precedes_next_poll(monitor):
    skill, hw, clock = monitor
    assert skill.initialize(ChargeChassisParams(undock_timeout=0.125)).success
    hw.check_chassis_undock.return_value = snapshot(100, 100)
    assert skill.execute().success and not skill.is_finished()
    clock.return_value = 100.125
    result = skill.execute()
    assert not result.success and "退桩超时" in result.message
    assert result.data == {"chassis_status": "FAILED"}
    hw.check_chassis_undock.assert_called_once_with()
    hw.close_chassis_charge.assert_called_once_with()


def test_full_between_polls_starts_timeout_even_if_percentage_has_fallen(monitor):
    skill, hw, clock = monitor
    assert skill.initialize(ChargeChassisParams(undock_timeout=2)).success
    assert skill.start().success
    clock.return_value = 101
    reading = snapshot(101, pct=99)
    reading.data["full_at"] = 100.5
    hw.check_chassis_undock.return_value = reading
    assert skill.execute().data == {"chassis_status": "CHARGING"}
    clock.return_value = 102
    hw.check_chassis_undock.return_value = snapshot(102, 102, pct=99)
    assert skill.execute().data == {"chassis_status": "UNDOCKING"}
    clock.return_value = 102.5
    result = skill.execute()
    assert not result.success and "退桩超时" in result.message
    hw.close_chassis_charge.assert_called_once_with()


def test_charge_unbounded_and_departure_immediately_completes(monitor):
    skill, hw, clock = monitor
    assert skill.initialize(ChargeChassisParams()).success
    charging_samples = range(100, 500, 5)
    for stamp in charging_samples:
        clock.return_value = stamp
        hw.check_chassis_undock.return_value = snapshot(stamp, pct=99.9)
        assert skill.execute().success and not skill.is_finished()
    clock.return_value = 500
    # 多路消息先后到达，退桩事件可能比另一路的接收时刻稍晚。
    hw.check_chassis_undock.return_value = snapshot(499.9, 500)
    assert skill.execute().data == {"chassis_status": "UNDOCKING"} and not skill.is_finished()
    clock.return_value = 501
    hw.check_chassis_undock.return_value = snapshot(501, 500, True, pct=99)
    done = skill.execute()
    assert done.success and done.data == {"chassis_status": "UNDOCKED"} and skill.is_finished()
    assert skill.execute() is done and skill.cancel().success
    assert hw.mock_calls == [
        call.get_chassis_battery(), call.prepare_chassis_charge(wait_for_undock=True),
        call.get_chassis_control_mode(),
        call.charge_chassis(cancelled=ANY), call.check_chassis_charge(),
        *[call.check_chassis_undock()] * (len(charging_samples) + 2),
        call.close_chassis_charge(),
    ]


@pytest.mark.parametrize("restart", [None, 101])
def test_status_changes_cannot_extend_departure_timeout(monitor, restart):
    skill, hw, clock = monitor
    assert skill.initialize(ChargeChassisParams(undock_timeout=2)).success
    hw.check_chassis_undock.side_effect = [snapshot(100, 100), snapshot(101, restart), snapshot(102, 101, True)]
    assert skill.execute().success and not skill.is_finished()
    clock.return_value = 101
    assert skill.execute().success and not skill.is_finished()
    clock.return_value = 102
    result = skill.execute()
    assert not result.success and "退桩超时" in result.message
    assert result.data == {"chassis_status": "FAILED"}
    assert skill.is_finished() and skill.execute() is result
    hw.close_chassis_charge.assert_called_once_with()


@pytest.mark.parametrize("invalid", [
    snapshot(100, 100, 1), snapshot(100, None, True), snapshot(100, 101, True),
    snapshot(99, 99, True), snapshot(101, 100, True), snapshot(pct=float("nan")),
    Result.ok(), Result.fail("offline"), RuntimeError("lost"),
])
def test_invalid_sample_or_error_is_terminal(monitor, invalid):
    skill, hw, _ = monitor
    assert skill.initialize(ChargeChassisParams()).success
    hw.check_chassis_undock.side_effect = [invalid]
    result = skill.execute()
    assert not result.success and skill.is_finished() and skill.execute() is result
    hw.close_chassis_charge.assert_called_once_with()


def test_stale_undocked_cannot_complete_after_pause(monitor):
    skill, hw, clock = monitor
    assert skill.initialize(ChargeChassisParams()).success
    assert skill.execute().success and not skill.is_finished()
    clock.return_value = 112
    hw.check_chassis_undock.return_value = snapshot(102, 101, True)
    result = skill.execute()
    assert not result.success and "反馈" in result.message
    hw.close_chassis_charge.assert_called_once_with()


def test_busy_monitor_not_closed_and_cancel_idempotent(monitor):
    skill, hw, _ = monitor
    hw.prepare_chassis_charge.side_effect = [Result.fail("busy"), Result.ok()]
    params = ChargeChassisParams()
    assert skill.initialize(params).success
    assert not skill.execute().success and skill.is_finished()
    assert skill.cancel().success
    hw.close_chassis_charge.assert_not_called()
    assert skill.initialize(params).success
    assert skill.execute().success and not skill.is_finished()
    assert not skill.initialize(params).success
    assert skill.cancel().success and skill.cancel().success
    assert not skill.execute().success and skill.is_finished()
    hw.close_chassis_charge.assert_called_once_with()


def test_interrupt_and_cleanup_error(monitor):
    skill, hw, _ = monitor
    assert skill.initialize(ChargeChassisParams()).success
    hw.check_chassis_undock.side_effect = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        skill.execute()
    assert skill.is_finished() and not skill.execute().success
    hw.close_chassis_charge.assert_called_once_with()
    assert skill.initialize(ChargeChassisParams()).success
    hw.check_chassis_undock.side_effect = [snapshot(100, 100, True)]
    hw.close_chassis_charge.side_effect = RuntimeError("cleanup failed")
    result = skill.execute()
    assert not result.success and "cleanup failed" in result.message
    assert not skill.cancel().success
    assert hw.close_chassis_charge.call_count == 2

"""底盘电量查询只接受本轮的新反馈，不发送运动指令。"""

import inspect
import time
from unittest.mock import Mock

import pytest

from core.domain.result import Result
from core.interfaces.i_hardware import IHardware
from skills.state.get_chassis_battery import GetChassisBatteryParams, GetChassisBatterySkill

pytestmark = pytest.mark.unit


@pytest.fixture
def battery(monkeypatch):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hardware = Mock(spec=IHardware)
    return GetChassisBatterySkill(hardware), hardware.get_chassis_battery, clock


def sample(pct, stamp):
    return Result.ok(data={"percentage": pct, "received_at": stamp})


@pytest.mark.parametrize("values", [
    {"enable": 1}, {"enable": "false"}, {"timeout": False}, {"timeout": 0},
    {"timeout": -1}, {"timeout": float("nan")}, {"timeout": float("inf")},
])
def test_invalid_params_block_read(battery, values):
    skill, read, _ = battery
    assert not skill.initialize(GetChassisBatteryParams(**values)).success
    assert not skill.execute().success
    read.assert_not_called()


def test_params_expose_only_enable_and_timeout():
    assert list(inspect.signature(GetChassisBatteryParams).parameters) == ["enable", "timeout"]
    params = GetChassisBatteryParams()
    assert params.enable is True and params.timeout == 10.0
    assert params.skill_name == "get_chassis_battery"


def test_disabled_skips_hardware(battery):
    skill, read, _ = battery
    assert skill.initialize(GetChassisBatteryParams(enable=False)).success
    done = skill.execute()
    assert done.success and skill.is_finished()
    assert done.data == {"chassis_battery": None}
    read.assert_not_called()


@pytest.mark.parametrize("pct", [0, 29.99, 100])
def test_returns_only_float_percentage(battery, pct):
    skill, read, _ = battery
    assert skill.initialize(GetChassisBatteryParams()).success
    read.return_value = sample(pct, 100)
    result = skill.execute()
    assert result.success and skill.is_finished()
    assert result.data == {"chassis_battery": pct}
    assert isinstance(result.data["chassis_battery"], float)


def test_each_round_requires_a_new_sample(battery):
    skill, read, clock = battery
    params = GetChassisBatteryParams()
    assert skill.initialize(params).success
    read.side_effect = [Result.fail("waiting", error_code="BATTERY_PENDING"),
                        sample(100, 99), sample(29.99, 100), sample(29.99, 100), sample(30, 101)]
    for _ in range(2):
        assert skill.execute().success and not skill.is_finished()
    done = skill.execute()
    assert done.data == {"chassis_battery": 29.99}
    assert skill.is_finished() and skill.execute() is done
    clock.return_value = 101
    assert skill.initialize(params).success
    assert skill.execute().success and not skill.is_finished()
    assert skill.execute().data == {"chassis_battery": 30.0}
    assert skill.is_finished()


def test_cancel_stops_polling(battery):
    skill, read, _ = battery
    assert skill.initialize(GetChassisBatteryParams()).success
    read.return_value = Result.fail("waiting", error_code="BATTERY_PENDING")
    assert skill.execute().success and not skill.is_finished()
    assert skill.cancel().success and skill.is_finished()
    assert not skill.execute().success
    read.assert_called_once_with()


@pytest.mark.parametrize("stale", [sample(100, 99), Result.fail("waiting", error_code="BATTERY_PENDING")])
def test_no_fresh_reading_times_out(battery, stale):
    skill, read, clock = battery
    assert skill.initialize(GetChassisBatteryParams(timeout=1)).success
    read.return_value = stale
    assert skill.execute().success and not skill.is_finished()
    clock.return_value = 101
    assert not skill.execute().success and skill.is_finished()
    read.assert_called_once_with()


@pytest.mark.parametrize("result", [
    Result.ok(), Result.fail("offline"), RuntimeError("offline"),
    sample(True, 100), sample(-1, 100), sample(101, 100), sample(float("nan"), 100),
    sample(100, float("nan")), sample(100, 101),
])
def test_bad_feedback_is_terminal(battery, result):
    skill, read, _ = battery
    assert skill.initialize(GetChassisBatteryParams()).success
    read.side_effect = [result]
    assert not skill.execute().success and skill.is_finished()
    assert not skill.execute().success
    read.assert_called_once_with()

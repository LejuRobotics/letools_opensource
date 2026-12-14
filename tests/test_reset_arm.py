"""手臂复位技能的离线顺序与失败回归。"""

from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from core.domain.result import Result
from skills.atomic.refactored_sdk import reset_arm


@pytest.fixture
def reset(monkeypatch):
    hardware = Mock(spec=["set_arm_control_mode"])
    sleep = Mock()
    calls = Mock()
    calls.attach_mock(hardware.set_arm_control_mode, "mode")
    calls.attach_mock(sleep, "wait")
    monkeypatch.setattr(reset_arm, "time", SimpleNamespace(sleep=sleep))
    return hardware, calls, reset_arm.ResetArmSkill(hardware)


@pytest.mark.parametrize("invalid", [None, False, True, 0, -1, float("nan"), float("inf"), "invalid"])
def test_requires_positive_wait_before_any_request(reset, invalid):
    _, calls, skill = reset
    assert not skill.initialize(reset_arm.ResetArmParams(reset_wait_sec=invalid)).success
    assert not skill.execute().success
    assert calls.mock_calls == []


def test_switches_to_mode_one_then_waits_and_switches_to_two_once(reset):
    hardware, calls, skill = reset
    final = Result.ok("mode 2 accepted")
    hardware.set_arm_control_mode.side_effect = [Result.ok(), final]
    assert skill.initialize(reset_arm.ResetArmParams(reset_wait_sec=1.25)).success
    assert not skill.is_finished()
    assert skill.execute() is final
    assert skill.execute() is final
    assert skill.is_finished()
    assert calls.mock_calls == [call.mode(1), call.wait(1.25), call.mode(2)]


@pytest.mark.parametrize("rejected_mode", [1, 2])
def test_caches_mode_rejection_and_does_not_retry(reset, rejected_mode):
    hardware, calls, skill = reset
    failure = Result.fail("mode rejected")
    hardware.set_arm_control_mode.side_effect = lambda mode: failure if mode == rejected_mode else Result.ok()
    assert skill.initialize(reset_arm.ResetArmParams(reset_wait_sec=0.5)).success
    assert skill.execute() is failure
    assert skill.execute() is failure
    assert skill.is_finished()
    expected = [call.mode(1)]
    if rejected_mode == 2:
        expected.extend([call.wait(0.5), call.mode(2)])
    assert calls.mock_calls == expected

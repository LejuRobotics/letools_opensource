"""验证轮式控制准备与复位顺序，不连接 ROS 或机器人。"""

import sys
from unittest.mock import Mock, call

import pytest

from adapters.hardware.leju_wheeled import hardware_setup as setup
from core.domain.enums import MPCControlMode


pytestmark = pytest.mark.unit


@pytest.fixture
def hardware(monkeypatch):
    monkeypatch.setattr(setup, "time", Mock())
    monkeypatch.setattr(setup, "get_logger", Mock())
    return Mock()


def test_adapter_arm_sequence_and_reset_fallback(hardware):
    setup.adapter_setup(hardware, need_arm=True, need_focus_ee=True)
    hardware.arm_reset.return_value.success = False
    setup.adapter_teardown(hardware, need_arm=True)
    assert hardware.method_calls == [
        call.reset_torso_to_initial(),
        call.set_mpc_mode(MPCControlMode.ARM_ONLY),
        call.set_arm_control_mode(1),
        call.set_arm_control_mode(2),
        call.set_focus_ee(focus_ee=True),
        call.set_focus_z(focus_z=False),
        call.arm_reset(),
        call.set_arm_control_mode(1),
        call.reset_torso_to_initial(),
        call.set_mpc_mode(MPCControlMode.NO_CONTROL),
    ]


def test_adapter_does_not_switch_modes_by_default(hardware):
    setup.adapter_setup(hardware, need_torso_reset=False)
    setup.adapter_teardown(hardware, restore_mpc=False)
    assert hardware.method_calls == [call.reset_torso_to_initial()]


def test_factory_uses_external_control_even_without_arm_reset(hardware):
    setup.factory_setup(hardware, need_torso_reset=False, focus_ee=False, focus_z=False)
    setup.factory_teardown(hardware)
    assert hardware.method_calls == [
        call.set_focus_ee(False),
        call.set_focus_z(False),
        call.set_arm_control_mode(2),
        call.set_arm_control_mode(0),
        call.set_mpc_mode(MPCControlMode.NO_CONTROL),
    ]


def test_factory_reset_order(hardware):
    setup.factory_setup(hardware, need_arm_reset=True, mpc_mode=MPCControlMode.BASE_ARM)
    setup.factory_teardown(hardware, need_arm_reset=True, need_torso_reset=True)
    assert hardware.method_calls == [
        call.set_mpc_mode(MPCControlMode.BASE_ARM),
        call.reset_torso_to_initial(),
        call.set_arm_control_mode(1),
        call.set_arm_control_mode(2),
        call.reset_torso_to_initial(),
        call.set_arm_control_mode(1),
        call.set_arm_control_mode(0),
        call.set_mpc_mode(MPCControlMode.NO_CONTROL),
    ]


def test_service_timeout_reports_missing_names(monkeypatch):
    ros = Mock(ROSException=TimeoutError, ROSInterruptException=InterruptedError)
    ros.wait_for_service.side_effect = [None, TimeoutError(), InterruptedError(), None]
    monkeypatch.setitem(sys.modules, "rospy", ros)
    names = ["/ready", "/timeout", "/interrupted"]
    assert setup.check_services_available(names, 0.4) == (False, names[1:])
    assert ros.wait_for_service.call_args_list == [call(n, timeout=0.4) for n in names]
    assert setup.check_services_available(["/ready"]) == (True, [])

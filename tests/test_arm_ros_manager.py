"""轮臂模式 ROS 服务契约离线测试。"""

from unittest.mock import Mock, call

import pytest
from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeRequest, changeArmCtrlModeResponse

from adapters.hardware.leju_wheeled.hardware import LejuWheeledArmHardware
from adapters.hardware.leju_wheeled.services.ros_manager import arm_ros_manager as module
from skills.atomic.refactored_sdk.get_arm_control_mode import GetArmControlModeParams, GetArmControlModeSkill
from skills.atomic.refactored_sdk.set_arm_control_mode import SetArmControlModeParams, SetArmControlModeSkill

pytestmark = pytest.mark.unit

SET_SERVICE = "/wheel_arm_change_arm_ctrl_mode"
GET_SERVICE = "/humanoid_get_arm_ctrl_mode"


@pytest.fixture
def runtime(monkeypatch):
    ready = Mock(return_value=True)
    wait = Mock()
    client = Mock()
    proxy = Mock(return_value=client)
    monkeypatch.setattr(module.rospy.core, "is_initialized", ready)
    monkeypatch.setattr(module.rospy, "wait_for_service", wait)
    monkeypatch.setattr(module.rospy, "ServiceProxy", proxy)
    manager = module.ArmRosManager()
    assert manager.initialize().success
    wait.assert_not_called()
    proxy.assert_not_called()
    return manager, ready, wait, proxy, client


@pytest.mark.parametrize("mode", [0, 1, 2])
def test_set_uses_one_direct_request(runtime, mode):
    manager, _, wait, proxy, client = runtime
    client.return_value = changeArmCtrlModeResponse(result=True, mode=mode, message="accepted")
    result = manager.set_arm_control_mode(control_mode=mode)
    assert result.success and result.message == "accepted" and result.data is None
    wait.assert_called_once_with(SET_SERVICE, timeout=5.0)
    proxy.assert_called_once_with(SET_SERVICE, changeArmCtrlMode)
    client.assert_called_once_with(changeArmCtrlModeRequest(control_mode=mode))


@pytest.mark.parametrize("mode,name", [(0, "ArmFixed"), (1, "AutoSwing"), (2, "ExternalControl")])
def test_get_reads_service_mode(runtime, mode, name):
    manager, _, wait, proxy, client = runtime
    client.return_value = changeArmCtrlModeResponse(result=True, mode=mode, message="queried")
    result = manager.get_arm_control_mode()
    assert result.success and result.message == "queried"
    assert result.data == {"mode": mode, "name": name}
    wait.assert_called_once_with(GET_SERVICE, timeout=5.0)
    proxy.assert_called_once_with(GET_SERVICE, changeArmCtrlMode)
    client.assert_called_once_with(changeArmCtrlModeRequest())


@pytest.mark.parametrize("mode", [True, False, "1", 1.0, None, -1, 3])
def test_set_rejects_invalid_mode_before_ros_calls(runtime, mode):
    manager, _, wait, proxy, client = runtime
    assert not manager.set_arm_control_mode(mode).success
    wait.assert_not_called()
    proxy.assert_not_called()
    client.assert_not_called()


def test_service_rejection_or_invalid_query_never_returns_old_mode(runtime):
    manager, _, _, _, client = runtime
    client.side_effect = [
        changeArmCtrlModeResponse(result=True, mode=2),
        changeArmCtrlModeResponse(result=False, mode=2, message="refused"),
        changeArmCtrlModeResponse(result=True, mode=3),
        changeArmCtrlModeResponse(result=False, mode=1, message="controller refused"),
    ]
    assert manager.get_arm_control_mode().data["mode"] == 2
    refused = manager.get_arm_control_mode()
    assert not refused.success and refused.message == "refused" and refused.data is None
    invalid = manager.get_arm_control_mode()
    assert not invalid.success and invalid.data is None
    set_result = manager.set_arm_control_mode(1)
    assert not set_result.success and set_result.message == "controller refused"


@pytest.mark.parametrize("stage", ["discovery", "service"])
def test_ros_exception_returns_failure_without_retry(runtime, stage):
    manager, _, wait, proxy, client = runtime
    operation = wait if stage == "discovery" else client
    operation.side_effect = RuntimeError("ROS communication failed")
    result = manager.get_arm_control_mode()
    assert not result.success and "ROS communication failed" in result.message
    wait.assert_called_once_with(GET_SERVICE, timeout=5.0)
    assert proxy.call_count == client.call_count == (stage == "service")


def test_manager_requires_initialized_ros(runtime):
    manager, ready, wait, proxy, client = runtime
    ready.return_value = False
    assert not manager.get_arm_control_mode().success
    assert not manager.initialize().success
    assert manager.shutdown().success
    assert not manager.is_initialized()
    assert not manager.set_arm_control_mode(1).success
    wait.assert_not_called()
    proxy.assert_not_called()
    client.assert_not_called()


def test_existing_skills_call_ros_through_the_wheeled_adapter(runtime):
    manager, _, _, proxy, client = runtime
    client.return_value = changeArmCtrlModeResponse(result=True, mode=2)
    hardware = object.__new__(LejuWheeledArmHardware)
    hardware._arm_ros_manager = manager
    hardware._low_level_sdk_manager = Mock()

    setter = SetArmControlModeSkill(hardware)
    assert setter.initialize(SetArmControlModeParams(control_mode=2)).success
    assert setter.execute().success
    getter = GetArmControlModeSkill(hardware)
    assert getter.initialize(GetArmControlModeParams()).success
    assert getter.execute().data == {"mode": 2, "name": "ExternalControl"}

    assert proxy.call_args_list == [call(SET_SERVICE, changeArmCtrlMode), call(GET_SERVICE, changeArmCtrlMode)]
    assert client.call_args_list == [call(changeArmCtrlModeRequest(control_mode=2)), call(changeArmCtrlModeRequest())]
    assert hardware._low_level_sdk_manager.mock_calls == []

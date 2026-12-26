"""验证轮式旧模块与正式入口的归属。仅检查类，不构造设备。"""

import importlib
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rospy")
from adapters.hardware.leju_wheeled import mixins
from adapters.hardware.leju_wheeled.hardware import LejuWheeledArmHardware
from adapters.hardware.leju_wheeled.mixins.legacy.torso_mixin import LegacyTorsoMixin
from core.interfaces.i_hardware import IHardware
from core.interfaces.legacy.hardware import LegacyHardware


@pytest.mark.unit
@pytest.mark.parametrize("module_name, class_name", [
    ("arm_control_mixin", "ArmControlMixin"),
    ("base_control_mixin", "BaseControlMixin"),
    ("dhpg_mixin", "DhpgMixin"),
    ("end_effector_mixin", "EndEffectorMixin"),
    ("force_control_mixin", "ForceControlMixin"),
    ("ik_service_mixin", "IkServiceMixin"),
    ("mode_service_mixin", "ModeServiceMixin"),
    ("sdk_control_mixin", "SDKControlMixin"),
    ("state_feedback_mixin", "StateFeedbackMixin"),
    ("timed_command_mixin", "TimedCommandMixin"),
])
def test_legacy_mixin_is_exported_and_inherited(module_name, class_name):
    path = f"{mixins.__name__}.legacy.{module_name}"
    cls = getattr(importlib.import_module(path), class_name)
    assert cls.__module__ == path
    assert getattr(mixins, class_name) is cls
    assert cls in LejuWheeledArmHardware.__mro__


@pytest.mark.unit
def test_skill_helpers_stay_on_the_formal_mixins():
    for name in ("set_focus_ee", "set_focus_z"):
        assert getattr(LejuWheeledArmHardware, name) is getattr(mixins.TorsoMixin, name)
    for name in ("start_chassis_velocity", "get_chassis_velocity_status", "stop_chassis_velocity"):
        assert getattr(LejuWheeledArmHardware, name) is getattr(mixins.ChassisMixin, name)
    # 查询优先走原生底盘，配置跳过原生管理器时才交给品牌后端。
    assert LejuWheeledArmHardware.check_chassis_arrived is mixins.ChassisMixin.check_chassis_arrived
    mro = LejuWheeledArmHardware.__mro__
    assert mro.index(mixins.ChassisMixin) < mro.index(mixins.NavigationChassisMixin)


@pytest.mark.unit
def test_torso_mixin_preserves_the_original_entry_point():
    """旧方法可从原类调用，正式躯干模块不能被同名legacy模块覆盖。"""
    original = importlib.import_module(f"{mixins.__name__}.torso_mixin")
    assert original is mixins.torso_mixin
    assert original.TorsoMixin is mixins.TorsoMixin
    for name in (
        "send_torso_pose", "send_torso_pose_impl",
        "reset_torso_to_initial", "get_torso_initial_pose",
    ):
        method = getattr(LegacyTorsoMixin, name)
        assert getattr(original.TorsoMixin, name) is method
        assert getattr(LejuWheeledArmHardware, name) is method
    for name in ("set_torso_pose", "reset_torso", "set_focus_ee", "set_focus_z"):
        assert getattr(LejuWheeledArmHardware, name) is vars(original.TorsoMixin)[name]


@pytest.mark.unit
def test_dhpg_manager_is_loaded_from_wheel_services(monkeypatch):
    from adapters.hardware.leju_wheeled.services.ros_manager import dhpg_ros_manager

    manager = Mock()
    monkeypatch.setattr(dhpg_ros_manager, "DhpgRosManager", manager)
    hardware = SimpleNamespace(_dhpg_initialization_lock=Lock(), _dhpg_ros_manager=None)
    result = mixins.DhpgMixin._initialize_dhpg(hardware)
    assert result is manager.return_value.initialize.return_value
    assert hardware._dhpg_ros_manager is manager.return_value
    manager.assert_called_once_with()


@pytest.mark.unit
def test_legacy_contract_is_still_available_through_ihardware():
    assert issubclass(IHardware, LegacyHardware)
    assert LegacyHardware.__abstractmethods__ <= IHardware.__abstractmethods__
    assert not LejuWheeledArmHardware.__abstractmethods__
    assert IHardware.send_ee_pose is LegacyHardware.send_ee_pose
    assert IHardware.get_torso_initial_pose is LegacyHardware.get_torso_initial_pose
    assert "get_torso_pose_initial" in vars(IHardware)
    assert "set_dhpg_pos" not in IHardware.__abstractmethods__

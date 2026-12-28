"""领域技能和旧导入路径的按需兼容。"""

import sys
from importlib import import_module
from importlib.abc import Loader, MetaPathFinder
from importlib.machinery import ModuleSpec
from types import ModuleType
from typing import Optional, Sequence


_FORMER_SDK_DOMAINS = {
    "legacy.manipulation": ("inference_control_skill", "place_ring"),
    "manipulation": (
        "arm_ee_dual_timed arm_ee_local_relative_timed arm_joint_traj_sdk arm_reset_sdk grasp_ring "
        "palletizing_line_ik palletizing_line_mpc palletizing_line_mpc_restore "
        "reset_arm "
        "set_arm_joint set_arm_joint_traj set_arm_pose set_arm_pose_traj "
        "timed_arm_joint timed_arm_pose vacuum_485"
    ).split(),
    "motion": (
        "base_move_relative_jibot base_move_to_target_jibot base_pose_local chassis_servo_calc "
        "chassis_servo_exec chassis_servo_judge head_control_sdk leg_joint_sdk "
        "leg_joint_timed reset_torso set_head_pose set_torso_joint set_torso_joint_traj set_torso_pose "
        "timed_multi_command timed_torso_joint timed_torso_pose timed_torso_ruckig_params"
    ).split(),
    "state": (
        "check_arrived_jibot check_distance_to_target get_arm_control_mode get_arm_fk_result "
        "get_arm_ik_result get_arm_joint get_arm_pose get_head_pose get_mpc_control_mode "
        "get_torso_joint get_torso_pose get_torso_pose_initial pressure_drop_detection "
        "set_arm_control_mode set_mpc_control_mode"
    ).split(),
    "utility": ("wait_for_enter", "wait_seconds"),
}

# 存量SDK别名仍指向同一份实现，业务代码直接从对应领域导入。
_LEGACY_SDK_SKILLS = {
    "palletizing_line_ik", "palletizing_line_mpc", "palletizing_line_mpc_restore",
    "arm_ee_dual_timed", "arm_ee_local_relative_timed", "arm_reset_sdk", "vacuum_485",
    "base_move_relative_jibot", "base_move_to_target_jibot", "base_pose_local",
    "chassis_servo_calc", "chassis_servo_exec", "chassis_servo_judge", "leg_joint_timed",
    "check_arrived_jibot", "check_distance_to_target", "pressure_drop_detection",
}
_FORMER_SDK_FILES = {
    f"atomic.refactored_sdk.{name}": (
        f"legacy.{domain}.{name}" if name in _LEGACY_SDK_SKILLS else f"{domain}.{name}"
    )
    for domain, names in _FORMER_SDK_DOMAINS.items()
    for name in names
}

_LEGACY_FILES = {
    "atomic.perception.pallet_pose.skill": "legacy.perception.pallet_pose.skill",
    "atomic.perception.pallet_pose_v2.skill": "legacy.perception.pallet_pose_v2.skill",
    "atomic.manipulation.head_control.params": "legacy.head_control",
    "atomic.manipulation.head_control.skill": "legacy.head_control",
    "atomic.motion.chassis_velocity.params": "legacy.chassis_velocity",
    "atomic.motion.chassis_velocity.skill": "legacy.chassis_velocity",
    "atomic.perception.pallet_servo.skill": "legacy.perception.pallet_servo.skill",
    "atomic.perception.pallet_servo_v2.skill": "legacy.perception.pallet_servo_v2.skill",
    "base.skill_base": "skill_base",
}

_LEGACY_PACKAGE_EXPORTS = {
    "atomic.motion.chassis_velocity": {
        "ChassisVelocityParams": "params",
        "ChassisVelocitySkill": "skill",
    },
}

_LEGACY_PACKAGES = {
    "atomic", "atomic.refactored_sdk", "atomic.manipulation", "atomic.motion", "base",
    "atomic.manipulation.head_control", "atomic.motion.chassis_velocity",
}


def _canonical_module(relative: str) -> Optional[str]:
    file = _LEGACY_FILES.get(relative) or _FORMER_SDK_FILES.get(relative)
    if file is not None:
        return f"skills.{file}"
    if relative == "templates" or relative.startswith("templates."):
        return relative
    for package in ("perception", "refactored_sdk.haichen_internal"):
        prefix = f"atomic.{package}"
        if relative == prefix or relative.startswith(f"{prefix}."):
            domain = package.rsplit(".", 1)[-1]
            return f"skills.{domain}{relative[len(prefix):]}"
    return None


class _LegacySkillLoader(Loader):
    def __init__(self, canonical: Optional[str]) -> None:
        self._canonical = canonical

    def exec_module(self, module: ModuleType) -> None:
        if self._canonical is not None:
            # Publish the same object under both names, including its canonical spec.
            sys.modules[module.__name__] = import_module(self._canonical)
            return

        relative = module.__name__.split(".", 1)[1]
        exports = _LEGACY_PACKAGE_EXPORTS.get(relative)
        if exports is not None:
            for symbol, leaf in exports.items():
                target = _LEGACY_FILES[f"{relative}.{leaf}"]
                imported = import_module(f"skills.{target}")
                setattr(module, leaf, imported)
                setattr(module, symbol, getattr(imported, symbol))
            module.__all__ = list(exports)
        elif relative == "atomic.refactored_sdk":
            module.__all__ = []


class _LegacySkillFinder(MetaPathFinder):
    def find_spec(
        self, fullname: str, path: Optional[Sequence[str]] = None, target: Optional[ModuleType] = None,
    ) -> Optional[ModuleSpec]:
        if not fullname.startswith("skills."):
            return None
        relative = fullname.split(".", 1)[1]
        if relative in _LEGACY_PACKAGES:
            return ModuleSpec(fullname, _LegacySkillLoader(canonical=None), is_package=True)
        canonical = _canonical_module(relative)
        if canonical is not None:
            return ModuleSpec(fullname, _LegacySkillLoader(canonical))
        return None


# The tree factory can import sibling nodes in parallel. Load each skill on demand.
sys.meta_path.insert(0, _LegacySkillFinder())
__all__ = []

"""Old import paths continue to work after moving skills into domains."""

import importlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

import skills


@pytest.mark.unit
@pytest.mark.parametrize(("old", "current"), [
    ("skills.base.skill_base", "skills.skill_base"),
    ("skills.atomic.refactored_sdk.timed_arm_pose", "skills.manipulation.timed_arm_pose"),
    ("skills.atomic.refactored_sdk.timed_multi_command", "skills.motion.timed_multi_command"),
    ("skills.atomic.refactored_sdk.get_arm_control_mode", "skills.state.get_arm_control_mode"),
    ("skills.atomic.refactored_sdk.wait_seconds", "skills.utility.wait_seconds"),
    ("skills.atomic.motion.chassis_velocity.params", "skills.legacy.chassis_velocity"),
    ("skills.atomic.motion.chassis_velocity.skill", "skills.legacy.chassis_velocity"),
    ("skills.atomic.perception.pallet_frame.algorithm", "skills.perception.pallet_frame.algorithm"),
    ("skills.templates.custom_skill.custom_skill", "templates.custom_skill.custom_skill"),
])
def test_legacy_path_uses_the_canonical_module(old, current):
    legacy = importlib.import_module(old)
    canonical = importlib.import_module(current)
    assert legacy is canonical
    assert legacy.__spec__.name == current


@pytest.mark.unit
def test_legacy_packages_export_the_same_classes():
    from skills.atomic.motion.chassis_velocity import ChassisVelocityParams, ChassisVelocitySkill, skill
    from skills.atomic.refactored_sdk import timed_arm_joint
    import skills.atomic.refactored_sdk.set_torso_joint as legacy_torso
    from skills.manipulation import timed_arm_joint as canonical_timed_arm_joint
    from skills.legacy import chassis_velocity
    from skills.motion import set_torso_joint

    assert skill is chassis_velocity
    assert ChassisVelocityParams is chassis_velocity.ChassisVelocityParams
    assert ChassisVelocitySkill is chassis_velocity.ChassisVelocitySkill
    assert timed_arm_joint is canonical_timed_arm_joint
    assert legacy_torso is set_torso_joint


@pytest.mark.unit
def test_parallel_imports_share_canonical_modules():
    with ThreadPoolExecutor(4) as executor:
        legacy_joint = executor.submit(importlib.import_module, "skills.atomic.refactored_sdk.get_torso_joint")
        current_joint = executor.submit(importlib.import_module, "skills.state.get_torso_joint")
        current_wait = executor.submit(importlib.import_module, "skills.utility.wait_for_enter")
        legacy_wait = executor.submit(importlib.import_module, "skills.atomic.refactored_sdk.wait_for_enter")
        assert legacy_joint.result(timeout=5) is current_joint.result(timeout=5)
        assert legacy_wait.result(timeout=5) is current_wait.result(timeout=5)


@pytest.mark.unit
def test_private_legacy_path_when_available():
    skill_root = Path(skills.__file__).parent
    if not (skill_root / "haichen_internal").is_dir():
        pytest.skip("private skills are omitted from public builds")
    legacy = importlib.import_module("skills.atomic.refactored_sdk.haichen_internal.leg_joint_sdk")
    canonical = importlib.import_module("skills.haichen_internal.leg_joint_sdk")
    assert legacy is canonical
    assert canonical is not importlib.import_module("skills.motion.leg_joint_sdk")

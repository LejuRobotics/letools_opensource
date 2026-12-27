import pytest

from core.domain.result import Result
from templates.custom_skill.custom_skill import CustomSkill, CustomSkillParams


class FakeHardware:
    def get_torso_joint(self) -> Result:
        return Result.ok(data=[1.0, 2.0, 3.0, 4.0])


@pytest.mark.unit
def test_custom_skill_finishes_without_hardware_side_effects():
    skill = CustomSkill(FakeHardware())
    assert skill.initialize(CustomSkillParams(joint_name="waist_yaw")).success
    result = skill.execute()
    assert isinstance(result, Result)
    assert result.success
    assert result.data == 4.0
    assert skill.is_finished()

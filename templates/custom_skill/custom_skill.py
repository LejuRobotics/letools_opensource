"""选择一个躯干关节，返回角度（deg），硬件由调用方注入。

接入时将查询技能复制到 skills/state/，修改参数类、技能类和 SKILL_NAME。
参数类和技能实例使用相同的功能名，测试副本从正式路径导入。
"""

from dataclasses import dataclass
from typing import Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.domain.torso import validate_torso_joint
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SingleCallSkill

SKILL_NAME = "custom_skill"
JOINT_NAMES = ("knee", "leg", "waist_pitch", "waist_yaw")


@dataclass
class CustomSkillParams(SkillParams):
    skill_name: str = SKILL_NAME
    joint_name: str = ""


class CustomSkill(SingleCallSkill):
    """每次初始化只查询一次。基类缓存本次成功或失败的结果。"""

    def __init__(self, hardware: Optional[IHardware]) -> None:
        super().__init__(name=SKILL_NAME)
        self.hardware = hardware
        self._index: Optional[int] = None

    def on_initialize(self, params: CustomSkillParams) -> Result:
        self._index = None
        if not isinstance(params, CustomSkillParams):
            return Result.fail("需要CustomSkillParams")
        if not isinstance(params.joint_name, str) or params.joint_name not in JOINT_NAMES:
            return Result.fail(f"joint_name必须取自{JOINT_NAMES}")
        self._index = JOINT_NAMES.index(params.joint_name)
        return Result.ok()

    def on_execute(self) -> Result:
        if self.hardware is None or self._index is None:
            return Result.fail("关节读取尚未就绪")
        result = self.hardware.get_torso_joint()
        if not result.success:
            return result
        # 只消费公开契约中的度数，兼容不同的IHardware实现。
        angles = validate_torso_joint(result.data)
        return Result.ok(result.message, data=angles[self._index])

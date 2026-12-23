"""设置底盘控制模式。"""

from dataclasses import dataclass
from typing import Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SingleCallSkill


@dataclass
class SetChassisControlModeParams(SkillParams):
    skill_name: str = "set_chassis_control_mode"
    mode: Optional[int] = None


class SetChassisControlModeSkill(SingleCallSkill):
    """设置控制模式，0 为底盘导航，1 为外部控制。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__("set_chassis_control_mode")
        self.hardware = hardware
        self._mode: Optional[int] = None

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, SetChassisControlModeParams):
            return Result.fail("参数必须为 SetChassisControlModeParams")
        if type(params.mode) is not int or params.mode not in (0, 1):
            return Result.fail("mode 必须为整数 0 或 1")
        self._mode = params.mode
        return Result.ok()

    def on_execute(self) -> Result:
        assert self._mode is not None
        return self.hardware.set_chassis_control_mode(mode=self._mode)

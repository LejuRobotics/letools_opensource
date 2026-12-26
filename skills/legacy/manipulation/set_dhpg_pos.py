"""一次下发左右 DHPG 夹爪的位置目标。"""

from dataclasses import dataclass
from typing import Optional

from core.domain.dhpg import validate_dhpg_command
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SingleCallSkill


@dataclass
class SetDhpgPosParams(SkillParams):
    """左右行程百分比必填，速度和电流可沿用下位机协议默认值。"""

    skill_name: str = "set_dhpg_pos"
    left_position_pct: Optional[float] = None
    right_position_pct: Optional[float] = None
    speed: Optional[float] = None
    current: Optional[float] = None


class SetDhpgPosSkill(SingleCallSkill):
    """提交一次双侧位置目标，返回下发结果。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__(name="set_dhpg_pos")
        self.hardware = hardware

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, SetDhpgPosParams):
            return Result.fail("参数必须为 SetDhpgPosParams")
        try:
            validate_dhpg_command(
                params.left_position_pct,
                params.right_position_pct,
                speed=params.speed,
                current=params.current,
            )
        except ValueError as exc:
            return Result.fail(str(exc))
        return Result.ok()

    def on_execute(self) -> Result:
        params = self._params
        assert isinstance(params, SetDhpgPosParams)
        return self.hardware.set_dhpg_pos(
            params.left_position_pct,
            params.right_position_pct,
            speed=params.speed,
            current=params.current,
        )

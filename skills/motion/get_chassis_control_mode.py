"""读取底盘控制模式。"""

from dataclasses import dataclass
from typing import Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SingleCallSkill


@dataclass
class GetChassisControlModeParams(SkillParams):
    skill_name: str = "get_chassis_control_mode"
    query_timeout: float = 3.0


class GetChassisControlModeSkill(SingleCallSkill):
    """读取控制模式，结果中的 mode 为整数 0 或 1。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__("get_chassis_control_mode")
        self.hardware = hardware
        self._query_timeout: Optional[float] = None

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, GetChassisControlModeParams):
            return Result.fail("参数必须为 GetChassisControlModeParams")
        timeout = self._nonnegative_timeout(params.query_timeout)
        if timeout is None:
            return Result.fail("query_timeout 必须为非负有限数")
        self._query_timeout = timeout
        return Result.ok()

    def on_execute(self) -> Result:
        assert self._query_timeout is not None
        return self.hardware.get_chassis_control_mode(timeout=self._query_timeout)

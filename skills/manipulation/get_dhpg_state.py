"""读取左右 DHPG 夹爪最近一次有效的反馈。"""

from dataclasses import dataclass

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SingleCallSkill


@dataclass
class GetDhpgStateParams(SkillParams):
    skill_name: str = "get_dhpg_state"


class GetDhpgStateSkill(SingleCallSkill):
    """一次读取双爪状态快照并返回。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__(name="get_dhpg_state")
        self.hardware = hardware

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, GetDhpgStateParams):
            return Result.fail("参数必须为 GetDhpgStateParams")
        return Result.ok()

    def on_execute(self) -> Result:
        state = self.hardware.get_dhpg_state()
        if state is None:
            return Result.fail("没有可读的 DHPG 双爪反馈", error_code="DHPG_STATE_UNAVAILABLE")
        return Result.ok("已读取 DHPG 双爪反馈", data=state)

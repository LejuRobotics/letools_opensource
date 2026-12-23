"""查询底盘导航任务是否到达。"""

from dataclasses import dataclass
from typing import Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SingleCallSkill


@dataclass
class CheckChassisArrivedParams(SkillParams):
    skill_name: str = "check_chassis_arrived"
    task_id: str = ""
    blocking: bool = False
    query_timeout: float = 20.0


class CheckChassisArrivedSkill(SingleCallSkill):
    """按任务 ID 查询到达。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__("check_chassis_arrived")
        self.hardware = hardware
        self._query: Optional[CheckChassisArrivedParams] = None

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, CheckChassisArrivedParams):
            return Result.fail("参数必须为 CheckChassisArrivedParams")
        if not isinstance(params.task_id, str) or not params.task_id.strip():
            return Result.fail("task_id 必须为非空字符串")
        if not isinstance(params.blocking, bool):
            return Result.fail("blocking 必须为布尔值")
        timeout = self._nonnegative_timeout(params.query_timeout)
        if timeout is None:
            return Result.fail("query_timeout 必须为非负有限数")
        self._query = CheckChassisArrivedParams(
            task_id=params.task_id.strip(),
            blocking=params.blocking,
            query_timeout=timeout if params.blocking else 0.0,
        )
        return Result.ok()

    def on_execute(self) -> Result:
        query = self._query
        assert query is not None
        result = self.hardware.check_chassis_arrived(
            task_id=query.task_id, blocking=query.blocking, timeout=query.query_timeout
        )
        if not result.success:
            return result
        if isinstance(result.data, dict) and result.data.get("success") is False:
            return Result.fail(result.message, error_code=result.error_code, data=result.data)
        if not isinstance(result.data, dict) or not isinstance(result.data.get("arrived"), bool):
            return Result.fail("底盘返回无效的 arrived 状态", data=result.data)
        return result

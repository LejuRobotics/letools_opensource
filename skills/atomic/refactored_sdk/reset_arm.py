"""请求手臂模式 1，等待指定时长后切到模式 2。"""

import math
import time
from dataclasses import dataclass
from typing import Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.base.skill_base import SkillBase


@dataclass
class ResetArmParams(SkillParams):
    skill_name: str = "reset_arm"
    reset_wait_sec: Optional[float] = None


@define_manifest(
    label="手臂复位并切回外部控制",
    category=["motion", "arm"],
    tree_type="studio_smoke",
    description="请求手臂模式 1，等待指定秒数后请求模式 2。",
    params=[{"name": "reset_wait_sec", "type": "float", "required": True,
             "description": "模式 1 接受后的等待秒数，由操作人员填写正有限值"}],
    inputs=[], outputs=[],
)
class ResetArmSkill(SkillBase):
    def __init__(self, hardware: Optional[IHardware]) -> None:
        super().__init__(name="reset_arm")
        self.hardware = hardware
        self._wait_sec: Optional[float] = None
        self._result: Optional[Result] = None

    def on_initialize(self, params: ResetArmParams) -> Result:
        self._wait_sec = None
        self._result = None
        if not isinstance(params, ResetArmParams):
            return Result.fail("Invalid ResetArmParams")
        try:
            if isinstance(params.reset_wait_sec, bool):
                raise ValueError
            duration = float(params.reset_wait_sec)
            if not math.isfinite(duration) or duration <= 0:
                raise ValueError
        except (TypeError, ValueError, OverflowError):
            return Result.fail("reset_wait_sec 必须为大于 0 的有限秒数")
        self._wait_sec = duration
        return Result.ok()

    def on_execute(self) -> Result:
        if self._result is not None:
            return self._result
        if self._wait_sec is None or self.hardware is None:
            return Result.fail("ResetArmSkill 未初始化或未绑定硬件")

        try:
            requested = self.hardware.set_arm_control_mode(1)
            if not requested.success:
                self._result = requested
                return requested
            time.sleep(self._wait_sec)
            self._result = self.hardware.set_arm_control_mode(2)
        except Exception as exc:
            self._result = Result.fail(f"reset_arm 执行失败: {exc}")
        return self._result

    def on_is_finished(self) -> bool:
        return self._result is not None

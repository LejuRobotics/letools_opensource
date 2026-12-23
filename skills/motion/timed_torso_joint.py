"""单次提交躯干关节 Timed 目标，默认等待规划时长。"""

from dataclasses import dataclass, field
from typing import List, Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.domain.torso import validate_timed_torso_joint
from core.interfaces.i_hardware import IHardware
from skills.motion._timed_command import planning_duration
from skills.skill_base import SingleCallSkill


@dataclass
class TimedTorsoJointParams(SkillParams):
    skill_name: str = "timed_torso_joint"
    joint: List[float] = field(default_factory=list)
    desire_time: Optional[float] = None
    is_sync: bool = True
    prepare_arm_control: bool = True
    wait_for_duration: bool = True


class TimedTorsoJointSkill(SingleCallSkill):
    def __init__(self, hardware: IHardware) -> None:
        super().__init__(name="timed_torso_joint")
        self.hardware = hardware
        self._query: Optional[dict] = None
        self._prepare_arm_control = True
        self._wait_for_duration = True

    def on_initialize(self, params: TimedTorsoJointParams) -> Result:
        self._query = None
        self._prepare_arm_control = True
        if not isinstance(params, TimedTorsoJointParams):
            return Result.fail("Invalid TimedTorsoJointParams")
        try:
            values, duration = validate_timed_torso_joint(params.joint, params.desire_time, params.is_sync)
            if type(params.prepare_arm_control) is not bool:
                raise ValueError("prepare_arm_control 必须为bool")
            if type(params.wait_for_duration) is not bool:
                raise ValueError("wait_for_duration 必须为bool")
            self._prepare_arm_control = params.prepare_arm_control
            self._query = dict(joint=values, desire_time=duration, is_sync=params.is_sync)
            self._wait_for_duration = params.wait_for_duration
        except ValueError as exc:
            return Result.fail(str(exc))
        return Result.ok()

    def on_execute(self) -> Result:
        if self._query is None:
            return Result.fail("TimedTorsoJointSkill 未成功初始化")
        try:
            # 沿用Timed组合控制的模式准备；切2可能激活残留手臂目标。
            # 不清空目标、不设置focus、不切MPC或自动恢复模式。
            if self._prepare_arm_control:
                result = self.hardware.set_arm_control_mode(2)
                if not result.success:
                    return result
            result = self.hardware.timed_torso_joint(**self._query)
        except Exception as exc:
            return Result.fail(f"timed_torso_joint 执行失败: {exc}")

        if result.success and self._wait_for_duration:
            try:
                self._finish_after(planning_duration(result, self._query["desire_time"]))
            except ValueError as exc:
                return Result.fail(f"{self.name} {exc}")
        return result

"""单/双臂定时关节目标，默认等待规划时长。"""

from dataclasses import dataclass
from typing import List, Optional

from core.domain.joint_state import validate_timed_arm_joint_targets
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.motion._timed_command import planning_duration
from skills.skill_base import SingleCallSkill


@dataclass
class TimedArmJointParams(SkillParams):
    skill_name: str = "timed_arm_joint"
    left_arm_joint: Optional[List[float]] = None
    right_arm_joint: Optional[List[float]] = None
    desire_time: Optional[float] = None
    is_sync: bool = True
    prepare_arm_control: bool = True
    wait_for_duration: bool = True


class TimedArmJointSkill(SingleCallSkill):
    def __init__(self, hardware: IHardware) -> None:
        super().__init__(name="timed_arm_joint")
        self.hardware = hardware
        self._query: Optional[dict] = None
        self._prepare_arm_control = True
        self._wait_for_duration = True

    def on_initialize(self, params: TimedArmJointParams) -> Result:
        self._query = None
        self._prepare_arm_control = True
        if not isinstance(params, TimedArmJointParams):
            return Result.fail("Invalid TimedArmJointParams")
        try:
            left, right, duration = validate_timed_arm_joint_targets(
                params.left_arm_joint, params.right_arm_joint, params.desire_time, params.is_sync)
            if type(params.prepare_arm_control) is not bool:
                raise ValueError("prepare_arm_control 必须为bool")
            if type(params.wait_for_duration) is not bool:
                raise ValueError("wait_for_duration 必须为bool")
            self._prepare_arm_control = params.prepare_arm_control
            self._wait_for_duration = params.wait_for_duration
            self._query = dict(left_arm_joint=left, right_arm_joint=right,
                               desire_time=duration, is_sync=params.is_sync)
        except ValueError as exc:
            return Result.fail(str(exc))
        return Result.ok()

    def on_execute(self) -> Result:
        if self._query is None:
            return Result.fail("TimedArmJointSkill 未成功初始化")
        try:
            # 切2可能激活控制器残留目标；接口成功不代表已清空目标或实时确认模式。
            if self._prepare_arm_control:
                result = self.hardware.set_arm_control_mode(2)
                if not result.success:
                    return result
            result = self.hardware.timed_arm_joint(**self._query)
        except Exception as exc:
            return Result.fail(f"timed_arm_joint 执行失败: {exc}")
        if result.success and self._wait_for_duration:
            try:
                self._finish_after(planning_duration(result, self._query["desire_time"]))
            except ValueError as exc:
                return Result.fail(f"{self.name} {exc}")
        return result

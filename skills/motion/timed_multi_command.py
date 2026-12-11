"""单次提交躯干与手臂的 TimedCmd 组合目标，默认等待规划时长。"""

from dataclasses import dataclass, field
from typing import List, Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.domain.timed_multi_command import validate_timed_multi_command
from core.interfaces.i_hardware import IHardware
from skills.motion._timed_command import planning_duration
from skills.skill_base import SingleCallSkill


@dataclass
class TimedMultiCommandParams(SkillParams):
    skill_name: str = "timed_multi_command"
    commands: List[dict] = field(default_factory=list)
    desire_time: Optional[float] = None
    is_sync: bool = True
    prepare_arm_control: bool = True
    focus_ee: Optional[bool] = None
    focus_z: Optional[bool] = None
    wait_for_duration: bool = True


class TimedMultiCommandSkill(SingleCallSkill):
    def __init__(self, hardware: Optional[IHardware]) -> None:
        super().__init__(name="timed_multi_command")
        self.hardware = hardware
        self._commands: List[dict] = []
        self._is_sync = True
        self._prepare_arm_control = True
        self._focus = ()
        self._wait_for_duration = True

    @property
    def requested_duration(self) -> Optional[float]:
        """本次提交的最长请求时长，初始化成功后可供编排使用。"""
        return max((command["desire_time"] for command in self._commands), default=None)

    def on_initialize(self, params: TimedMultiCommandParams) -> Result:
        self._commands = []
        if not isinstance(params, TimedMultiCommandParams):
            return Result.fail("Invalid TimedMultiCommandParams")
        try:
            if type(params.prepare_arm_control) is not bool:
                raise ValueError("prepare_arm_control 必须为bool")
            if type(params.wait_for_duration) is not bool:
                raise ValueError("wait_for_duration 必须为bool")
            for name, value in (("focus_ee", params.focus_ee), ("focus_z", params.focus_z)):
                if value is not None and type(value) is not bool:
                    raise ValueError(f"{name} 必须为bool或None")
            self._commands = validate_timed_multi_command(params.commands, params.desire_time, params.is_sync)
        except ValueError as exc:
            return Result.fail(str(exc))
        self._is_sync = params.is_sync
        self._prepare_arm_control = params.prepare_arm_control
        self._focus = (("set_focus_ee", params.focus_ee), ("set_focus_z", params.focus_z))
        self._wait_for_duration = params.wait_for_duration
        return Result.ok()

    def on_execute(self) -> Result:
        if not self._commands or self.hardware is None:
            return Result.fail("TimedMultiCommandSkill 未初始化或未绑定硬件")
        try:
            # 请求模式2可能激活控制器中残留的手臂目标。
            if self._prepare_arm_control:
                result = self.hardware.set_arm_control_mode(2)
                if not result.success:
                    return result
            for name, value in self._focus:
                if value is not None:
                    result = getattr(self.hardware, name)(value)
                    if not result.success:
                        return result
            result = self.hardware.timed_multi_command(commands=self._commands, is_sync=self._is_sync)
        except Exception as exc:
            return Result.fail(f"timed_multi_command 执行失败: {exc}")

        if result.success and self._wait_for_duration:
            try:
                self._finish_after(planning_duration(result, self.requested_duration))
            except ValueError as exc:
                return Result.fail(f"{self.name} {exc}")
        return result

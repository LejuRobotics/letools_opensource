"""单/双臂定时末端目标，默认等待规划时长。"""

from dataclasses import dataclass
from typing import List, Optional

from core.domain.pose import validate_timed_arm_pose_targets
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.motion._timed_command import planning_duration
from skills.skill_base import SingleCallSkill


@dataclass
class TimedArmPoseParams(SkillParams):
    """末端位姿用 m/deg，frame 接受 local/base/base_link 或 world/odom。"""

    skill_name: str = "timed_arm_pose"
    left_pose: Optional[List[float]] = None
    right_pose: Optional[List[float]] = None
    desire_time: Optional[float] = None
    frame: str = "local"
    is_sync: bool = True
    focus_ee: Optional[bool] = None
    focus_z: Optional[bool] = None
    prepare_arm_control: bool = True
    wait_for_duration: bool = True


class TimedArmPoseSkill(SingleCallSkill):
    def __init__(self, hardware: IHardware) -> None:
        super().__init__(name="timed_arm_pose")
        self.hardware = hardware
        self._query: Optional[dict] = None
        self._focus: tuple = ()
        self._prepare_arm_control = True
        self._wait_for_duration = True

    def on_initialize(self, params: TimedArmPoseParams) -> Result:
        self._query = None
        self._focus = ()
        self._prepare_arm_control = True
        if not isinstance(params, TimedArmPoseParams):
            return Result.fail("Invalid TimedArmPoseParams")
        try:
            left, right, duration, frame = validate_timed_arm_pose_targets(
                params.left_pose, params.right_pose, params.desire_time, params.frame, params.is_sync)
            for label, value in (("focus_ee", params.focus_ee), ("focus_z", params.focus_z)):
                if value is not None and type(value) is not bool:
                    raise ValueError(f"{label} 必须为bool或None，None表示不修改")
            if type(params.prepare_arm_control) is not bool:
                raise ValueError("prepare_arm_control 必须为bool")
            if type(params.wait_for_duration) is not bool:
                raise ValueError("wait_for_duration 必须为bool")
            self._prepare_arm_control = params.prepare_arm_control
            self._wait_for_duration = params.wait_for_duration
            self._focus = (("set_focus_ee", params.focus_ee), ("set_focus_z", params.focus_z))
            self._query = dict(left_pose=left, right_pose=right,
                               desire_time=duration, frame=frame, is_sync=params.is_sync)
        except ValueError as exc:
            return Result.fail(str(exc))
        return Result.ok()

    def on_execute(self) -> Result:
        if self._query is None:
            return Result.fail("TimedArmPoseSkill 未成功初始化")
        try:
            # 切2本身可能激活残留目标；调用前须确认控制器无危险旧目标。
            # 这里只检查接口返回，不保证模式已实时确认或目标已清空。
            if self._prepare_arm_control:
                result = self.hardware.set_arm_control_mode(2)
                if not result.success:
                    return result
            # focus是独立的全局话题配置，由Skill组合，不透传给运动Adapter。
            # 设置与运动提交非原子；失败不发目标，不回滚或自动恢复已生效的设置。
            for name, value in self._focus:
                if value is not None:
                    result = getattr(self.hardware, name)(value)
                    if not result.success:
                        return result
            result = self.hardware.timed_arm_pose(**self._query)
        except Exception as exc:
            return Result.fail(f"timed_arm_pose 执行失败: {exc}")
        if result.success and self._wait_for_duration:
            try:
                self._finish_after(planning_duration(result, self._query["desire_time"]))
            except ValueError as exc:
                return Result.fail(f"{self.name} {exc}")
        return result

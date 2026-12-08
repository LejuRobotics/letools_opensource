"""在底盘导航模式下按指定时长发布原生速度。"""

import math
from dataclasses import dataclass
from threading import Lock
from typing import Dict, Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SkillBase


def _finite_number(value: Optional[float]) -> Optional[float]:
    if isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


@dataclass
class MoveChassisVelocityParams(SkillParams):
    """本体坐标系下的速度，线速度为 m/s，偏航角速度为 rad/s。"""

    skill_name: str = "move_chassis_velocity"
    vx: Optional[float] = None
    vy: Optional[float] = None
    wz: Optional[float] = None
    duration_sec: Optional[float] = None
    rate_hz: float = 100.0


class MoveChassisVelocitySkill(SkillBase):
    """确认模式 0 后启动原生速度流，跟踪其执行结果。"""

    def __init__(self, hardware: Optional[IHardware] = None) -> None:
        super().__init__("move_chassis_velocity")
        self.hardware = hardware
        self._lock = Lock()
        self._command: Optional[Dict[str, float]] = None
        self._motion_id: Optional[str] = None
        self._result: Optional[Result] = None
        self._stop_result: Optional[Result] = None

    def initialize(self, params: SkillParams) -> Result:
        with self._lock:
            if self._motion_id is not None and self._result is None:
                return Result.fail("底盘速度控制正在执行，请先完成或取消")
            self._command = None
            self._motion_id = None
            self._result = None
            self._stop_result = None
            return super().initialize(params)

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, MoveChassisVelocityParams):
            return Result.fail("参数必须为 MoveChassisVelocityParams")
        vx, vy, wz = map(_finite_number, (params.vx, params.vy, params.wz))
        if vx is None or vy is None or wz is None:
            return Result.fail("vx、vy、wz 必须为有限数")
        duration = _finite_number(params.duration_sec)
        rate = _finite_number(params.rate_hz)
        if duration is None or duration <= 0 or rate is None or rate <= 0:
            return Result.fail("duration_sec 和 rate_hz 必须为正的有限数")
        self._command = dict(vx=vx, vy=vy, wz=wz, duration_sec=duration, rate_hz=rate)
        return Result.ok()

    def execute(self) -> Result:
        """首次确认控制模式并启动，以后查询由硬件管理的定时速度流。"""
        with self._lock:
            if self._result is not None:
                return self._result
            if self._command is None:
                return self._fail(Result.fail("底盘速度技能未成功初始化"))
            hardware = self.hardware
            if hardware is None:
                return self._fail(Result.fail("底盘速度技能未绑定硬件"))

            try:
                if self._motion_id is None:
                    return self._start(hardware, self._command)
                status = hardware.get_chassis_velocity_status(motion_id=self._motion_id)
            except Exception as exc:
                return self._fail(Result.fail(f"底盘速度控制失败，{exc}"))
            if not status.success:
                return self._fail(status)

            data = status.data if isinstance(status.data, dict) else {}
            running = data.get("running")
            if not isinstance(running, bool):
                return self._fail(Result.fail("底盘返回的速度状态无效", data=status.data))
            data = {**data, "motion_id": self._motion_id}
            if running:
                return Result.ok("底盘速度控制运行中", data=data)
            if data.get("cancelled") is True:
                self._result = Result.fail("底盘速度流提前停止", data=data)
                return self._result
            self._result = Result.ok("底盘速度控制已完成", data=data)
            return self._result

    def _start(self, hardware: IHardware, command: Dict[str, float]) -> Result:
        state = hardware.get_chassis_control_mode()
        if not state.success:
            return self._fail(state)

        mode = state.data.get("mode") if isinstance(state.data, dict) else None
        if type(mode) is not int or mode not in (0, 1):
            return self._fail(Result.fail("底盘返回了未知的控制模式", data=state.data))
        if mode == 1:
            switched = hardware.set_chassis_control_mode(mode=0)
            if not switched.success:
                return self._fail(switched)
            state = hardware.get_chassis_control_mode()
            if not state.success:
                return self._fail(state)
            mode = state.data.get("mode") if isinstance(state.data, dict) else None
            if type(mode) is not int or mode != 0:
                return self._fail(Result.fail("未确认底盘已切换到模式 0", data=state.data))

        started = hardware.start_chassis_velocity(**command)
        if not started.success:
            return self._fail(started)

        data = started.data if isinstance(started.data, dict) else {}
        motion_id = data.get("motion_id")
        if not isinstance(motion_id, str) or not motion_id.strip():
            return self._fail(Result.fail("底盘未返回有效的速度控制 ID", data=started.data))
        self._motion_id = motion_id
        return Result.ok("底盘速度控制运行中", data={**data, "running": True})

    def on_cancel(self) -> Result:
        with self._lock:
            if self._result is None:
                self._fail(Result.fail("底盘速度控制已取消"))
            if self._stop_result is not None:
                return self._stop_result
            return Result.ok("底盘速度技能已结束")

    def on_is_finished(self) -> bool:
        return self._result is not None

    def _fail(self, result: Result) -> Result:
        self._result = result
        if self._motion_id is None or self.hardware is None:
            return self._result

        try:
            self._stop_result = self.hardware.stop_chassis_velocity(motion_id=self._motion_id)
        except Exception as exc:
            self._stop_result = Result.fail(f"停止底盘速度流失败，{exc}")

        data = result.data if isinstance(result.data, dict) else {}
        message = result.message or "底盘速度控制失败"
        if not self._stop_result.success:
            message = f"{message}，停止底盘速度流失败，{self._stop_result.message}"
        self._result = Result.fail(
            message, error_code=result.error_code, data={**data, "motion_id": self._motion_id}
        )
        return self._result

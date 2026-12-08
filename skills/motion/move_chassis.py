"""提交底盘导航任务并等待到达。"""

import math
import time
from dataclasses import dataclass, replace
from threading import Lock
from typing import Optional

from core.domain.chassis_options import MoveToTargetOptions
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
class MoveChassisParams(SkillParams):
    """相对本体或绝对地图目标，x/y 为米，theta 为度。"""

    skill_name: str = "move_chassis"
    mode: str = "relative"
    x: Optional[float] = None
    y: Optional[float] = None
    theta: Optional[float] = None
    options: Optional[MoveToTargetOptions] = None
    timeout: float = 60.0
    poll_interval: float = 0.2
    auto_switch_navigation: bool = True
    stop_on_terminate: bool = True


class MoveChassisSkill(SkillBase):
    """确认底盘导航模式，提交移动并等待服务确认到达。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__("move_chassis")
        self.hardware = hardware
        self._lock = Lock()
        self._navigation: Optional[MoveChassisParams] = None
        self._task_id = ""
        self._deadline = 0.0
        self._next_poll = 0.0
        self._progress: Optional[Result] = None
        self._result: Optional[Result] = None
        self._stop_result: Optional[Result] = None

    def initialize(self, params: SkillParams) -> Result:
        with self._lock:
            if self._task_id and self._result is None:
                return Result.fail("已有底盘导航任务在途，请先结束或取消")
            self._navigation = None
            self._task_id = ""
            self._progress = None
            self._result = None
            self._stop_result = None
            return super().initialize(params)

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, MoveChassisParams):
            return Result.fail("参数必须为 MoveChassisParams")
        if params.mode not in ("relative", "map"):
            return Result.fail("mode 必须为 relative 或 map")
        x, y, theta = map(_finite_number, (params.x, params.y, params.theta))
        if x is None or y is None or theta is None:
            return Result.fail("x、y、theta 必须为有限数")
        timeout = _finite_number(params.timeout)
        poll_interval = _finite_number(params.poll_interval)
        if timeout is None or timeout <= 0 or poll_interval is None or poll_interval <= 0:
            return Result.fail("timeout 和 poll_interval 必须为正的有限数")
        if params.options is not None and not isinstance(params.options, MoveToTargetOptions):
            return Result.fail("options 必须为 MoveToTargetOptions 或 None")
        if not isinstance(params.auto_switch_navigation, bool) or not isinstance(params.stop_on_terminate, bool):
            return Result.fail("auto_switch_navigation 和 stop_on_terminate 必须为布尔值")
        self._navigation = replace(
            params, x=x, y=y, theta=theta, timeout=timeout, poll_interval=poll_interval
        )
        return Result.ok()

    def start(self) -> Result:
        """提交任务，重复调用时返回现有任务的进度或终态。"""
        with self._lock:
            return self._start()

    def _start(self) -> Result:
        if self._result is not None:
            return self._result
        if self._progress is not None:
            return self._progress
        params = self._navigation
        if params is None:
            return Result.fail("底盘导航技能未成功初始化")

        try:
            control = self._ensure_navigation_mode(params.auto_switch_navigation)
            if not control.success:
                return self._fail(control)
            submitted = self.hardware.move_chassis(
                mode=params.mode, x=params.x, y=params.y, theta=params.theta, options=params.options
            )
        except KeyboardInterrupt:
            self._fail(Result.fail("提交底盘导航被中断"))
            raise
        except Exception as exc:
            return self._fail(Result.fail(f"提交底盘导航失败: {exc}"))
        if not submitted.success:
            return self._fail(submitted)

        data = submitted.data if isinstance(submitted.data, dict) else {}
        task_id = data.get("task_id")
        if not isinstance(task_id, str) or not task_id.strip():
            return self._fail(Result.fail("底盘已接受任务，但未返回 task_id", data=submitted.data))

        self._task_id = task_id.strip()
        self._next_poll = time.monotonic()
        self._deadline = self._next_poll + params.timeout
        self._progress = Result.ok(
            f"底盘导航任务已提交: {self._task_id}",
            data={**data, "task_id": self._task_id, "arrived": False},
        )
        return self._progress

    def execute(self) -> Result:
        """需要时启动任务，随后按间隔非阻塞查询。"""
        with self._lock:
            progress = self._start()
            if not progress.success or self._result is not None:
                return progress
            params = self._navigation
            assert params is not None

            now = time.monotonic()
            if now >= self._deadline:
                return self._fail(Result.fail(f"底盘导航等待超时: {self._task_id}"))
            if now < self._next_poll:
                return progress
            self._next_poll = now + params.poll_interval

            try:
                checked = self.hardware.check_chassis_arrived(
                    task_id=self._task_id, blocking=False, timeout=0.0
                )
            except Exception as exc:
                return self._fail(Result.fail(f"查询底盘到达失败: {exc}"))
            if not checked.success:
                return self._fail(checked)
            if isinstance(checked.data, dict) and checked.data.get("success") is False:
                return self._fail(Result.fail(checked.message, error_code=checked.error_code, data=checked.data))
            if not isinstance(checked.data, dict) or not isinstance(checked.data.get("arrived"), bool):
                return self._fail(Result.fail("底盘返回无效的 arrived 状态", data=checked.data))

            data = {**checked.data, "task_id": self._task_id}
            if data["arrived"]:
                self._result = Result.ok(f"底盘已到达: {self._task_id}", data=data)
                return self._result
            self._progress = Result.ok(f"底盘导航中: {self._task_id}", data=data)
            return self._progress

    def on_is_finished(self) -> bool:
        return self._result is not None

    def on_cancel(self) -> Result:
        with self._lock:
            if self._result is None:
                self._fail(Result.fail("底盘导航技能已取消"))
            if self._stop_result is not None:
                return self._stop_result
            return Result.ok("底盘导航技能已结束")

    def _ensure_navigation_mode(self, auto_switch: bool) -> Result:
        state = self.hardware.get_chassis_control_mode()
        if not state.success:
            return state
        mode = state.data.get("mode") if isinstance(state.data, dict) else None
        if type(mode) is not int or mode not in (0, 1):
            return Result.fail("底盘返回了未知的控制模式", data=state.data)
        if mode == 0:
            return state
        if not auto_switch:
            return Result.fail("底盘当前为外部控制模式，请切换底盘导航或启用 auto_switch_navigation")
        result = self.hardware.set_chassis_control_mode(mode=0)
        if result.success and isinstance(result.data, dict) and result.data.get("mode") == 1:
            return Result.fail("底盘控制模式仍为外部控制", data=result.data)
        return result

    def _fail(self, failure: Result) -> Result:
        self._result = failure
        if not self._task_id:
            return self._result
        data = failure.data if isinstance(failure.data, dict) else {}
        message = failure.message or "底盘导航失败"
        if self._navigation is not None and self._navigation.stop_on_terminate:
            try:
                stopped = self.hardware.set_chassis_control_mode(mode=1)
            except Exception as exc:
                stopped = Result.fail(str(exc))
            if stopped.success:
                self._stop_result = Result.ok("已切换到外部控制以停止在途导航", data=stopped.data)
            else:
                self._stop_result = Result.fail(
                    f"停止底盘导航失败: {stopped.message}", error_code=stopped.error_code, data=stopped.data
                )
            message = f"{message}，{self._stop_result.message}"
        self._result = Result.fail(
            message, error_code=failure.error_code, data={**data, "task_id": self._task_id, "arrived": False}
        )
        return self._result

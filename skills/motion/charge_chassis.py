"""读取本轮电量，仅在低于阈值时回充并等待底盘自主退桩。"""

import time
from dataclasses import dataclass, replace
from enum import Enum
from threading import Event, Lock
from typing import Callable, Optional

from core.common.logger import get_logger
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.motion._chassis_navigation import ensure_navigation_mode, finite_number, stop_navigation
from skills.skill_base import SkillBase
from skills.state.get_chassis_battery import GetChassisBatteryParams, GetChassisBatterySkill

logger = get_logger(__name__)

_POLL_INTERVAL = 0.2
_FEEDBACK_TIMEOUT = 10.0


class ChargePhase(str, Enum):
    """回充任务阶段，独立于底盘厂家电池消息的数值编码。"""

    UNKNOWN = "UNKNOWN"
    NOT_REQUIRED = "NOT_REQUIRED"
    DOCKING = "DOCKING"
    CHARGING = "CHARGING"
    UNDOCKING = "UNDOCKING"
    UNDOCKED = "UNDOCKED"
    FAILED = "FAILED"


@dataclass(init=False)
class ChargeChassisParams(SkillParams):
    """chassis_battery_low 为电量百分比阈值。回桩与退桩分别计时。"""

    enable: bool
    dock_timeout: float
    undock_timeout: float
    chassis_battery_low: float

    def __init__(
        self, enable: bool = True, dock_timeout: float = 300.0,
        undock_timeout: float = 300.0, chassis_battery_low: float = 30.0,
    ) -> None:
        super().__init__(skill_name="charge_chassis", timeout=dock_timeout)
        self.enable = enable
        self.dock_timeout = dock_timeout
        self.undock_timeout = undock_timeout
        self.chassis_battery_low = chassis_battery_low


class ChargeChassisSkill(SkillBase):
    """回充和退桩共用同一组反馈，确认充电后只监测底盘自主动作。"""

    def __init__(self, hardware: IHardware, *, skip_requested: Optional[Callable[[], bool]] = None) -> None:
        super().__init__("charge_chassis")
        self.hardware = hardware
        self._lock = Lock()
        self._cancelled = Event()
        self._skip_requested = skip_requested
        self._skipped = False
        self._battery: Optional[GetChassisBatterySkill] = None
        self._command: Optional[ChargeChassisParams] = None
        self._prepared = False
        self._stop_needed = False
        self._undocked = False
        self._submitted_at = self._deadline = self._next_poll = 0.0
        self._charging_since: Optional[float] = None
        self._last_sample: Optional[float] = None
        self._undock_since: Optional[float] = None
        self._progress: Optional[Result] = None
        self._result: Optional[Result] = None
        self._cleanup: Optional[Result] = None

    def initialize(self, params: SkillParams) -> Result:
        with self._lock:
            if self._prepared or self._battery is not None:
                return Result.fail("已有底盘回充任务在途，请先结束或取消")
            self._cancelled.clear()
            self._skipped = False
            self._command = None
            self._charging_since = self._last_sample = self._undock_since = None
            self._progress = self._result = self._cleanup = None
            self._stop_needed = False
            self._undocked = False
            initialized = super().initialize(params)
            if not initialized.success:
                return self._finish(initialized)
            return initialized

    def on_initialize(self, params: SkillParams) -> Result:
        if not isinstance(params, ChargeChassisParams):
            return Result.fail("参数必须为 ChargeChassisParams")
        if not isinstance(params.enable, bool):
            return Result.fail("enable 必须为布尔值")
        if not params.enable:
            self._result = Result.ok("已跳过底盘回充", data={"chassis_status": ChargePhase.UNKNOWN.value})
            return self._result
        dock = finite_number(params.dock_timeout)
        undock = finite_number(params.undock_timeout)
        if dock is None or dock <= 0 or undock is None or undock <= 0:
            return Result.fail("dock_timeout 和 undock_timeout 必须为正的有限秒数")
        threshold = finite_number(params.chassis_battery_low)
        if threshold is None or not 0 <= threshold <= 100:
            return Result.fail("chassis_battery_low 必须是 0 到 100 的电量百分比")
        self._command = ChargeChassisParams(
            dock_timeout=dock, undock_timeout=undock, chassis_battery_low=threshold,
        )
        return Result.ok(data={"chassis_status": ChargePhase.UNKNOWN.value})

    def start(self) -> Result:
        """等待新电量，低于阈值时提交一次请求，重复调用返回本轮进度或终态。"""
        with self._lock:
            return self._start()

    def _submission_cancelled(self) -> bool:
        # 正常收尾仅阻止新回充。指令已受理后不再读取此信号。
        if self._cancelled.is_set():
            return True
        if self._skip_requested is not None and self._skip_requested():
            self._skipped = True
        return self._skipped

    def _abort_submission(self, failure: Optional[Result] = None) -> Result:
        """区分循环正常收尾和强制取消。清理失败仍需向上报告。"""
        if self._skipped and not self._cancelled.is_set():
            return self._finish(Result.ok(
                "当前任务正在收尾，跳过回充", data={"chassis_status": ChargePhase.UNKNOWN.value},
            ))
        return self._finish(failure or Result.fail("底盘回充已取消"))

    def _check_battery(self, threshold: float) -> Optional[Result]:
        """返回等待或终态结果。仅本轮新读数严格低于阈值时继续预检。"""
        if self._battery is None:
            self._battery = GetChassisBatterySkill(self.hardware)
            initialized = self._battery.initialize(GetChassisBatteryParams(timeout=_FEEDBACK_TIMEOUT))
            if not initialized.success:
                return self._finish(initialized)
        reading = self._battery.execute()
        if not reading.success:
            return self._finish(reading)
        if not self._battery.is_finished():
            return Result.ok(reading.message, data={"chassis_status": ChargePhase.UNKNOWN.value})
        percentage = reading.data["chassis_battery"]
        if percentage >= threshold:
            return self._finish(Result.ok(
                f"底盘电量 {percentage:g}%，达到或超过阈值 {threshold:g}%，无需回充",
                data={"chassis_status": ChargePhase.NOT_REQUIRED.value},
            ))
        logger.info("底盘电量 %s%% 低于阈值 %s%%，准备回充", percentage, threshold)
        self._battery = None
        return None

    def _start(self) -> Result:
        if self._result is not None:
            return self._result
        if self._progress is not None:
            return self._progress
        params = self._command
        if params is None:
            return Result.fail("底盘回充技能未成功初始化")
        try:
            if self._submission_cancelled():
                return self._abort_submission()
            reading = self._check_battery(params.chassis_battery_low)
            if reading is not None:
                return reading
            if self._submission_cancelled():
                return self._abort_submission()
            prepared = self.hardware.prepare_chassis_charge(wait_for_undock=True)
            if not prepared.success:
                return self._finish(prepared)
            self._prepared = True
            if self._submission_cancelled():
                return self._abort_submission()
            mode = ensure_navigation_mode(
                self.hardware, auto_switch=True, cancelled=self._submission_cancelled
            )
            if not mode.success:
                return self._abort_submission(mode)
            self._stop_needed = mode.data["switched"]
            if not mode.data["confirmed"]:
                confirmed = ensure_navigation_mode(self.hardware, auto_switch=False)
                if not confirmed.success:
                    return self._finish(confirmed)
            if self._submission_cancelled():
                return self._abort_submission()

            # 服务没有任务 ID。传输中断可能发生在底盘已受理之后，不能重发。
            self._stop_needed = True
            self._submitted_at = time.monotonic()
            submitted = self.hardware.charge_chassis(cancelled=self._submission_cancelled)
            if not submitted.success:
                uncertain = isinstance(submitted.data, dict) and submitted.data.get("uncertain") is True
                self._stop_needed = mode.data["switched"] or uncertain
                return self._finish(submitted) if uncertain else self._abort_submission(submitted)
        except KeyboardInterrupt:
            self._finish(Result.fail("提交底盘回充被中断"))
            raise
        except Exception as exc:
            return self._finish(Result.fail(f"提交底盘回充失败: {exc}"))

        self._next_poll = time.monotonic()
        self._deadline = self._next_poll + params.dock_timeout
        self._progress = Result.ok("底盘回充中，等待确认开始充电", data={"chassis_status": ChargePhase.DOCKING.value})
        return self._progress

    def execute(self) -> Result:
        """按间隔查询，调用方通过 is_finished() 区分等待和成功。"""
        with self._lock:
            progress = self._start()
            if not progress.success or self._result is not None or not self._prepared:
                return progress
            params = self._command
            assert params is not None
            now = time.monotonic()
            if not self.charging_confirmed and now >= self._deadline:
                return self._finish(Result.fail("底盘回充超时，未确认开始充电"))
            try:
                if now >= self._next_poll:
                    self._next_poll = now + _POLL_INTERVAL
                    progress = self._poll()
                    if not progress.success:
                        return self._finish(progress)
                    self._progress = progress
                if not self.charging_confirmed:
                    return progress
                error = self._wait_timeout(params, time.monotonic())
                if error is not None:
                    return self._finish(error)
                return self._finish(progress) if self._undocked else progress
            except KeyboardInterrupt:
                self._finish(Result.fail("底盘回充等待被中断"))
                raise
            except Exception as exc:
                return self._finish(Result.fail(f"查询底盘回充状态失败: {exc}"))

    @property
    def charging_confirmed(self) -> bool:
        """本次指令是否已确认过开始充电，退桩后仍为真。"""
        return self._charging_since is not None

    def _poll(self) -> Result:
        assert self._progress is not None
        if not self.charging_confirmed:
            checked = self.hardware.check_chassis_charge()
            if not checked.success:
                if isinstance(checked.data, dict) and checked.data.get("charging") is True:
                    self._stop_needed = False
                    self._charging_since = time.monotonic()
                return checked
            data = checked.data
            if not isinstance(data, dict) or not isinstance(data.get("charging"), bool) or data.get("success") is False:
                return Result.fail("底盘返回无效的充电状态", data=data)
            if not data["charging"]:
                return self._progress

            # 确认充电后只读监测。取消、断流或退桩超时均不能再切换控制权。
            self._stop_needed = False
            self._charging_since = time.monotonic()
            self._progress = Result.ok("等待底盘充电完成", data={"chassis_status": ChargePhase.CHARGING.value})

        sample = self.hardware.check_chassis_undock()
        if sample.success:
            return self._accept_undock_sample(sample.data, time.monotonic())
        if sample.error_code == "UNDOCK_PENDING":
            return self._progress
        return sample

    def _wait_timeout(self, params: ChargeChassisParams, now: float) -> Optional[Result]:
        assert self._charging_since is not None
        if self._undock_since is not None and now - self._undock_since >= params.undock_timeout:
            return Result.fail(f"等待自动退桩超时（{params.undock_timeout:g} 秒）")
        last = self._last_sample if self._last_sample is not None else self._charging_since
        if now - last >= _FEEDBACK_TIMEOUT:
            return Result.fail(f"连续 {_FEEDBACK_TIMEOUT:g} 秒未收到有效的退桩反馈")
        return None

    def _accept_undock_sample(self, data: object, now: float) -> Result:
        assert self._progress is not None
        if not isinstance(data, dict) or "undock_started_at" not in data or type(data.get("undocked")) is not bool:
            return Result.fail("底盘返回无效的退桩状态")
        stamp, start = data.get("received_at"), data["undock_started_at"]
        full = data.get("full_at")
        pct = data.get("percentage")
        if type(pct) not in (int, float) or not 0 <= pct <= 100:
            return Result.fail("底盘电量百分比无效")
        if type(stamp) not in (int, float) or not self._submitted_at <= stamp <= now:
            return Result.fail("退桩反馈接收时间无效")
        # 首次满电就限制等待时长。保持 CHARGING，直到收到实际退桩反馈。
        if full is None and pct == 100:
            full = now
        for event in (full, start):
            if event is None:
                continue
            if type(event) not in (int, float) or not self._submitted_at <= event <= now:
                return Result.fail("退桩计时起点无效")
            if self._undock_since is None or event < self._undock_since:
                self._undock_since = event
        if start is not None:
            self._progress = Result.ok("等待底盘自动退桩", data={"chassis_status": ChargePhase.UNDOCKING.value})
        elif data["undocked"]:
            return Result.fail("缺少本轮退桩计时起点")
        # 联合反馈中最早的一路决定新鲜度，缓存和重复帧不刷新计时。
        if self._last_sample is not None and stamp <= self._last_sample:
            return self._progress
        self._last_sample = stamp
        if data["undocked"]:
            self._undocked = True
            return Result.ok("底盘已自动退桩并停稳", data={"chassis_status": ChargePhase.UNDOCKED.value})
        return self._progress

    def on_is_finished(self) -> bool:
        return self._result is not None

    def on_cancel(self) -> Result:
        # 预检、控制权交接和服务发现可能仍在等待，先通知提交路径。
        self._cancelled.set()
        with self._lock:
            if self._result is None:
                self._finish(Result.fail("底盘回充技能已取消"))
            return self._cleanup or Result.ok("底盘回充技能已结束")

    def _finish(self, result: Result) -> Result:
        """所有出口只释放自己的反馈资源。确认充电后不切换控制权或退桩。"""
        self._battery = None
        if self._prepared:
            assert self._command is not None
            # 已切入导航模式但因正常收尾未发回充指令时，也需交还底盘控制权。
            if self._stop_needed:
                self._cleanup = stop_navigation(self.hardware)
                result = replace(result, success=result.success and self._cleanup.success,
                                 message=f"{result.message}，{self._cleanup.message}")
            self._prepared = False
            try:
                closed = self.hardware.close_chassis_charge()
            except Exception as exc:
                closed = Result.fail(f"释放底盘回充反馈失败: {exc}")
            if not closed.success:
                self._cleanup = closed
                result = replace(result, success=False, message=f"{result.message}，{closed.message}")
        if not result.success:
            result = replace(result, data={"chassis_status": ChargePhase.FAILED.value})
        self._result = result
        return result

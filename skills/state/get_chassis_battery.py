"""读取本次查询开始后的首帧有效底盘电量。"""

import time
from dataclasses import dataclass
from typing import Optional

from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.motion._chassis_navigation import finite_number
from skills.skill_base import SkillBase


@dataclass(init=False)
class GetChassisBatteryParams(SkillParams):
    """timeout 为等待新电量反馈的最长秒数。"""

    enable: bool

    def __init__(self, enable: bool = True, timeout: float = 10.0) -> None:
        super().__init__(skill_name="get_chassis_battery", timeout=timeout)
        self.enable = enable


class GetChassisBatterySkill(SkillBase):
    """每次初始化取一次新电量，后续调用复用本次查询结果。"""

    def __init__(self, hardware: IHardware) -> None:
        super().__init__("get_chassis_battery")
        self.hardware = hardware
        self._timeout: Optional[float] = None
        self._result: Optional[Result] = None
        self._started = 0.0

    def on_initialize(self, params: SkillParams) -> Result:
        self._timeout = self._result = None
        if not isinstance(params, GetChassisBatteryParams):
            return Result.fail("参数必须为 GetChassisBatteryParams")
        if not isinstance(params.enable, bool):
            return Result.fail("enable 必须为布尔值")
        if not params.enable:
            self._result = Result.ok("已跳过底盘电量查询", data={"chassis_battery": None})
            return self._result
        timeout = finite_number(params.timeout)
        if timeout is None or timeout <= 0:
            return Result.fail("电量反馈超时必须为正的有限秒数")
        self._timeout = timeout
        self._started = time.monotonic()
        return Result.ok()

    def execute(self) -> Result:
        if self._result is not None:
            return self._result
        if self._timeout is None:
            return Result.fail("底盘电量查询未成功初始化")
        try:
            result = self._read(self._timeout)
        except Exception as exc:
            result = Result.fail(f"读取底盘电量失败: {exc}")
        if not result.success or result.data is not None:
            self._result = result
        return result

    def _read(self, timeout: float) -> Result:
        if time.monotonic() - self._started >= timeout:
            return Result.fail(f"连续 {timeout:g} 秒未收到新的底盘电量反馈")
        sample = self.hardware.get_chassis_battery()
        if sample.success:
            data = sample.data if isinstance(sample.data, dict) else {}
            pct, stamp = data.get("percentage"), data.get("received_at")
            if type(pct) not in (int, float) or not 0 <= pct <= 100:
                return Result.fail("底盘返回无效的电量百分比")
            if type(stamp) not in (int, float) or not 0 <= stamp <= time.monotonic():
                return Result.fail("底盘电量接收时间无效")
            if stamp >= self._started:
                return Result.ok(f"底盘电量 {pct}%", data={"chassis_battery": float(pct)})
        elif sample.error_code != "BATTERY_PENDING":
            return Result.fail(sample.message, error_code=sample.error_code)

        return Result.ok("等待新的底盘电量反馈")

    def on_is_finished(self) -> bool:
        return self._result is not None

    def on_cancel(self) -> Result:
        if self._result is None:
            self._result = Result.fail("已取消底盘电量查询")
        return Result.ok()

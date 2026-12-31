"""底盘导航与自动回充共用的参数校验和控制权切换。"""

import math
from typing import Callable, Optional

from core.domain.result import Result
from core.interfaces.i_hardware import IHardware


def finite_number(value: Optional[float]) -> Optional[float]:
    if isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def ensure_navigation_mode(
    hardware: IHardware, auto_switch: bool, *, cancelled: Optional[Callable[[], bool]] = None
) -> Result:
    """检查导航模式，区分控制权切换请求和实际回读。"""
    state = hardware.get_chassis_control_mode()
    if not state.success:
        return state
    mode = state.data.get("mode") if isinstance(state.data, dict) else None
    if type(mode) is not int or mode not in (0, 1):
        return Result.fail("底盘返回了未知的控制模式", data=state.data)
    if mode == 0:
        return Result.ok(data={"switched": False, "confirmed": True})
    if not auto_switch:
        return Result.fail("底盘当前为外部控制模式，请切换底盘导航或启用 auto_switch_navigation")
    if cancelled is not None and cancelled():
        return Result.fail("已取消底盘控制权切换")
    result = hardware.set_chassis_control_mode(mode=0)
    if not result.success:
        return result
    data = result.data if isinstance(result.data, dict) else {}
    if data.get("mode") == 1:
        return Result.fail("底盘控制模式仍为外部控制", data=result.data)
    # ROS 管理器读不到状态时会把请求的 mode 回填到结果中。
    confirmed = type(data.get("mode")) is int and data["mode"] == 0 and data.get("state_after", False) is False
    return Result.ok(data={"switched": True, "confirmed": confirmed})


def stop_navigation(hardware: IHardware) -> Result:
    """切到外部控制，尝试停止在途导航。"""
    try:
        stopped = hardware.set_chassis_control_mode(mode=1)
    except Exception as exc:
        return Result.fail(f"停止底盘导航失败: {exc}")
    if stopped.success:
        return Result.ok("已切换到外部控制以停止在途导航", data=stopped.data)
    return Result.fail(f"停止底盘导航失败: {stopped.message}", error_code=stopped.error_code, data=stopped.data)

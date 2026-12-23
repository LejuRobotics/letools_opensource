"""ROS-free DHPG feedback types and command validation."""

import math
from dataclasses import dataclass
from enum import IntEnum
from numbers import Real
from typing import Optional


class DhpgGripState(IntEnum):
    """夹爪驱动报告的状态。"""

    ERROR = -1
    UNKNOWN = 0
    MOVING = 1
    REACHED = 2
    GRABBED = 3
    DROPPED = 4


@dataclass(frozen=True)
class DhpgClawState:
    """单侧夹爪的反馈开合度和状态。"""

    position_pct: float
    state: DhpgGripState


@dataclass(frozen=True)
class DhpgState:
    """同一帧的双侧夹爪快照。stamp 为 ROS 时间，received_at 为本机单调时钟。"""

    left: DhpgClawState
    right: DhpgClawState
    feedback_sequence: Optional[int]
    stamp: float
    received_at: float


def _finite_number(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} 必须为有限数字")
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} 必须为有限数字") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name} 必须为有限数字")
    return number


def validate_dhpg_command(
    left_position_pct: float,
    right_position_pct: float,
    speed: Optional[float] = None,
    current: Optional[float] = None,
) -> None:
    """校验双侧百分比目标、速度百分比和兼容电流输入。"""
    for name, position in (("left_position_pct", left_position_pct), ("right_position_pct", right_position_pct)):
        if not 0.0 <= _finite_number(position, name) <= 100.0:
            raise ValueError(f"{name} 必须在 0 到 100 之间")
    if speed is not None and not 1.0 <= _finite_number(speed, "speed") <= 100.0:
        raise ValueError("speed 必须在 1 到 100 之间")
    # 下位机从 effort=20 起按力百分比解释，电流不能落入该区间。
    if current is not None and not 0.0 <= _finite_number(current, "current") < 20.0:
        raise ValueError("current 必须大于等于 0 且小于 20 A")

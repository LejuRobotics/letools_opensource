"""轮式躯干与手臂组合目标的输入校验，使用 m、deg、s。"""

import math
from typing import List, Optional


# 同一组内的规划器控制相同部位。
_PLANNERS = {
    2: ("躯干", 4),
    3: ("躯干", 4),
    4: ("左臂", 6),
    5: ("右臂", 6),
    6: ("左臂", 6),
    7: ("右臂", 6),
    8: ("左臂", 7),
    9: ("右臂", 7),
}


def _finite_number(value: float, label: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{label} 必须为有限数字")
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{label} 必须为有限数字") from exc
    if not math.isfinite(number):
        raise ValueError(f"{label} 必须为有限数字")
    return number


def _positive_duration(value: float, label: str) -> float:
    duration = _finite_number(value, label)
    if duration <= 0:
        raise ValueError(f"{label} 必须为大于0的秒数")
    return duration


def validate_timed_multi_command(
    commands: List[dict], desire_time: Optional[float] = None, is_sync: bool = True,
) -> List[dict]:
    """复制一个躯干目标与至少一侧手臂目标，保留提交顺序。"""
    if type(is_sync) is not bool:
        raise ValueError("is_sync 必须为bool")
    if not isinstance(commands, (list, tuple)) or not commands:
        raise ValueError("commands 必须为非空指令列表")
    if desire_time is not None:
        desire_time = _positive_duration(desire_time, "desire_time")

    normalized = []
    selected = {}
    for position, command in enumerate(commands):
        label = f"commands[{position}]"
        if not isinstance(command, dict):
            raise ValueError(f"{label} 必须为指令对象")
        index = command.get("planner_index")
        if type(index) is not int or index not in _PLANNERS:
            raise ValueError(f"{label}.planner_index 必须为 2 到 9 的整数")
        part, size = _PLANNERS[index]
        if part in selected:
            raise ValueError(f"{part}规划器 {selected[part]} 与 {index} 不能同时提交")
        selected[part] = index
        vector = command.get("cmd_vec")
        if not isinstance(vector, (list, tuple)) or len(vector) != size:
            raise ValueError(f"{label}.cmd_vec (planner {index}) 必须为{size}维目标")
        duration = _positive_duration(command.get("desire_time", desire_time), f"{label}.desire_time")
        normalized.append({
            "planner_index": index,
            "cmd_vec": [_finite_number(value, f"{label}.cmd_vec") for value in vector],
            "desire_time": duration,
        })
    if "躯干" not in selected:
        raise ValueError("组合必须包含一个躯干目标，使用规划器 2 或 3")
    left, right = selected.get("左臂"), selected.get("右臂")
    if left is None and right is None:
        raise ValueError("组合必须包含至少一侧手臂目标")
    if (left, right) in ((4, 7), (6, 5)):
        raise ValueError("双臂末端位姿必须使用相同坐标系，世界系 4/5 与局部系 6/7 不能混用")
    return normalized

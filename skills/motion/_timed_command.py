"""Read the duration used by public timed motion skills."""

import math
from typing import Optional

from core.domain.result import Result


def planning_duration(result: Result, requested_duration: Optional[float]) -> float:
    """Use the controller's duration, falling back when the field is absent."""
    data = result.data if isinstance(result.data, dict) else {}
    duration = data.get("actual_time", requested_duration)
    try:
        if isinstance(duration, bool):
            raise ValueError("actual_time 不能为 bool")
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("actual_time 必须为非负有限秒数")
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"规划时长无效: {exc}") from exc
    return duration

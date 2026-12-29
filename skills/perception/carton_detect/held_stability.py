"""码垛手持箱的帧间关联与入窗检查。只在同一检测阶段内使用历史，不外推四角。"""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np


# 640×480 参考分辨率，门限作用于滑窗前的实测框。
MAX_GAP_S = 0.4
EDGE_STEP_PX = 16.0
CORNER_STEP_PX = 24.0
TOP_SWITCH_PX = 8.0
ANGLE_STEP_DEG = 5.0
SIZE_STEP_RATIO = 0.12
CONFIRM_FRAMES = 3
# 遮挡会让单侧连续多帧拉长，另三边仍然稳定，不能按整箱运动快速换框。
EDGE_CONFIRM_FRAMES = 6


def _distance(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.linalg.norm(a - b, axis=1).max())


def _usable(q: np.ndarray) -> bool:
    """右下、左下、左上、右上。允许部分出画，不接受翻转、塌缩的 OBB。"""
    if q.shape != (4, 2) or not np.isfinite(q).all():
        return False
    right, down = q[0] - q[1], q[1] - q[2]
    area = right[0] * down[1] - right[1] * down[0]
    return (right[0] > 0 and down[1] > 0
            and area > 0.15 * max(right @ right, down @ down))


def plausible_refinement(raw: np.ndarray, refined: np.ndarray) -> bool:
    """深度只能沿原高度方向收缩。旋转框即使上下边翻转，外接框仍可能很高。"""
    down = raw[1] - raw[2]
    height2 = down @ down
    return _usable(refined) and 0.5 * height2 <= (refined[1] - refined[2]) @ down <= height2


def _jump(prev: np.ndarray, q: np.ndarray, scale: float) -> str:
    # 沿各边的法向测中点位移。区分一条边异常伸缩与两条对边一起平移。
    edges = np.roll(prev, -1, axis=0) - prev
    delta = q - prev
    mid = (delta + np.roll(delta, -1, axis=0)) * 0.5
    offsets = np.abs(edges[:, 0] * mid[:, 1] - edges[:, 1] * mid[:, 0])
    lengths = np.linalg.norm(edges, axis=1)
    offsets = np.sort(offsets / lengths)
    a, b = prev[0] - prev[1], q[0] - q[1]
    angle = abs(math.degrees(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b)))
    if angle > ANGLE_STEP_DEG:
        return 'held_angle_jump'
    if offsets[-1] > EDGE_STEP_PX * scale and offsets[-2] < 5.0 * scale:
        return 'held_edge_jump'
    sizes = np.linalg.norm(q[1:3] - q[:2], axis=1)
    if np.any(np.abs(sizes / lengths[:2] - 1) > SIZE_STEP_RATIO):
        return 'held_size_jump'
    if _distance(prev, q) > CORNER_STEP_PX * scale:
        return 'held_corner_jump'
    return ''


class HeldBoxTracker:
    """单工作线程持有。历史只参与选择和拒绝，放行的始终是本次采集的框。"""

    def __init__(self) -> None:
        self._epoch = None
        self._stamp = 0.0
        self._seen = 0.0
        self._scale = 1.0
        self._raw = self._accepted = None
        self._using_top = False
        self.clear_pending()

    def begin(self, stamp: float, shape: Tuple[int, int], generation: int) -> str:
        """返回 skip / reset / next。reset 时调用方必须同时清空输出滑窗。"""
        epoch = (generation, shape)
        if not math.isfinite(stamp) or stamp <= 0 or (
                epoch == self._epoch and stamp <= self._stamp):
            return 'skip'
        self._stamp = stamp
        if epoch != self._epoch or (self._accepted is not None and stamp - self._seen > MAX_GAP_S):
            self._epoch = epoch
            self._scale = min(shape[1] / 640.0, shape[0] / 480.0)
            self._raw = self._accepted = None
            self._using_top = False
            self.clear_pending()
            return 'reset'
        return 'next'

    def select(self, scored: Sequence[Tuple[dict, float, dict]]) -> Optional[dict]:
        """只在已经过滤类别的候选中关联。原打分选到远处时优先匹配原手持箱。"""
        usable = [(d, score) for d, score, _ in scored if _usable(d['corners_uv'])]
        if not usable:
            return None
        if self._raw is not None and len(usable) > 1:
            nearest = min((d for d, _ in usable), key=lambda d: _distance(self._raw, d['corners_uv']))
            if _distance(self._raw, nearest['corners_uv']) <= CORNER_STEP_PX * self._scale:
                return nearest
        return max(usable, key=lambda item: item[1])[0]

    def check(self, raw: np.ndarray, q: np.ndarray, *, top_source: Optional[bool] = None) -> str:
        """检查修正后的框。异常须连续多帧与第一帧一致才重锁，避免逐帧漂移。"""
        if not _usable(q):
            self.clear_pending()
            return 'held_degenerate'
        self._seen = self._stamp
        if self._accepted is not None:
            reason = _jump(self._accepted, q, self._scale)
            # 码垛时即使仅右上角移动十余像素，也足以改变右边中点。单独确认来源切换，
            # 同一来源的正常运动仍沿用原来的门限。
            if (not reason and top_source is not None and top_source != self._using_top
                    and _distance(self._accepted, q) > TOP_SWITCH_PX * self._scale):
                reason = 'held_top_switch'
            if reason:
                if (self._pending is None or self._pending_source != top_source
                        or _distance(self._pending, q) > EDGE_STEP_PX * self._scale):
                    self.clear_pending()
                    self._pending = q.copy()
                    self._pending_source = top_source
                self._count += 1
                # 另一条边轻微抖动可能改变异常分类，同组确认不能因此提前结束。
                if reason == 'held_edge_jump':
                    self._required = EDGE_CONFIRM_FRAMES
                if self._count < self._required:
                    return reason
        self._raw, self._accepted = raw.copy(), q.copy()
        self.clear_pending()
        return ''

    def check_with_top(self, raw: np.ndarray, baseline: np.ndarray,
                       top: Optional[np.ndarray], *, guard_switch: bool = True) -> Tuple[bool, str]:
        """返回 (是否采用精修框, 拒绝原因)。只输出本帧实测，不复用上一帧修正量。"""
        candidate = top if top is not None else baseline
        reason = self.check(raw, candidate, top_source=(top is not None) if guard_switch else None)
        if not reason:
            self._using_top = top is not None
        elif (top is not None and not self._using_top and self._accepted is not None
              and _usable(baseline) and not _jump(self._accepted, baseline, self._scale)):
            # 从原框升级到透视框可能一次移动 30px。确认期间本帧原框若仍稳定，
            # 就继续用它，并保留精修候选的连续计数。反向降级不放宽检查。
            self._raw, self._accepted = raw.copy(), baseline.copy()
            return False, ''
        return top is not None and not reason, reason

    def clear_pending(self) -> None:
        """结束或中断异常框的连续确认，不影响上一次可信的测量。"""
        self._pending = None
        self._pending_source = None
        self._count = 0
        self._required = CONFIRM_FRAMES

"""V2 固定平面检测的单帧历史。每个检测器独立持有，不向下游复用上一帧位姿。"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .geom import CameraIntrinsics, _corners_mm, _project_px


# 只对连续采集的图像做比较。阈值对应 640×480，随分辨率缩放。
MAX_GAP_S = 0.4
LOCAL_JUMP_PX = 16.0
POSE_STEP_PX = 24.0
MOTION_ERROR_PX = 10.0
PAIR_MARGIN = 0.08
FULL_CONFIRM_FRAMES = 3


def _project_keypoints(frame: dict, k: CameraIntrinsics) -> np.ndarray:
    """与模型编号一致，从左下角开始沿每条物理边取起点及两个三等分点。"""
    corners = _corners_mm(frame, frame['W'], frame['H'])
    step = (np.roll(corners, -1, axis=0) - corners) / 3.0
    points = corners[:, None, :] + np.arange(3)[None, :, None] * step[:, None, :]
    return _project_px(points.reshape(12, 3), k)


@dataclass(frozen=True)
class PoseHistory:
    stamp_s: float
    xy: np.ndarray
    confidence: np.ndarray
    projected: np.ndarray
    pair: Optional[Tuple[int, int]]
    full_count: int

    @classmethod
    def from_result(cls, stamp_s: float, frame: dict, diag: dict,
                    k: CameraIntrinsics) -> PoseHistory:
        """仅在本帧解算成功后调用。异常点不作为下一帧的运动参照。"""
        confidence = np.array(diag['keypoints_conf'], dtype=float)
        confidence[diag.get('excluded_kp', [])] = -1.0
        pair = diag['selected_edges']
        return cls(stamp_s, np.asarray(diag['keypoints_uv'], float), confidence,
                   _project_keypoints(frame, k), tuple(pair) if pair else None,
                   diag.get('full_count', 0))

    def continuous(self, stamp_s: float) -> bool:
        return 0.0 < stamp_s - self.stamp_s <= MAX_GAP_S

    def filter_points(self, xy: np.ndarray, confidence: np.ndarray, kconf: float,
                      w: int, h: int) -> Tuple[np.ndarray, np.ndarray, list]:
        """去掉相机整体运动后，只屏蔽少数显著偏离的点，不平滑真实运动。

        两点拟合的直线即使有一个点跳变也没有残差，故在拟合前检查。
        预测位置只供缺角兜底及原点消歧，置信度置负的点不参与本帧拟合。
        """
        delta = xy - self.xy
        common = ((confidence >= kconf) & (self.confidence >= kconf)
                  & np.isfinite(delta).all(axis=1))
        if np.count_nonzero(common) < 5:
            return xy, confidence, []
        motion = np.median(delta[common], axis=0)
        residual = np.linalg.norm(delta - motion, axis=1)
        median = np.median(residual[common])
        mad = np.median(np.abs(residual[common] - median))
        # 相机旋转/远近变化也会产生非一致位移，离散度大时保留原检测。
        floor = LOCAL_JUMP_PX * min(w / 640.0, h / 480.0)
        limit = max(floor, median + 6.0 * mad, 2.5 * median)
        bad = np.flatnonzero(common & (residual > limit))
        if not 0 < len(bad) <= 2:
            return xy, confidence, []
        hint, fit_conf = xy.copy(), confidence.copy()
        hint[bad] = self.xy[bad] + motion
        fit_conf[bad] = -1.0
        return hint, fit_conf, bad.tolist()

    def motion_conflict(self, frame: dict, k: CameraIntrinsics, xy: np.ndarray,
                        confidence: np.ndarray, kconf: float, w: int, h: int) -> Optional[dict]:
        """只拒绝投影大跳、多个点不支持且至少一个点严重偏离的解。"""
        shift = _project_keypoints(frame, k) - self.projected
        step = float(np.median(np.linalg.norm(shift[::3], axis=1)))
        scale = min(w / 640.0, h / 480.0)
        if step <= POSE_STEP_PX * scale:
            return None
        error = xy - self.xy - shift
        common = ((confidence >= kconf) & (self.confidence >= kconf)
                  & np.isfinite(error).all(axis=1))
        if np.count_nonzero(common) < 5:
            return None
        residuals = np.linalg.norm(error[common], axis=1)
        inconsistent = int(np.count_nonzero(residuals > MOTION_ERROR_PX * scale))
        # 局部遮挡下若整组偏差都小于单点跳变门限，保留本帧，例如转动时的透视变化。
        peak = float(np.max(residuals))
        if (inconsistent < 3 or 3 * inconsistent <= len(residuals)
                or peak <= LOCAL_JUMP_PX * scale):
            return None
        return dict(step_px=step, step_limit_px=POSE_STEP_PX * scale,
                    peak_px=peak, peak_limit_px=LOCAL_JUMP_PX * scale,
                    conflict_points=inconsistent, common_points=len(residuals),
                    error_limit_px=MOTION_ERROR_PX * scale)

"""限量保存手持箱精修失败帧，用检测器实际使用的 RGB、配准深度和标定回放。"""

import json
import math
import threading
import time
from collections import deque
from pathlib import Path
from typing import Callable
from uuid import uuid4

import numpy as np


class TopFailureCapture:
    """只缓存不可变图像引用。解码、压缩和写盘由独立线程完成，队满丢弃新样本。"""

    def __init__(self, directory: Path, to_bgr: Callable[[object], np.ndarray], *,
                 limit: int, interval_s: float) -> None:
        self._directory = Path(directory)
        self._to_bgr = to_bgr
        self._remaining = limit
        self._interval = max(0., interval_s)
        self._next = 0.
        self._colors = deque(maxlen=12)
        self._pending = deque(maxlen=2)
        self._condition = threading.Condition()
        self._worker = None
        if limit > 0:
            self._worker = threading.Thread(target=self._run, name='box-top-capture', daemon=True)
            self._worker.start()

    def remember_color(self, stamp: float, frame_id: str, msg: object) -> None:
        """共享推理服务实际使用的图像可能与调用前收到的最后一帧不同。"""
        with self._condition:
            if self._remaining > 0 and stamp > 0 and frame_id:
                self._colors.append((stamp, frame_id, msg))

    def submit(self, depth_mm: np.ndarray, metadata: dict) -> bool:
        """仅接收推理原帧和精修使用的同步深度。返回是否入队，入队后不再修改输入。"""
        stamp = metadata.get('stamp')
        frame = metadata.get('frame_id')
        depth_stamp = metadata.get('depth_stamp')
        if (not isinstance(depth_mm, np.ndarray) or depth_mm.ndim != 2 or not depth_mm.size
                or depth_mm.dtype.kind not in 'uif' or not frame
                or metadata.get('depth_frame', frame) != frame
                or not all(isinstance(t, (float, int)) and math.isfinite(t) and t > 0
                           for t in (stamp, depth_stamp)) or abs(stamp - depth_stamp) > .020):
            return False
        with self._condition:
            now = time.monotonic()
            if (self._remaining <= 0 or now < self._next
                    or len(self._pending) >= self._pending.maxlen):
                return False
            color = next((msg for t, f, msg in reversed(self._colors)
                          if t == stamp and f == frame), None)
            if color is None:
                return False
            self._pending.append((color, depth_mm, metadata.copy()))
            self._remaining -= 1
            self._next = now + self._interval
            if not self._remaining:
                self._colors.clear()
            self._condition.notify()
            return True

    def _run(self) -> None:
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending or self._remaining <= 0)
                if not self._pending:
                    return
                job = self._pending.popleft()
            try:
                self._save(*job)
            except Exception as exc:
                try:
                    from core.common.logger import get_logger
                except ImportError:  # 独立检测节点可不装 colorlog
                    from logging import getLogger as get_logger
                get_logger(__name__).warning('手持箱顶面样本保存失败 %s', exc)
            finally:
                del job

    def _save(self, color, depth, metadata) -> None:
        bgr = self._to_bgr(color)
        if bgr.shape != depth.shape + (3,) or bgr.dtype != np.uint8:
            raise ValueError('彩色图与深度图尺寸或格式不匹配')
        payload = json.dumps(metadata, ensure_ascii=False, allow_nan=False)
        self._directory.mkdir(parents=True, exist_ok=True)
        path = self._directory / f"{metadata['stamp']:.9f}_{uuid4().hex[:8]}.npz"
        with path.open('xb') as stream:
            try:
                np.savez_compressed(stream, bgr=bgr, depth_mm=depth, metadata=payload)
            except Exception:
                path.unlink()
                raise

    def close(self) -> None:
        """停止接收并限时排空剩余任务。"""
        with self._condition:
            self._remaining = 0
            self._colors.clear()
            self._condition.notify()
        if self._worker is not None:
            self._worker.join(timeout=1.)

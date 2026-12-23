"""NodePercep 单次运行期间的 ROS 1 话题诊断，不参与检测结果判定。"""
import math
import threading
import time
from dataclasses import dataclass, field
from functools import partial
from pathlib import Path
from typing import Any, List, Optional, Set

from core.common.logger import get_logger
from core.domain.perception import TagDetection

logger = get_logger(__name__)
_CONFIG_DIR = Path(__file__).resolve().parents[3] / "config"
_GAP_SEC = 1.0


@dataclass
class _Stream:
    topic: str
    count: int = 0
    last_at: Optional[float] = None
    ids: Set[int] = field(default_factory=set)

    def recent(self, now: float) -> bool:
        return self.last_at is not None and now - self.last_at < _GAP_SEC

    def describe(self, now: float, *, tags: bool = False) -> str:
        age = "未收到" if self.last_at is None else f"{now - self.last_at:.2f}s"
        ids = f" ids={sorted(self.ids)}" if tags else ""
        return f"{self.topic} n={self.count} age={age}{ids}"


class TagDiagnostics:
    """每次进入节点创建独立的监听和计数，退出后旧回调不会污染下一轮。"""

    def __init__(self, label: str, target: int, head: str, output_topic: str) -> None:
        self.target = target
        self._label = label
        self._color = _Stream(f"{head}/color/image_raw")
        self._info = _Stream(f"{head}/color/camera_info")
        self._raw = _Stream("/tag_detections")
        self._output = _Stream(output_topic)
        self._lock = threading.Lock()
        self._subscribers = []
        self._closed = False
        self._written: Optional[TagDetection] = None
        self._started = time.monotonic()
        # 感知 start() 会同步阻塞 tick，独立计时才能在首包超时前给出提示。
        self._timer = threading.Timer(_GAP_SEC, self._report)
        self._timer.daemon = True

    @classmethod
    def listen(cls, label: str, target: int, tag_ids: List[int]) -> Optional["TagDiagnostics"]:
        probe = None
        try:
            import rospy
            if not rospy.core.is_initialized():
                return None
            import yaml
            from apriltag_ros.msg import AprilTagDetectionArray
            from sensor_msgs.msg import CameraInfo, Image
            from core.common.camera_topics import resolve_camera_namespace

            with (_CONFIG_DIR / "camera_config.yaml").open(encoding="utf-8") as stream:
                config = yaml.safe_load(stream)["camera"]
            head = resolve_camera_namespace(config, "head")
            probe = cls(label, target, head, config.get("apriltag_topic", "/robot_tag_info"))
            probe._check_ids(tag_ids)

            # 同进程 rospy 复用同名话题的连接。相机订阅保持原有队列和缓冲区，
            # 回调只记到达时间，不解码、不保留图像，也不等待深度配对。
            for source, msg_type in (
                (probe._color, Image), (probe._info, CameraInfo),
                (probe._raw, AprilTagDetectionArray), (probe._output, AprilTagDetectionArray),
            ):
                options = {"queue_size": 1} if msg_type is AprilTagDetectionArray else {}
                probe._subscribers.append(rospy.Subscriber(
                    source.topic, msg_type, partial(probe._receive, source), **options
                ))
            probe._timer.start()
            return probe
        except Exception as exc:
            if probe is not None:
                probe.close()
            logger.warning("[Tag诊断] [%s] 监听不可用，继续检测: %s", label, exc)
            return None

    def _check_ids(self, tag_ids: List[int]) -> None:
        import yaml
        if self.target not in tag_ids:
            logger.warning("[Tag诊断] [%s] target=%d 不在节点 tag_ids=%s", self._label, self.target, tag_ids)
        try:
            with (_CONFIG_DIR / "apriltag_config.yaml").open(encoding="utf-8") as stream:
                config = yaml.safe_load(stream)
            # 与感知缓存的 det.id[0] 一致，标签束只会写入第一个 ID。
            ids = {tag["id"] for tag in config.get("standalone_tags", [])}
            ids.update(bundle["layout"][0]["id"] for bundle in config.get("tag_bundles", []))
            if self.target not in ids:
                logger.warning(
                    "[Tag诊断] [%s] target=%d 未配置在 apriltag_config.yaml，configured_ids=%s",
                    self._label, self.target, sorted(ids),
                )
        except Exception as exc:
            logger.warning("[Tag诊断] [%s] 无法核对 apriltag_config.yaml: %s", self._label, exc)

    def _receive(self, source: _Stream, msg: Any) -> None:
        with self._lock:
            if self._closed:
                return
            source.count += 1
            source.last_at = time.monotonic()
            if source is self._raw or source is self._output:
                source.ids.update(det.id[0] for det in msg.detections if det.id)

    def record_write(self, detection: TagDetection) -> None:
        with self._lock:
            self._written = detection

    def _hint(self, now: float) -> str:
        if not self._output.recent(now):
            if self._raw.recent(now):
                return "有原始检测消息，转换后话题无近期消息，检查 ar_control"
            if not self._color.recent(now):
                return "头部 RGB 话题无近期消息，检查相机驱动和话题名"
            if not self._info.recent(now):
                return "有 RGB，彩色相机内参话题无近期消息"
            return "有 RGB 和内参，检查图像与内参同步及 AprilTag 进程"
        if self._written is not None:
            import rospy
            pose = self._written.pose_in_world
            valid = pose is not None and all(math.isfinite(v) for v in (pose.x, pose.y, pose.z))
            return (f"目标已写黑板，检查新鲜性 stamp={self._written.timestamp} "
                    f"ros_now={rospy.get_time()} xyz_valid={valid}")
        if self.target in self._output.ids:
            return "转换后出现过目标，节点尚未写入，检查 tag_ids 和检测缓存"
        if self.target in self._raw.ids:
            return "原始检测出现过目标，转换后未见，检查 ar_control、TF 和订阅启动时序"
        return "近期收到检测消息，本轮未输出目标 ID"

    def _report(self, failure: str = "") -> None:
        try:
            with self._lock:
                if self._closed:
                    return
                now = time.monotonic()
                summary = (
                    f"{self._hint(now)} | {self._color.describe(now)} {self._info.describe(now)} "
                    f"{self._raw.describe(now, tags=True)} {self._output.describe(now, tags=True)}"
                )
        except Exception as exc:
            logger.warning("[Tag诊断] [%s] 无法生成诊断: %s", self._label, exc)
            return
        log = logger.warning if failure else logger.info
        log(
            "[Tag诊断] [%s] target=%d %s %.2fs %s",
            self._label, self.target, failure or "等待中", now - self._started, summary,
        )

    def close(self, failure: str = "") -> None:
        self._timer.cancel()
        if failure:
            self._report(failure)
        with self._lock:
            self._closed = True
        for subscriber in self._subscribers:
            try:
                subscriber.unregister()
            except Exception as exc:
                logger.warning("[Tag诊断] [%s] 注销监听失败: %s", self._label, exc)
        self._subscribers.clear()

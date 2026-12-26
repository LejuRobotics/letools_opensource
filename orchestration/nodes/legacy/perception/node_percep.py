# -*- coding: utf-8 -*-
"""NodePercep:持续读 PerceptionAdapter,匹配 tag_ids → 写黑板 latest_tag_<id> + version。

每次检测到目标 tag,自增对应 version(用于其他节点判断"tag 更新过")。
"""
import os
from time import monotonic
from typing import List, Set

import py_trees
from py_trees.common import Status

from core.common.logger import get_logger
from core.domain.perception import TagDetection
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.legacy.perception.tag_diagnostics import TagDiagnostics
from orchestration.shared_hardware import get_shared_hardware


logger = get_logger(__name__)
_DETECTION_LOG_INTERVAL_SEC = 1.0


def _is_dry_run() -> bool:
    return os.environ.get("STUDIO_DRY_RUN", "").lower() in ("1", "true", "yes")


class NodePercep(BaseAction):
    """持续读 PerceptionAdapter,匹配 tag_ids → 写黑板。

    - dry-run:SUCCESS(不调硬件)
    - 进入节点 start()，离开节点 stop()；检测停止时保留相机。
    - 非 dry-run:每 tick 拉取一次检测结果，更新所有命中的 ID，然后返回 RUNNING。
    - diagnostic_tag_id: 可选，仅在配置目标 ID 时旁听本轮 ROS 1 检测链路。
    """

    def __init__(self, name, label, namespace, params):
        super(NodePercep, self).__init__(name, label, namespace, params)
        self._perception = None
        self._diagnostics = None
        self._start_error = ""
        self._logged_tag_ids: Set[int] = set()
        self._next_detection_log_at = 0.0
        # 注册黑板 key(对每个 tag_id) + 初始化 version=0
        for tag_id in self.params.get("tag_ids", []):
            self.global_blackboard.register_key(
                key=f"latest_tag_{tag_id}", access=py_trees.common.Access.WRITE
            )
            self.global_blackboard.register_key(
                key=f"latest_tag_{tag_id}_version", access=py_trees.common.Access.WRITE
            )
            # 初始化 key 值，防止其他节点 getattr 时抛 KeyError（py_trees 2.x 中 register_key 只注册权限）
            self.global_blackboard.set(f"latest_tag_{tag_id}", None)
            # 初始 version=0,保证 getattr 不 KeyError
            setattr(self.global_blackboard, f"latest_tag_{tag_id}_version", 0)

    def initialise(self) -> None:
        self.feedback_message = "percep scanning"
        self._perception = None
        self._start_error = ""
        self._logged_tag_ids.clear()
        self._next_detection_log_at = 0.0
        if _is_dry_run() or self.params.get("use_virtual_tag", False):
            return
        target = self.params.get("diagnostic_tag_id")
        try:
            self._perception = get_shared_hardware().perception
            if self._perception is None:
                raise RuntimeError("PerceptionAdapter 未初始化，请配置 launch_apriltag: true")
            if target is not None:
                self._diagnostics = TagDiagnostics.listen(
                    self.label or self.name, target, self.params.get("tag_ids", [])
                )
            result = self._perception.start()
            if not result.success:
                self._start_error = result.message
        except Exception as exc:
            self._start_error = str(exc)
        if self._start_error:
            self.feedback_message = f"AprilTag 启动失败: {self._start_error}"
            if self._diagnostics:
                self._diagnostics.close(self.feedback_message)
                self._diagnostics = None
            elif target is not None:
                logger.warning("[Tag诊断] [%s] target=%s %s", self.label or self.name, target, self.feedback_message)

    def terminate(self, new_status: Status) -> None:
        if self._diagnostics:
            # Parallel 在等待成功和超时时都会用 INVALID 终止本节点。
            failure = next(
                (child.feedback_message or child.name for child in getattr(self.parent, "children", ())
                 if child is not self and child.status == Status.FAILURE), ""
            )
            self._diagnostics.close(failure)
            self._diagnostics = None
        if self._perception is not None:
            result = self._perception.stop()
            if not result.success:
                self.feedback_message = f"AprilTag 停止失败: {result.message}"
            self._perception = None

    def update(self) -> Status:
        if _is_dry_run():
            return Status.SUCCESS

        if self.params.get("use_virtual_tag", False):
            # 仿真仍扫头，但没有相机；由等待节点在扫头结束后注入 Tag。
            self.feedback_message = "virtual tag mode: camera skipped"
            return Status.RUNNING

        if self._start_error or self._perception is None:
            return Status.FAILURE
        detections = self._perception.get_tag_detections()
        pending_ids = set(self.params.get("tag_ids", []))
        matches = []

        for det in detections:
            tag_id = det.tag_id
            if tag_id not in pending_ids:
                continue

            key = f"latest_tag_{tag_id}"
            version_key = f"{key}_version"
            setattr(self.global_blackboard, key, det)
            version = getattr(self.global_blackboard, version_key, 0)
            setattr(self.global_blackboard, version_key, version + 1)
            if self._diagnostics and tag_id == self._diagnostics.target:
                self._diagnostics.record_write(det)
            self.feedback_message = f"percep detected tag {tag_id}"
            # 同一个 ID 在本 tick 只用第一条检测结果。
            pending_ids.remove(tag_id)
            matches.append(det)

        if matches:
            self._log_detections(matches)
        # 由 Parallel 父节点根据其他子节点状态决定何时终止。
        return Status.RUNNING

    def _log_detections(self, detections: List[TagDetection]) -> None:
        tag_ids = {det.tag_id for det in detections}
        now = monotonic()
        # 新目标可能在下一个 tick 就让并行组退出，首次检测到时立即记录。
        if now < self._next_detection_log_at and tag_ids <= self._logged_tag_ids:
            return

        poses = []
        for det in detections:
            pose = det.pose_in_world
            pose_values = None if pose is None else [round(float(value), 4) for value in pose.to_list()]
            poses.append({
                "tag_id": det.tag_id,
                "frame_id": det.frame_id,
                "pose": pose_values,
            })
        logger.info(
            "[%s] AprilTag 位姿列表 [x, y, z, yaw, pitch, roll] (m, rad) %s",
            self.label or self.name, poses,
        )
        self._logged_tag_ids.update(tag_ids)
        self._next_detection_log_at = now + _DETECTION_LOG_INTERVAL_SEC

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""OBB 顶层箱序服务。

调用 ``/carton_obb/infer``，忽略手里箱/邻箱类别，对全部框采深度并投影到
``base_link``，再按高度和平面位置生成原先的 ``InferCartonPose.message``。
"""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
import threading
import time
from concurrent.futures import Future, TimeoutError as FutureTimeout
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Optional

import cv2
import rospy
from geometry_msgs.msg import Pose
from sensor_msgs.msg import Image

_SCRIPT_DIR = Path(__file__).resolve().parent
_PACKAGE_DIR = _SCRIPT_DIR.parent
sys.path.insert(0, str(_SCRIPT_DIR))
sys.path.insert(0, str(_PACKAGE_DIR))

from realtime_carton_obb_trt import (  # noqa: E402
    CameraPointProjector,
    LatestFrameSubscriber,
    RosObbInferenceClient,
    ros_depth_to_meters,
    sample_obb_depth,
)
from top_sequence import infer_top_sequence, load_config, load_profile_configs  # noqa: E402


@dataclass
class TopObservation:
    result: dict
    color_stamp_ns: int
    depth_stamp: Optional[float]
    boxes: list

    def summary(self) -> str:
        return f"检测到 {self.result['detected_top_count']} 箱，定位 {len(self.result['top_ids'])} 箱"


class DepthCache:
    def __init__(self, topic: str):
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.error = None
        self.depth_m = None
        self.stamp = 0.0
        self.subscriber = rospy.Subscriber(
            topic,
            Image,
            self._callback,
            queue_size=1,
            buff_size=8 * 1024 * 1024,
        )

    def _callback(self, message):
        try:
            depth_m = ros_depth_to_meters(message)
        except Exception as error:
            with self.lock:
                self.error = error
            self.ready.set()
            return
        stamp = message.header.stamp
        if stamp == rospy.Time():
            stamp = rospy.Time.now()
        with self.lock:
            self.depth_m = depth_m
            self.stamp = stamp.to_sec()
            self.error = None
        self.ready.set()

    def wait_for_first_frame(self, timeout: float) -> None:
        if not self.ready.wait(timeout):
            raise TimeoutError(f"{timeout:.1f}s 内没有收到深度图")
        with self.lock:
            if self.error is not None:
                raise RuntimeError(f"深度图解码失败：{self.error}")

    def latest(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError(f"深度图解码失败：{self.error}")
            if self.depth_m is None:
                return None, 0.0
            return self.depth_m.copy(), self.stamp

    def close(self) -> None:
        self.subscriber.unregister()


class TopSequenceService:
    def __init__(self, args, config, profile_configs=None):
        from dynamic_biped.srv import InferCartonPose

        self.args = args
        self.config = config
        self.profile_configs = dict(profile_configs or {})
        if args.service_name in self.profile_configs:
            raise ValueError(f"箱型服务不能覆盖默认入口：{args.service_name}")
        self.depth = DepthCache(args.depth_topic)
        self.depth.wait_for_first_frame(args.camera_timeout)
        self.projector = CameraPointProjector(
            args.camera_info_topic,
            args.base_frame,
            args.camera_timeout,
        )
        self.inference = RosObbInferenceClient(
            args.infer_service,
            args.camera_timeout,
        )
        self.capture_dir = Path(args.capture_dir) if args.capture_dir else None
        self.color = LatestFrameSubscriber(args.color_topic) if self.capture_dir else None
        # The persistent inference proxy is shared by ROS service callback threads.
        self._request_lock = threading.Lock()
        self._pending_inference = None
        self.services = []
        try:
            self.service = rospy.Service(args.service_name, InferCartonPose, self._handle)
            self.services.append(self.service)
            for name, profile_config in self.profile_configs.items():
                self.services.append(rospy.Service(
                    name, InferCartonPose,
                    partial(self._handle_config, config=profile_config),
                ))
        except Exception:
            self.close()
            raise

    def _handle(self, request):
        return self._handle_config(request, self.config)

    def _handle_config(self, _request, config):
        from dynamic_biped.srv import InferCartonPoseResponse

        response = InferCartonPoseResponse()
        response.success = False
        response.num_instances = 0
        try:
            with self._request_lock:
                result = self._infer(config)
        except Exception as error:
            response.message = f"箱序服务失败：{error}"
            rospy.logwarn(response.message)
            return response
        response.success = bool(result["success"])
        response.message = result["message"]
        if not response.success:
            rospy.logwarn(response.message)
            return response
        for point in result["matched"]:
            pose = Pose()
            pose.position.x = float(point["x"])
            pose.position.y = float(point["y"])
            pose.position.z = float(point["z"])
            pose.orientation.w = 1.0
            response.poses_base_link.append(pose)
            response.bbox_xyxy.extend(
                [
                    float(point["x1"]),
                    float(point["y1"]),
                    float(point["x2"]),
                    float(point["y2"]),
                ]
            )
            response.yaw.append(0.0)
            response.tape_orientation_deg.append(-1)
        response.num_instances = len(result["matched"])
        rospy.loginfo(response.message)
        return response

    def _infer(self, config):
        if not config["slots_calibrated"]:
            return infer_top_sequence([], config, 0, 0)

        first = self._observe(config=config)
        if not first.result["unmatched_indices"]:
            return first.result

        directory = self._capture_directory(first.color_stamp_ns)
        rospy.loginfo("顶层槽位需复识：%s，首帧=%d，记录目录=%s",
                      first.summary(), first.color_stamp_ns, directory)
        self._save_observation(directory, "first", first)
        try:
            second = self._observe(first.color_stamp_ns, first.depth_stamp, directory, config=config)
        except Exception as error:
            return self._warning(f"复识未取得有效新帧：{error}；首次{first.summary()}", directory)
        self._save_observation(directory, "second", second)
        counts = f"首次{first.summary()}；复识{second.summary()}"
        if not second.result["success"] and not second.result["unmatched_indices"]:
            return self._warning(f"复识未取得有效顶层槽位；首次{first.summary()}；{second.result['message']}", directory)
        if first.result["detected_top_count"] != second.result["detected_top_count"]:
            return self._warning(f"顶层复识箱数不一致；{counts}", directory)
        if not second.result["success"]:
            return self._warning(f"顶层复识仍未全部定位；{counts}；{second.result['message']}", directory)
        rospy.loginfo("顶层复识成功：%s，采用槽位 %s", counts, second.result["top_ids"])
        return second.result

    @staticmethod
    def _warning(reason, directory):
        message = f"warning 顶层识别：{reason}"
        if directory is not None:
            message += f"；记录={directory.name}"
        return {"success": False, "message": message, "matched": []}

    def _infer_frame(self, timeout, config):
        # rospy's synchronous ServiceProxy has no response timeout. Keep at most one
        # outstanding request; a late response must never become another order's frame.
        if self._pending_inference is not None and not self._pending_inference.done():
            raise RuntimeError("前次视觉推理尚未返回")
        pending = Future()
        self._pending_inference = pending
        # Capture this endpoint's thresholds before the worker starts. A timed-out
        # worker must never read another endpoint's configuration.
        confidence, nms_iou = config["confidence"], config["nms_iou"]

        def invoke():
            try:
                value = self.inference.infer(confidence, nms_iou)
            except Exception as error:
                pending.set_exception(error)
            else:
                pending.set_result(value)

        threading.Thread(target=invoke, name="top-carton-infer", daemon=True).start()
        try:
            return pending.result(timeout=timeout)
        except FutureTimeout as error:
            raise TimeoutError("等待彩色帧推理响应超时") from error

    def _next_detections(self, after_color_ns, config):
        deadline = time.monotonic() + self.args.camera_timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or rospy.is_shutdown():
                raise TimeoutError("等待更新的彩色帧超时")
            if after_color_ns:
                # Wait for camera activity before asking the backend to run TRT again.
                try:
                    frame = rospy.wait_for_message(self.args.color_topic, Image, timeout=remaining)
                except rospy.ROSException as error:
                    raise TimeoutError("等待更新的彩色帧超时") from error
                stamp_ns = frame.header.stamp.to_nsec()
                if stamp_ns and stamp_ns <= after_color_ns:
                    continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("等待更新的彩色帧超时")
            detection = self._infer_frame(remaining, config)
            if detection[3] > after_color_ns:
                return detection

    def _observe(self, after_color_ns=0, after_depth_stamp=0.0, capture_errors_to=None, *, config):
        detections, _, color_stamp, stamp_ns, color_shape = self._next_detections(after_color_ns, config)
        boxes = [{"index": index, "rect": rect, "score": score}
                 for index, (rect, score) in enumerate(detections)]
        depth_stamp = None
        try:
            depth_m, depth_stamp = self._wait_depth(color_stamp, after_depth_stamp, config)
            points = self._project_boxes(boxes, depth_m, color_shape, color_stamp, config)
            result = infer_top_sequence(points, config, len(points), len(boxes))
        except Exception as error:
            if capture_errors_to is not None:
                unavailable = {"detected_top_count": None, "top_ids": [], "unmatched_indices": [],
                               "message": str(error)}
                self._save_observation(capture_errors_to, "second",
                                       TopObservation(unavailable, stamp_ns, depth_stamp, boxes))
            raise
        for point in result["matched"]:
            boxes[point["index"]]["slot_id"] = point["slot_id"]
        return TopObservation(result, stamp_ns, depth_stamp, boxes)

    def _project_boxes(self, boxes, depth_m, color_shape, color_stamp, config):
        points = []
        for box in boxes:
            rect = box["rect"]
            distance_m = sample_obb_depth(
                depth_m,
                rect,
                color_shape,
                config["depth_shrink"],
                config["min_depth_m"],
                config["max_depth_m"],
                config["depth_mad_scale"],
                config["depth_outlier_floor_m"],
                config["min_depth_samples"],
            )
            if distance_m is None:
                box["status"] = "no_depth"
                continue
            position = self.projector.project(rect[0], distance_m, color_stamp)
            box["position"] = [float(v) for v in position[:3]]
            x1, y1, x2, y2 = _rect_bounds(rect)
            points.append(
                {
                    "index": box["index"],
                    "x": float(position[0]),
                    "y": float(position[1]),
                    "z": float(position[2]),
                    "x1": x1,
                    "y1": y1,
                    "x2": x2,
                    "y2": y2,
                }
            )
        return points

    def _wait_depth(self, color_stamp: float, after_stamp: float, config):
        deadline = time.monotonic() + max(config["max_depth_age_s"], 0.05)
        while True:
            depth_m, depth_stamp = self.depth.latest()
            if (
                depth_m is not None
                and depth_stamp > after_stamp
                and abs(color_stamp - depth_stamp) <= config["max_depth_age_s"]
            ):
                return depth_m, depth_stamp
            if time.monotonic() >= deadline or rospy.is_shutdown():
                raise RuntimeError(
                    f"等待与彩色帧同步的有效深度帧超时（上次深度时间戳 {after_stamp}）"
                )
            time.sleep(0.01)

    def _capture_directory(self, stamp_ns):
        if self.capture_dir is None:
            return None
        try:
            self.capture_dir.mkdir(parents=True, exist_ok=True)
            return Path(tempfile.mkdtemp(prefix=f"{stamp_ns}-", dir=self.capture_dir))
        except OSError as error:
            rospy.logwarn("无法创建顶层复识记录目录：%s", error)
            return None

    def _save_observation(self, directory, name, observation):
        if directory is None:
            return
        image_path = directory / f"{name}.jpg"
        try:
            frame = self.color.frame_for_stamp(observation.color_stamp_ns)
            saved = frame is not None and cv2.imwrite(str(image_path), frame)
        except (OSError, RuntimeError, cv2.error) as error:
            rospy.logwarn("顶层复识图像保存失败：%s", error)
            saved = False
        result = observation.result
        record = {
            "color_stamp_ns": observation.color_stamp_ns,
            "depth_stamp": observation.depth_stamp,
            "image": image_path.name if saved else None,
            "boxes": observation.boxes,
            "detected_top_count": result["detected_top_count"],
            "top_ids": result["top_ids"],
            "unmatched_indices": result["unmatched_indices"],
            "message": result["message"],
        }
        try:
            (directory / f"{name}.json").write_text(
                json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        except OSError as error:
            rospy.logwarn("顶层复识记录保存失败：%s", error)

    def close(self) -> None:
        for service in self.services:
            service.shutdown()
        self.inference.close()
        self.depth.close()
        if self.color is not None:
            self.color.close()


def _rect_bounds(rect):
    import numpy as np

    corners = cv2.boxPoints(rect).astype(np.float32)
    return (
        float(corners[:, 0].min()),
        float(corners[:, 1].min()),
        float(corners[:, 0].max()),
        float(corners[:, 1].max()),
    )


def _parse_args():
    parser = argparse.ArgumentParser(description="OBB 顶层箱序服务")
    parser.add_argument("--infer-service", default="/carton_obb/infer")
    parser.add_argument("--service-name", default="/carton_obb/top_sequence")
    parser.add_argument("--config", required=True)
    parser.add_argument("--profile-configs", help="可选箱型配置目录映射；各服务复用 InferCartonPose 空请求")
    parser.add_argument("--color-topic", default="/camera/color/image_raw")
    parser.add_argument("--capture-dir", help="触发复识时保存两帧的图像与定位记录")
    parser.add_argument("--depth-topic", default="/camera/depth/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/color/camera_info")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--camera-timeout", type=float, default=20.0)
    return parser.parse_args()


def main() -> None:
    args = _parse_args()
    config = load_config(args.config)
    profile_configs = (load_profile_configs(args.profile_configs, args.service_name)
                       if args.profile_configs else {})
    rospy.init_node("carton_obb_top_sequence", disable_signals=True)
    server = TopSequenceService(args, config, profile_configs)
    rospy.loginfo(
        "箱序服务已注册：%s，投影坐标系 %s，槽位标定=%s",
        args.service_name,
        args.base_frame,
        config["slots_calibrated"],
    )
    for name, profile_config in profile_configs.items():
        rospy.loginfo("箱型箱序服务已注册：%s，箱型=%s，每层=%d，槽位标定=%s",
                      name, profile_config["carton_type"], profile_config["boxes_per_layer"],
                      profile_config["slots_calibrated"])
    try:
        rospy.spin()
    finally:
        server.close()


if __name__ == "__main__":
    main()

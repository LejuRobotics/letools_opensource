"""Exercise the ROS 1 camera cache and tag skill offline, without a ROS master."""

import tempfile
import unittest
from pathlib import Path
from typing import Optional
from unittest.mock import Mock, patch

import cv2
import numpy as np

from adapters.hardware.leju_wheeled.camera_adapter import CameraAdapter
from adapters.hardware.leju_wheeled.mixins.detect_tag_mixin import DetectTagMixin
from core.domain.camera import CameraFrame, CameraInfo, CameraIntrinsics
from core.domain.perception import TagPoseDeg
from core.domain.result import Result
from core.domain.transform import Transform
from skills.perception.detect_tag import DetectTagParams, DetectTagSkill


def _stamp(sequence: int) -> float:
    return 100.0 + sequence / 15


class TestDetectTagContinuity(unittest.TestCase):
    def setUp(self) -> None:
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "apriltag.yaml"
        path.write_text("tag_family: tag16h5\nstandalone_tags: [{id: 1, size: 0.1}]\n", encoding="utf-8")
        self.params = DetectTagParams(camera_name="/camera", target_frame="base_link",
                                      tag_id=[1], config_path=str(path))
        self.camera = CameraAdapter()
        self.camera._names_by_namespace["/camera"] = "camera"
        self.camera._running_cameras["camera"] = True
        self.camera._camera_infos["camera"] = CameraInfo(
            "synthetic", (240, 160), 15, CameraIntrinsics(600, 600, 119.5, 79.5, 240, 160),
            frame_id="optical",
        )
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_16h5)
        draw = aruco.generateImageMarker if hasattr(aruco, "generateImageMarker") else aruco.drawMarker
        # A narrow margin exercises the slower decoder on the same frames.
        self.image = np.full((160, 240, 3), 115, dtype=np.uint8)
        self.image[47:113, 87:153] = 190
        self.image[50:110, 90:150] = draw(dictionary, 1, 60)[:, :, None]
        self.hardware = DetectTagMixin()
        self.hardware.camera = self.camera
        self.hardware._lookup_transform = Mock(side_effect=self._lookup)
        self.skill = DetectTagSkill(self.hardware)
        self.missing = None
        self._publish(1)

    def _publish(self, sequence: int) -> None:
        image = np.full_like(self.image, 255) if sequence == self.missing else self.image
        frame = CameraFrame(image, timestamp=_stamp(sequence), color_sequence=sequence,
                            color_frame_id="optical")
        with self.camera._lock:
            self.camera._cache_frame("camera", frame)

    def _lookup(self, target: str, source: str, timeout: float, stamp: float) -> Result:
        # Five more frames arrive while the worker waits for the first transform.
        for first in (1, 6):
            if stamp == _stamp(first):
                for sequence in range(first + 1, first + 6):
                    self._publish(sequence)
        return Result.ok(data=Transform((0, 0, 0), (0, 0, 0, 1)))

    def _assert_group(self, first: int) -> None:
        for _ in range(2):
            result = self.skill.execute()
            self.assertTrue(result.success, result.message)
            self.assertIsNone(result.data)
        result = self.skill.execute()
        self.assertTrue(result.success, result.message)
        self.assertIsNotNone(result.data, result.message)
        tag, = result.data
        self.assertEqual((tag.frame_sequence, tag.timestamp), (first + 2, _stamp(first + 2)))
        stamps = [call.args[3] for call in self.hardware._lookup_transform.call_args_list]
        self.assertEqual(stamps[-3:], [_stamp(i) for i in range(first, first + 3)])
        self.assertEqual(self.camera.get_camera_frame("camera").color_sequence, first + 5)

    def test_slow_tf_preserves_consecutive_frames_and_shared_latest_frame(self) -> None:
        self.assertTrue(self.skill.initialize(self.params).success)
        self._assert_group(1)

    def test_adapter_and_skill_report_the_same_degrees_for_both_frames(self) -> None:
        self.params.stable_frames = 1
        self.assertTrue(self.skill.initialize(self.params).success)
        # Keep the image fixed and rotate the target frame by a quarter turn.
        half = np.sqrt(0.5)
        transform = Transform((0, 0, 0), (0, 0, half, half))
        self.hardware._lookup_transform = Mock(return_value=Result.ok(data=transform))
        sample = self.hardware.detect_tag(self.skill._config)
        self.assertTrue(sample.success, sample.message)
        tag, = sample.data
        self.assertIsInstance(tag.pose_in_camera, TagPoseDeg)
        self.assertIsInstance(tag.pose_in_world, TagPoseDeg)
        self.assertAlmostEqual(abs(tag.pose_in_camera.roll), 180, delta=1)
        self.assertAlmostEqual(abs(tag.pose_in_world.yaw), 90, delta=1)
        result = self.skill.execute()
        self.assertTrue(result.success, result.message)
        self.assertEqual(result.data, sample.data)

    def test_legacy_hardware_uses_original_signature(self) -> None:
        hardware = self.hardware

        class LegacyAdapter:
            def detect_tag(self, config: dict, after_timestamp: Optional[float] = None,
                           *, deadline: Optional[float] = None) -> Result:
                return hardware.detect_tag(config, after_timestamp, deadline=deadline)

        skill = DetectTagSkill(LegacyAdapter())
        self.assertTrue(skill.initialize(self.params).success)
        result = skill.execute()
        self.assertTrue(result.success, result.message)
        self.assertIn("1/3", result.message)
        self.assertIsNone(result.data)

    def test_missing_middle_tag_discards_pending_group(self) -> None:
        self.missing = 2
        self.assertTrue(self.skill.initialize(self.params).success)
        self.assertIsNone(self.skill.execute().data)
        self.assertIn("未检出", self.skill.execute().message)
        self._assert_group(6)

    def test_new_round_does_not_consume_cancelled_rounds_frames(self) -> None:
        self.assertTrue(self.skill.initialize(self.params).success)
        self.assertIsNone(self.skill.execute().data)
        self.skill.cancel()
        self.assertTrue(self.skill.initialize(self.params).success)
        self._assert_group(6)

    @patch("adapters.hardware.leju_wheeled.mixins.detect_tag_mixin._ros_now_sec")
    def test_stale_buffered_frame_restarts_from_latest(self, now: Mock) -> None:
        self.params.max_frame_age_sec = 0.15
        self.assertTrue(self.skill.initialize(self.params).success)
        now.return_value = _stamp(1)
        self.assertIsNone(self.skill.execute().data)
        now.return_value = _stamp(6)
        self.assertIn("过期", self.skill.execute().message)
        now.return_value = _stamp(8)
        self._assert_group(6)

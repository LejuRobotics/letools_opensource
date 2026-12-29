"""Offline checks for the AprilTag decoder on a narrow white margin."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from adapters.hardware.leju_wheeled.detect_tag import _get_detector, detect_tag
from core.domain.camera import CameraInfo, CameraIntrinsics


def _tag_image(margin: int) -> np.ndarray:
    # Upright tag16h5 ID 1 with a 60 px black square on a darker box.
    cells = np.array([list(row) for row in (
        "000000", "000100", "011100", "010100", "001010", "000000",
    )], dtype=np.uint8)
    image = np.full((160, 240, 3), 115, dtype=np.uint8)
    image[50 - margin:110 + margin, 90 - margin:150 + margin] = 190
    image[50:110, 90:150] = cells.repeat(10, 0).repeat(10, 1)[:, :, None] * 140 + 50
    return image


class TestDetectTagDecoder(unittest.TestCase):
    def setUp(self) -> None:
        self.info = CameraInfo("synthetic", (240, 160), 15,
                               CameraIntrinsics(600, 600, 119.5, 79.5, 240, 160))

    def test_narrow_margin_retains_scale_and_corner_order(self) -> None:
        for fast, margin in ((False, 3), (True, 6)):
            with self.subTest(fast_detection=fast, margin=margin):
                tags = detect_tag(_tag_image(margin), self.info, "tag16h5", {1: 0.10}, fast_detection=fast)
                self.assertEqual(set(tags), {1})
                pose, pixels = tags[1]
                np.testing.assert_allclose(pixels, [[90, 110], [150, 110], [150, 50], [90, 50]], atol=1)
                np.testing.assert_allclose(pose[:3, 3], [0, 0, 1], atol=0.02)

    def test_partial_passes_are_never_merged(self) -> None:
        corners = np.array([[[150, 110], [90, 110], [90, 50], [150, 50]]], dtype=np.float32)

        def decode(gray, *, apriltag=False):
            return [corners], np.array([[2 if apriltag else 1]]), []

        with patch("adapters.hardware.leju_wheeled.detect_tag._get_detector", return_value=(30, decode)):
            tags = detect_tag(_tag_image(3), self.info, "tag16h5", {1: 0.10, 2: 0.10})
        self.assertEqual(set(tags), {1})

    def test_duplicate_target_in_apriltag_retry_is_rejected(self) -> None:
        def decode(gray, *, apriltag=False):
            if apriltag:
                return [None, None], np.array([[1], [1]]), []
            return [], None, []

        with patch("adapters.hardware.leju_wheeled.detect_tag._get_detector", return_value=(30, decode)):
            with self.assertRaisesRegex(ValueError, "Multiple tags"):
                detect_tag(_tag_image(3), self.info, "tag16h5", {1: 0.10})

    def test_cached_aruco_detector_restores_subpixel_after_retry(self) -> None:
        # The newer OpenCV API copies the parameters into the detector.
        modes = []

        class Detector:
            def __init__(self, dictionary: SimpleNamespace, params: SimpleNamespace) -> None:
                self.mode = params.cornerRefinementMethod

            def setDetectorParameters(self, params: SimpleNamespace) -> None:
                self.mode = params.cornerRefinementMethod

            def detectMarkers(self, gray: np.ndarray) -> tuple:
                modes.append(self.mode)
                return [], None, []

        api = SimpleNamespace(ArucoDetector=Detector, DetectorParameters=SimpleNamespace,
                              CORNER_REFINE_SUBPIX=1, CORNER_REFINE_APRILTAG=3,
                              getPredefinedDictionary=lambda _: SimpleNamespace(bytesList=range(30)))
        gray = _tag_image(3)[:, :, 0]
        _, decode = _get_detector(api, 1)
        decode(gray)
        decode(gray, apriltag=True)
        _, next_decode = _get_detector(api, 1)
        next_decode(gray)
        self.assertIs(next_decode, decode)
        self.assertEqual(modes, [1, 3, 1])

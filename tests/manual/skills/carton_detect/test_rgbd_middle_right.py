"""Exercise the type6/7 right-column selector without a ROS master, camera or robot."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


SCRIPT = Path(__file__).resolve().parents[4] / "skills/perception/carton_detect" / "scripts" / "realtime_carton_obb_trt.py"
SHAPE = (480, 640)
SIZE_M = (0.35, 0.51, 0.25)  # type6 row pitch, column pitch and height
FOCAL_PX = 200
ROW_PX, COL_PX = (round(v * FOCAL_PX) for v in SIZE_M[:2])


def box(column, row, *, depth=1.0, dx=0):
    """Synthetic top view at unit depth, with the middle-right carton on the optical axis."""
    center = (320 + column * COL_PX + dx, 240 + row * ROW_PX)
    return (center, (COL_PX, ROW_PX), 0.0), 0.9, depth


TARGET = box(0, 0)
BACK = box(0, -1)
FRONT = box(0, 1)
LEFT = box(-1, 0)
SCENE = [FRONT, LEFT, BACK, TARGET]


@pytest.fixture
def select(monkeypatch):
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace())
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(Image=object))
    spec = importlib.util.spec_from_file_location("carton_rgbd_test", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    camera = object.__new__(module.CameraPointProjector)
    camera.fx = camera.fy = FOCAL_PX
    camera.cx, camera.cy = TARGET[0][0]

    def run(boxes, depth=None):
        if depth is None:
            depth = np.ones(SHAPE, dtype=np.float32)
        return module.unique_rgbd_middle_right(boxes, depth, SHAPE, camera.camera_ray, SIZE_M)

    return run


@pytest.mark.parametrize("scale", [1, 2])
def test_single_left_reference_needs_no_top_fit(select, scale):
    # The left detection has a depth estimate, but too few surface points to fit its top.
    depth = np.ones(SHAPE, dtype=np.float32)
    depth[:, :260] = np.nan
    depth[237:244, 215:222] = 1.0
    assert select(SCENE, depth[::scale, ::scale]) == [TARGET]


def test_both_columns_visible_and_detections_unordered(select):
    boxes = [box(-1, 1), TARGET, LEFT, FRONT, box(-1, -1), BACK]
    assert select(boxes) == [TARGET]


@pytest.mark.parametrize("missing", [LEFT, FRONT, TARGET, BACK])
def test_required_detection_missing(select, missing):
    assert select([b for b in SCENE if b != missing]) == []


@pytest.mark.parametrize("extra", [box(0, 0, dx=5), box(1, 0)])
def test_ambiguous_middle_or_farther_right_box(select, extra):
    assert select(SCENE + [extra]) == []


def test_inconsistent_measured_row_pitch(select):
    assert select([LEFT, TARGET, BACK, box(0, 1, depth=1.5)]) == []


@pytest.mark.parametrize("fault", ["invalid_depth", "partial_top"])
def test_untrusted_target_never_falls_back_to_another_box(select, fault):
    depth = np.ones(SHAPE, dtype=np.float32)
    if fault == "invalid_depth":
        depth[205:276, 269:372] = np.nan
    else:
        # Central samples fit a plane but the visible width is too small.
        depth[205:276, 350:372] = np.nan
    assert select(SCENE, depth) == []

"""Exercise the top-sequence ROS handler with synthetic RGB-D frames and no ROS master."""

import importlib.util
import json
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


PACKAGE = Path(__file__).resolve().parents[1]
SCENE = PACKAGE.parents[2] / "orchestration/scenarios/scenarios_internal/carton_obb_trt_service_v2"
IMAGE_SHAPE = (80, 120)
SLOT_XY = {1: (1.0, -0.4), 2: (1.0, 0.0), 3: (1.0, 0.4)}


def load_module(monkeypatch, name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, name, module)
    spec.loader.exec_module(module)
    return module


class Pose:
    def __init__(self):
        self.position = SimpleNamespace()
        self.orientation = SimpleNamespace()


class Response:
    def __init__(self):
        self.message = ""
        self.poses_base_link = []
        self.poses_waist_link = []
        self.bbox_xyxy = []
        self.yaw = []
        self.tape_orientation_deg = []


@pytest.fixture
def service_module(monkeypatch):
    # The node prepends its import directories on load. Isolate those and its ROS imports.
    monkeypatch.setattr(sys, "path", sys.path.copy())
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace(
        loginfo=lambda *args: None, logwarn=lambda *args: None, sleep=time.sleep,
        is_shutdown=lambda: False, ROSException=TimeoutError,
    ))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", SimpleNamespace(Pose=Pose))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", SimpleNamespace(Image=object))
    monkeypatch.setitem(sys.modules, "dynamic_biped.srv", SimpleNamespace(InferCartonPoseResponse=Response))
    scripts = PACKAGE / "scripts"
    load_module(monkeypatch, "realtime_carton_obb_trt", scripts / "realtime_carton_obb_trt.py")
    load_module(monkeypatch, "top_sequence", PACKAGE / "top_sequence.py")
    return load_module(monkeypatch, "top_sequence_service", scripts / "carton_obb_top_sequence.py")


class SyntheticCamera:
    """Emit the scheduled buffer contents and hold the last frame, as a stalled stream does."""

    def __init__(self, observations):
        self.observations = observations
        self.color_notices = iter(frame[0] for frame in observations[1:])
        self.notice_requests = 0
        self.calls = 0
        self.depth_stamp = 0
        self.projections = {}
        self.color_frames = {}

    def wait_for_message(self, topic, message_type, timeout):
        assert topic == "/test/color" and timeout > 0
        self.notice_requests += 1
        try:
            stamp_ns = next(self.color_notices)
        except StopIteration:
            raise TimeoutError("simulated camera wait expired") from None
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_nsec=lambda: stamp_ns)))

    def infer(self, confidence, nms_iou):
        stamp_ns, self.depth_stamp, slots = self.observations[min(self.calls, len(self.observations) - 1)]
        self.calls += 1
        self.depth_image = np.ones(IMAGE_SHAPE, np.float32)
        detections = []
        for index, slot in enumerate(slots):
            center = (20.0 + 30 * index, 30.0)
            rect = (center, (12.0, 12.0), 0.0)
            detections.append((rect, 0.99))
            if slot == "no_depth":
                column = int(center[0])
                self.depth_image[:, column-8:column+9] = 0.0
                continue
            # None represents an observed top carton outside all slot matching radii.
            x, y = SLOT_XY[slot] if slot is not None else (2.0, 0.7)
            self.projections[center] = (x, y)
        self.color_frames[stamp_ns] = np.full((*IMAGE_SHAPE, 3), self.calls, np.uint8)
        return detections, 1.0, stamp_ns / 1e9, stamp_ns, IMAGE_SHAPE

    def project(self, center, depth_m, stamp):
        return (*self.projections[tuple(center)], depth_m)

    def latest(self):
        return self.depth_image, self.depth_stamp

    def frame_for_stamp(self, stamp_ns, timeout=0.1):
        return self.color_frames[stamp_ns].copy()


def make_service(module, observations, capture_dir=None):
    config = module.load_config(str(SCENE / "top_sequence.yaml"))
    config.update(slots_calibrated=True, slot_xy_map=SLOT_XY, boxes_per_layer=3,
                  slot_match_max_dist_m=0.15, max_depth_age_s=0.05)
    camera = SyntheticCamera(observations)
    service = module.TopSequenceService.__new__(module.TopSequenceService)
    service.args = SimpleNamespace(camera_timeout=0.05, color_topic="/test/color")
    service.config = config
    service._request_lock = threading.Lock()
    service._pending_inference = None
    service.capture_dir = capture_dir
    service.color = service.depth = service.projector = service.inference = camera
    module.rospy.wait_for_message = camera.wait_for_message
    return service, camera


def run_request(module, observations, capture_dir=None):
    service, camera = make_service(module, observations, capture_dir)
    return service._handle(None), camera


def assert_no_actionable_slots(response, reason):
    assert not response.success, response.message
    assert response.message.startswith(f"warning 顶层识别：{reason}"), response.message
    assert "top ids:" not in response.message
    assert response.num_instances == 0
    assert not (response.poses_base_link or response.poses_waist_link or response.bbox_xyxy
                or response.yaw or response.tape_orientation_deg)


def test_complete_first_frame_returns_immediately(service_module):
    response, camera = run_request(service_module, [(1_000_000_000, 1.0, [1, 3])])
    assert response.success, response.message
    assert response.num_instances == 2
    assert "top ids: [1, 3]" in response.message
    assert camera.calls == 1


FIRST_PARTIAL = (1_000_000_000, 1.0, [1, None, 2])


def test_complete_retry_returns_second_plan_and_writes_both_observations(service_module, tmp_path):
    response, camera = run_request(service_module, [
        (1_000_000_000, 1.0, [1, None, 2, "no_depth"]), (1_020_000_000, 1.02, [1, 2, 3]),
    ], tmp_path)
    assert response.success, response.message
    assert response.num_instances == 3
    assert "top ids: [1, 2, 3]" in response.message
    assert camera.calls == 2
    first, = tmp_path.rglob("first.json")
    for label, color_ns, depth_stamp, slots, pixel_value in [
        ("first", 1_000_000_000, 1.0, [1, None, 2, None], 1),
        ("second", 1_020_000_000, 1.02, [1, 2, 3], 2),
    ]:
        metadata = json.loads(first.with_name(f"{label}.json").read_text(encoding="utf-8"))
        assert (metadata["color_stamp_ns"], metadata["depth_stamp"]) == (color_ns, depth_stamp)
        assert metadata["image"] == f"{label}.jpg"
        assert metadata["detected_top_count"] == 3
        assert metadata["top_ids"] == [slot for slot in slots if slot is not None]
        assert [box["index"] for box in metadata["boxes"]] == list(range(len(slots)))
        assert [box.get("slot_id") for box in metadata["boxes"]] == slots
        if label == "first":
            assert metadata["unmatched_indices"] == [1]
            assert metadata["boxes"][3]["status"] == "no_depth"
        else:
            assert metadata["unmatched_indices"] == []
        frame = cv2.imread(str(first.with_name(f"{label}.jpg")))
        assert frame is not None and frame.shape[:2] == IMAGE_SHAPE
        assert int(frame[0, 0, 0]) == pixel_value


@pytest.mark.parametrize(("second_slots", "reason"), [
    ([1, 2], "顶层复识箱数不一致"),
    ([1, 2, None], "顶层复识仍未全部定位"),
], ids=["count_changed", "still_unmatched"])
def test_conflicting_or_incomplete_retry_has_no_actionable_slots(service_module, second_slots, reason):
    response, camera = run_request(service_module, [
        FIRST_PARTIAL, (1_020_000_000, 1.02, second_slots),
    ])
    assert_no_actionable_slots(response, reason)
    assert camera.calls == 2


def test_stalled_color_stream_cannot_confirm_first_frame(service_module):
    response, camera = run_request(service_module, [
        FIRST_PARTIAL, (1_000_000_000, 1.02, [1, 2, 3]),
    ])
    assert_no_actionable_slots(response, "复识未取得有效新帧")
    assert "彩色帧" in response.message
    assert camera.notice_requests == 2
    assert camera.calls == 1


def test_new_color_with_reused_depth_retains_second_color_and_unknown_count(service_module, tmp_path):
    # Old depth is within the normal synchronization window for BOTH color timestamps.
    response, camera = run_request(service_module, [
        FIRST_PARTIAL, (1_020_000_000, 1.0, [1, 2, 3]),
    ], tmp_path)
    assert_no_actionable_slots(response, "复识未取得有效新帧")
    assert "深度帧" in response.message
    assert camera.calls == 2
    second, = tmp_path.rglob("second.json")
    metadata = json.loads(second.read_text(encoding="utf-8"))
    assert metadata["color_stamp_ns"] == 1_020_000_000
    assert metadata["detected_top_count"] is None and metadata["depth_stamp"] is None
    assert metadata["top_ids"] == [] and len(metadata["boxes"]) == 3
    assert all("slot_id" not in box for box in metadata["boxes"])
    assert metadata["image"] == "second.jpg"
    frame = cv2.imread(str(second.with_name(metadata["image"])))
    assert frame is not None and int(frame[0, 0, 0]) == 2


def test_late_retry_cannot_replace_next_orders_inference(service_module):
    service, camera = make_service(service_module, [
        FIRST_PARTIAL, (1_020_000_000, 1.02, [1, 2, 3]), (1_040_000_000, 1.04, [2]),
    ])
    release_reply = threading.Event()
    infer = camera.infer

    def stalled_second_call(confidence, nms_iou):
        result = infer(confidence, nms_iou)
        if camera.calls == 2:
            assert release_reply.wait(2.0), "test did not release the delayed reply"
        return result

    camera.infer = stalled_second_call
    try:
        response = service._handle(None)
        assert_no_actionable_slots(response, "复识未取得有效新帧")
        assert "等待彩色帧推理响应超时" in response.message
        assert not service._pending_inference.done()
        busy = service._handle(None)
        assert not busy.success and "前次视觉推理尚未返回" in busy.message
        assert camera.calls == 2
    finally:
        release_reply.set()
    service._pending_inference.result(timeout=1.0)
    fresh = service._handle(None)
    assert fresh.success and fresh.num_instances == 1
    assert "top ids: [2]" in fresh.message
    assert camera.calls == 3


def test_uncalibrated_request_never_invokes_inference(service_module):
    service, camera = make_service(service_module, [])
    service.config["slots_calibrated"] = False
    response = service._handle(None)
    assert not response.success and "未标定" in response.message
    assert camera.calls == 0 and camera.notice_requests == 0


def make_registered_service(module, monkeypatch, observations):
    """Register real handlers over one synthetic camera and inference client."""
    default_service, camera = make_service(module, observations)
    configs = module.load_profile_configs(str(SCENE / "top_sequence_profiles.yaml"))
    expected = {"type5": (2, 5), "type6": (1, 6), "type7": (3, 6)}
    for config in configs.values():
        # Test geometry only: the same two camera points occupy different slots
        # in each declared carton layout. No values are written to field config.
        config["slots_calibrated"] = True
        config["slot_match_max_dist_m"] = 0.15
        config["slot_xy_map"] = {slot: (1.5 + slot * 0.05, 0.6)
                                 for slot in range(1, config["boxes_per_layer"] + 1)}
        left, right = expected[config["carton_type"]]
        config["slot_xy_map"][left] = SLOT_XY[1]
        config["slot_xy_map"][right] = SLOT_XY[3]
    resources, callbacks, stopped = [], {}, []

    def resource(kind, value):
        resources.append(kind)
        return value

    monkeypatch.setattr(module, "DepthCache", lambda *_: resource("depth", SimpleNamespace(
        wait_for_first_frame=lambda *_: None, latest=camera.latest, close=lambda: None)))
    monkeypatch.setattr(module, "CameraPointProjector", lambda *_: resource("projector", camera))
    monkeypatch.setattr(module, "RosObbInferenceClient", lambda *_: resource("inference", SimpleNamespace(
        infer=lambda *args: camera.infer(*args), close=lambda: None)))
    service_type = object()
    monkeypatch.setattr(sys.modules["dynamic_biped.srv"], "InferCartonPose", service_type, raising=False)

    def register(name, message_type, callback):
        assert message_type is service_type
        assert name not in callbacks
        callbacks[name] = callback
        return SimpleNamespace(shutdown=lambda: stopped.append(name))

    monkeypatch.setattr(module.rospy, "Service", register, raising=False)
    args = SimpleNamespace(service_name="/carton_obb/top_sequence", depth_topic="/test/depth",
                           camera_timeout=0.5, camera_info_topic="/test/info", base_frame="base_link",
                           infer_service="/test/infer", capture_dir=None, color_topic="/test/color")
    service = module.TopSequenceService(args, default_service.config, configs)
    return SimpleNamespace(service=service, camera=camera, callbacks=callbacks, stopped=stopped,
                           resources=resources, configs=configs, expected=expected)


def test_type_routes_share_resources_and_keep_the_legacy_endpoint_config(service_module, monkeypatch):
    rig = make_registered_service(service_module, monkeypatch, [(1_000_000_000, 1.0, [1, 3])])
    assert rig.resources == ["depth", "projector", "inference"]
    assert len(rig.callbacks) == 4
    try:
        legacy = rig.callbacks["/carton_obb/top_sequence"](None)
        assert legacy.success and "top ids: [1, 3]" in legacy.message
        for box_type, slots in rig.expected.items():
            response = rig.callbacks[f"/carton_obb/top_sequence/{box_type}"](None)
            assert response.success, response.message
            assert f"carton_type={box_type};" in response.message
            assert f"top ids: {list(slots)}" in response.message
        again = rig.callbacks["/carton_obb/top_sequence"](None)
        assert again.success and "top ids: [1, 3]" in again.message
        assert rig.service.config["boxes_per_layer"] == 3
    finally:
        rig.service.close()
    assert set(rig.stopped) == set(rig.callbacks)


def test_uncalibrated_type_route_never_falls_back_to_calibrated_default(service_module, monkeypatch):
    rig = make_registered_service(service_module, monkeypatch, [(1_000_000_000, 1.0, [1, 3])])
    rig.configs["/carton_obb/top_sequence/type7"]["slots_calibrated"] = False
    response = rig.callbacks["/carton_obb/top_sequence/type7"](None)
    assert not response.success and "未标定" in response.message
    assert rig.camera.calls == 0
    legacy = rig.callbacks["/carton_obb/top_sequence"](None)
    assert legacy.success and rig.camera.calls == 1


def test_type_routes_serialize_requests_without_switching_each_others_config(service_module, monkeypatch):
    rig = make_registered_service(service_module, monkeypatch, [(1_000_000_000, 1.0, [1, 3])])
    entered, release, second_started, second_done = (threading.Event() for _ in range(4))
    infer = rig.camera.infer

    def blocking_infer(*args):
        if not entered.is_set():
            entered.set()
            assert release.wait(2.0)
        return infer(*args)

    rig.camera.infer = blocking_infer
    replies = {}
    def call(box_type):
        if box_type == "type7":
            second_started.set()
        replies[box_type] = rig.callbacks[f"/carton_obb/top_sequence/{box_type}"](None)
        if box_type == "type7":
            second_done.set()

    first = threading.Thread(target=call, args=("type6",))
    second = threading.Thread(target=call, args=("type7",))
    first.start()
    try:
        assert entered.wait(1.0)
        second.start()
        assert second_started.wait(1.0)
        assert not second_done.wait(0.02)
    finally:
        release.set()
        first.join(2.0)
        if second.ident is not None:
            second.join(2.0)
    assert not first.is_alive() and not second.is_alive()
    for box_type, response in replies.items():
        assert response.success, response.message
        assert f"carton_type={box_type};" in response.message
        assert f"top ids: {list(rig.expected[box_type])}" in response.message
    assert set(replies) == {"type6", "type7"}


def test_pending_inference_blocks_other_type_and_late_reply_is_discarded(service_module, monkeypatch):
    rig = make_registered_service(service_module, monkeypatch, [(1_000_000_000, 1.0, [1, 3])])
    rig.service.args.camera_timeout = 0.02
    release = threading.Event()
    infer = rig.camera.infer
    calls = []
    rig.configs["/carton_obb/top_sequence/type6"]["confidence"] = 0.61
    rig.configs["/carton_obb/top_sequence/type7"]["confidence"] = 0.71
    def slow_infer(confidence, nms_iou):
        calls.append(confidence)
        if len(calls) == 1:
            assert release.wait(2.0)
        return infer(confidence, nms_iou)
    rig.camera.infer = slow_infer
    try:
        first = rig.callbacks["/carton_obb/top_sequence/type6"](None)
        assert not first.success and "推理响应超时" in first.message
        second = rig.callbacks["/carton_obb/top_sequence/type7"](None)
        assert not second.success and "前次视觉推理尚未返回" in second.message
        assert calls == [0.61]
    finally:
        release.set()
    rig.service._pending_inference.result(timeout=1.0)
    fresh = rig.callbacks["/carton_obb/top_sequence/type7"](None)
    assert fresh.success and "carton_type=type7;" in fresh.message
    assert "top ids: [3, 6]" in fresh.message
    assert calls == [0.61, 0.71]


def test_type_route_recheck_keeps_its_geometry_for_both_frames(service_module, monkeypatch):
    rig = make_registered_service(service_module, monkeypatch, [
        (1_000_000_000, 1.0, [1, None, 3]),
        (1_020_000_000, 1.02, [1, 2, 3]),
    ])
    rig.configs["/carton_obb/top_sequence/type6"]["slot_xy_map"][3] = SLOT_XY[2]
    response = rig.callbacks["/carton_obb/top_sequence/type6"](None)
    assert response.success, response.message
    assert "carton_type=type6;" in response.message
    assert "top ids: [1, 3, 6]" in response.message
    assert rig.camera.calls == 2
    assert rig.service.config["slot_xy_map"] == SLOT_XY

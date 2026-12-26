"""离线验证大寰搬箱 Tag 检测与关键点衔接，保留旧 NodePercep 的独立诊断测试。"""

import logging
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rospy
from py_trees.blackboard import Blackboard, Client
from py_trees.common import Status

from core.domain.perception import TagDetection, TagPoseDeg
from core.domain.pose import Pose6D
from core.domain.result import Result
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes.detect_tag import DetectTag
from orchestration.nodes.legacy.perception.node_percep import NodePercep
from orchestration.nodes.legacy.perception import tag_diagnostics
from orchestration.utils.blackboard_utils import apply_blackboard_data_from_json
from skills.perception.detect_tag import DetectTagSkill

pytestmark = pytest.mark.unit
_SCENARIO = Path(__file__).resolve().parents[1] / "orchestration/scenarios/grasp_mtbf_dhpg"


@pytest.fixture
def offline(monkeypatch, tmp_path):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr(Blackboard, "storage", {})
    hardware = Mock()
    hardware.perception.start.return_value = hardware.perception.stop.return_value = Result.ok()
    hardware.perception.get_tag_detections.return_value = []
    monkeypatch.setattr("orchestration.shared_hardware._shared_hardware", hardware)
    monkeypatch.setattr(tag_diagnostics, "_CONFIG_DIR", tmp_path)
    (tmp_path / "camera_config.yaml").write_text("camera: {}\n")
    (tmp_path / "apriltag_config.yaml").write_text("standalone_tags: [{id: 0}, {id: 6}]\n")
    clock = Mock(return_value=100.0)
    monkeypatch.setattr("time.monotonic", clock)
    monkeypatch.setattr(rospy.core, "is_initialized", lambda: True)
    monkeypatch.setattr(rospy, "get_time", clock)
    subscribers = [Mock() for _ in range(4)]
    monkeypatch.setattr(rospy, "Subscriber", Mock(side_effect=subscribers))
    timer = Mock()
    monkeypatch.setattr(tag_diagnostics.threading, "Timer", timer)
    return SimpleNamespace(clock=clock, timer=timer, hardware=hardware, perception=hardware.perception,
                           subscribers=subscribers)


@pytest.fixture
def dhpg_tree(offline, monkeypatch, tmp_path):
    config = tmp_path / "apriltag_config.yaml"
    config.write_text("tag_family: tag16h5\nstandalone_tags: [{id: 0, size: 0.1}, {id: 6, size: 0.1}]\n")
    monkeypatch.setattr("orchestration.nodes.detect_tag.DEFAULT_CONFIG_PATH", str(config))
    monkeypatch.setattr("orchestration.nodes.detect_tag.get_shared_hardware", lambda: offline.hardware)
    # 不启动后台线程，以便逐帧推进时钟并验证等待期间的日志。
    monkeypatch.setattr(DetectTagSkill, "start_async", lambda self: Result.ok())
    board = Client(name="dhpg_diagnostics")
    apply_blackboard_data_from_json(board, str(_SCENARIO / "board.json"))
    factory = BehaviorTreeFactory(board, enable_parallel_loading=False,
                                  subtree_json_path=str(_SCENARIO / "py_tree_child.json"))
    tree = factory.load_tree_from_json(str(_SCENARIO / "py_tree.json"))
    nodes = list(tree.root.iterate())
    assert not any(isinstance(n, NodePercep) or n.__class__.__name__ == "NodeWaitForBlackboard" for n in nodes)
    return {n.label: n for n in nodes if hasattr(n, "label")}


@pytest.mark.parametrize("phase, target, error_code, reason", [
    ("pick", 0, "NO_FRAME", "/camera 尚无 RGB 图像"),
    ("place", 6, "NO_TAG", "本帧未检出目标标签 [6]"),
])
def test_dhpg_tag_timeout_reports_early_without_legacy_topics(
    offline, dhpg_tree, caplog, phase, target, error_code, reason,
) -> None:
    detector = dhpg_tree[f"detect_{phase}_tag"]
    assert isinstance(detector, DetectTag)
    offline.hardware.detect_tag.return_value = Result.fail(reason, error_code=error_code)
    caplog.set_level(logging.INFO, logger="orchestration.nodes.detect_tag")
    detector.tick_once()
    assert detector.status == Status.RUNNING, detector.feedback_message
    config = offline.hardware.detect_tag.call_args.args[0]
    assert config["camera_name"] == "/camera"
    assert config["target_frame"] == "base_link"
    assert config["max_frame_age_sec"] == Blackboard.get("real_tag_timeout_sec")
    assert config["tag_id"] == [target]
    for elapsed, status in ((1.0, Status.RUNNING), (3.0, Status.FAILURE)):
        offline.clock.return_value = 100.0 + elapsed
        caplog.clear()
        detector.tick_once()
        assert detector.status == status, detector.feedback_message
        assert any(detector.label in line and f"target=[{target}]" in line and reason in line
                   for line in caplog.messages)
    assert "超时" in detector.feedback_message
    assert Blackboard.get(f"{phase}_tag_xyz") is None
    assert Blackboard.get(f"{phase}_tags") is None
    rospy.Subscriber.assert_not_called()
    offline.perception.start.assert_not_called()
    offline.perception.stop.assert_not_called()


def test_dhpg_direct_virtual_uses_current_id_without_hardware(offline, dhpg_tree, monkeypatch) -> None:
    detector = dhpg_tree["detect_pick_tag"]
    hardware = Mock(side_effect=AssertionError("直接使用虚拟目标时无需相机"))
    monkeypatch.setattr("orchestration.nodes.detect_tag.get_shared_hardware", hardware)
    Blackboard.set("use_virtual_tag", True)
    Blackboard.set("pick_tag_id", [6])
    detector.tick_once()
    assert detector.status == Status.SUCCESS, detector.feedback_message
    tag, = Blackboard.get("pick_tags")
    assert tag.is_virtual and tag.tag_id == 6 and tag.frame_id == "base_link"
    assert tag.pose_in_world.to_list() == Blackboard.get("virtual_tag_pick")
    assert Blackboard.get("pick_tag_xyz") == Blackboard.get("virtual_tag_pick")[:3]
    hardware.assert_not_called()


def test_dhpg_fallback_clears_previous_position_and_waits_for_timeout(offline, dhpg_tree) -> None:
    detector = dhpg_tree["detect_place_tag"]
    Blackboard.set("fallback_to_virtual", True)
    Blackboard.set("place_tag_xyz", Blackboard.get("virtual_tag_pick")[:3])
    offline.hardware.detect_tag.return_value = Result.fail("无相机", error_code="CAMERA_UNAVAILABLE")
    for elapsed in (0.0, 2.99):
        offline.clock.return_value = 100.0 + elapsed
        detector.tick_once()
        assert detector.status == Status.RUNNING, detector.feedback_message
        assert Blackboard.get("place_tags") is None
        assert Blackboard.get("place_tag_xyz") is None
    offline.clock.return_value = 103.0
    detector.tick_once()
    assert detector.status == Status.SUCCESS, detector.feedback_message
    tag, = Blackboard.get("place_tags")
    assert tag.is_virtual and tag.tag_id == 6
    assert Blackboard.get("place_tag_xyz") == Blackboard.get("virtual_tag_place")[:3]


@pytest.mark.parametrize("phase, target", [("pick", 0), ("place", 6)])
def test_dhpg_key_points_use_only_stable_base_position(offline, dhpg_tree, phase, target) -> None:
    detector = dhpg_tree[f"detect_{phase}_tag"]
    compute = dhpg_tree[f"compute_{phase}_key_points"]
    xyz = Blackboard.get(f"virtual_tag_{phase}")[:3]
    template = Blackboard.get(phase)
    for seq in range(1, 4):
        offline.clock.return_value += 0.1
        pose = Pose6D(x=xyz[0], y=xyz[1], z=xyz[2], yaw=math.pi / 2)
        tag = TagDetection(target, pose, timestamp=offline.clock(), frame_sequence=seq)
        offline.hardware.detect_tag.return_value = Result.ok(data=[tag])
        detector.tick_once()
        if seq < 3:
            assert detector.status == Status.RUNNING, detector.feedback_message
            assert Blackboard.get(f"{phase}_tag_xyz") is None
        else:
            assert detector.status == Status.SUCCESS, detector.feedback_message
    detected, = Blackboard.get(f"{phase}_tags")
    assert detected.tag_id == target and not detected.is_virtual
    assert isinstance(detected.pose_in_world, TagPoseDeg)
    assert detected.pose_in_world.yaw == pytest.approx(90)
    assert Blackboard.get(f"{phase}_tag_xyz") == xyz
    compute.tick_once()
    assert compute.status == Status.SUCCESS, compute.feedback_message
    dx, dy, dz = Blackboard.get(f"{phase}_position_offset")
    length, width, _ = Blackboard.get("box_size")
    commands = {entry["planner_index"]: entry["cmd_vec"] for entry in Blackboard.get(phase)}
    for planner, sign in ((6, 1), (7, -1)):
        expected = [xyz[0] + dx + length / 2, xyz[1] + dy + sign * width / 2, xyz[2] + dz]
        assert commands[planner][:3] == pytest.approx(expected)
        original = next(entry["cmd_vec"] for entry in template if entry["planner_index"] == planner)
        assert commands[planner][3:] == original[3:]
    offline.perception.start.assert_not_called()


def test_first_report_while_waiting_for_detector_start(offline, caplog) -> None:
    caplog.set_level(logging.INFO, logger=tag_diagnostics.__name__)

    def timeout() -> Result:
        offline.timer.return_value.start.assert_called_once()
        offline.clock.return_value = 101.0
        offline.timer.call_args.args[1]()
        assert "等待中" in caplog.text and "头部 RGB 话题无近期消息" in caplog.text
        offline.clock.return_value = 105.0
        return Result.fail("5s 内未收到检测消息")

    offline.perception.start.side_effect = timeout
    node = NodePercep("p", "detect_pick_tag", "ns", {"tag_ids": [0], "diagnostic_tag_id": 0})
    node.tick_once()
    assert node.status == Status.FAILURE
    assert "5s 内未收到检测消息" in caplog.text
    offline.timer.return_value.cancel.assert_called_once()
    for sub in offline.subscribers:
        sub.unregister.assert_called_once()


def test_custom_topics_distinguish_raw_target_from_empty_output(offline, tmp_path, caplog) -> None:
    (tmp_path / "camera_config.yaml").write_text(
        "camera: {head_camera_namespace: /head, apriltag_topic: /converted}\n"
    )
    (tmp_path / "apriltag_config.yaml").write_text("standalone_tags: [{id: 1}]\n")
    caplog.set_level(logging.INFO, logger=tag_diagnostics.__name__)
    node = NodePercep("p", "detect", "ns", {"tag_ids": [0], "diagnostic_tag_id": 0})
    node.tick_once()
    assert "target=0 未配置在 apriltag_config.yaml" in caplog.text
    subscriptions = {c.args[0]: c for c in rospy.Subscriber.call_args_list}
    # 不能改变既有相机订阅的队列或缓冲区大小。
    assert subscriptions["/head/color/image_raw"].kwargs == {}
    assert subscriptions["/head/color/camera_info"].kwargs == {}
    offline.clock.return_value += 1
    subscriptions["/tag_detections"].args[2](SimpleNamespace(detections=[SimpleNamespace(id=[0])]))
    subscriptions["/converted"].args[2](SimpleNamespace(detections=[]))
    offline.timer.call_args.args[1]()
    assert "原始检测出现过目标，转换后未见" in caplog.text
    assert "/tag_detections n=1 age=0.00s ids=[0]" in caplog.text
    assert "/converted n=1 age=0.00s ids=[]" in caplog.text
    assert node.global_blackboard.get("latest_tag_0") is None
    node.stop(Status.INVALID)
    caplog.clear()
    offline.timer.call_args.args[1]()
    assert not caplog.messages


def test_partial_subscription_failure_preserves_detector_lifecycle(offline) -> None:
    first = offline.subscribers[0]
    rospy.Subscriber.side_effect = [first, RuntimeError("unavailable")]
    node = NodePercep("p", "detect", "ns", {"tag_ids": [0], "diagnostic_tag_id": 0})
    node.tick_once()
    assert node.status == Status.RUNNING
    offline.perception.start.assert_called_once()
    first.unregister.assert_called_once()
    offline.timer.return_value.start.assert_not_called()
    node.stop(Status.INVALID)
    offline.perception.stop.assert_called_once()


def test_diagnostics_include_timestamp_when_cached_tag_is_rewritten(offline, caplog) -> None:
    caplog.set_level(logging.INFO, logger=tag_diagnostics.__name__)
    tag = TagDetection(0, Pose6D(), timestamp=99.0)
    offline.perception.get_tag_detections.return_value = [tag]
    node = NodePercep("p", "detect", "ns", {"tag_ids": [0], "diagnostic_tag_id": 0})
    node.tick_once()
    offline.clock.return_value = 101.0
    callbacks = {c.args[0]: c.args[2] for c in rospy.Subscriber.call_args_list}
    callbacks["/robot_tag_info"](SimpleNamespace(detections=[SimpleNamespace(id=[0])]))
    node.tick_once()
    offline.timer.call_args.args[1]()
    assert "stamp=99.0 ros_now=101.0 xyz_valid=True" in caplog.text
    assert "/robot_tag_info n=1" in caplog.text
    assert node.global_blackboard.get("latest_tag_0") is tag
    node.stop(Status.INVALID)


@pytest.mark.parametrize("mode", ["dry_run", "virtual", "unconfigured"])
def test_no_diagnostic_subscriptions_when_skipped(offline, monkeypatch, mode) -> None:
    params = {"tag_ids": [0], "use_virtual_tag": mode == "virtual"}
    if mode != "unconfigured":
        params["diagnostic_tag_id"] = 0
    if mode == "dry_run":
        monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    node = NodePercep("p", "detect", "ns", params)
    node.tick_once()
    node.stop(Status.INVALID)
    rospy.Subscriber.assert_not_called()
    offline.timer.assert_not_called()

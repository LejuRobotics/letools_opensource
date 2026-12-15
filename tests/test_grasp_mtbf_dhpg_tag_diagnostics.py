"""只 tick 大寰场景的 Tag 检测并行组，离线模拟 ROS 消息和计时器。"""

import logging
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rospy
from py_trees.blackboard import Blackboard, Client
from py_trees.common import Status

from core.domain.perception import TagDetection
from core.domain.pose import Pose6D
from core.domain.result import Result
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory
from orchestration.nodes.node_percep import NodePercep
from orchestration.nodes.utils import tag_diagnostics
from orchestration.utils.blackboard_utils import apply_blackboard_data_from_json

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
    return SimpleNamespace(clock=clock, timer=timer, perception=hardware.perception,
                           subscribers=subscribers)


@pytest.mark.parametrize("phase, target, reason", [
    ("pick", 0, "头部 RGB 话题无近期消息"),
    ("place", 6, "本轮未输出目标 ID"),
])
def test_dhpg_tag_timeout_reports_early_and_releases_subscribers(
    offline, caplog, phase, target, reason,
) -> None:
    board = Client(name="dhpg_diagnostics")
    apply_blackboard_data_from_json(board, str(_SCENARIO / "board.json"))
    factory = BehaviorTreeFactory(board, enable_parallel_loading=False,
                                  subtree_json_path=str(_SCENARIO / "py_tree_child.json"))
    tree = factory.load_tree_from_json(str(_SCENARIO / "py_tree.json"))
    group = next(n for n in tree.root.iterate() if n.name == f"{phase}_tag_detection")
    caplog.set_level(logging.INFO, logger=tag_diagnostics.__name__)
    group.tick_once()
    assert group.status == Status.RUNNING
    callbacks = {c.args[0]: c.args[2] for c in rospy.Subscriber.call_args_list}
    assert set(callbacks) == {"/camera/color/image_raw", "/camera/color/camera_info",
                              "/tag_detections", "/robot_tag_info"}
    assert offline.timer.call_args.args[0] == 1.0
    offline.timer.return_value.start.assert_called_once()
    prefix = f"[Tag诊断] [detect_{phase}_tag] target={target}"
    for elapsed in (1.0, 3.0):
        offline.clock.return_value = 100.0 + elapsed
        if phase == "place":
            for callback in callbacks.values():
                callback(SimpleNamespace(detections=[]))
        caplog.clear()
        if elapsed == 1.0:
            offline.timer.call_args.args[1]()
            assert group.status == Status.RUNNING
        else:
            group.tick_once()
            assert group.status == Status.FAILURE
        assert any(prefix in line and reason in line for line in caplog.messages)
    for sub in offline.subscribers:
        sub.unregister.assert_called_once()
    offline.perception.stop.assert_called_once()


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

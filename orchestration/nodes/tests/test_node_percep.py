# -*- coding: utf-8 -*-
"""NodePercep 单元测试。"""
import logging
import os
import pytest
from unittest.mock import patch, MagicMock
from py_trees.blackboard import Blackboard
from py_trees.common import Status

from orchestration.nodes.legacy.perception.node_percep import NodePercep
from core.domain.perception import TagDetection
from core.domain.pose import Pose6D
from core.domain.result import Result

pytestmark = pytest.mark.unit


def test_dry_run_returns_success_without_writing():
    """干跑模式 → 直接 SUCCESS,不调 hardware。"""
    os.environ["STUDIO_DRY_RUN"] = "1"
    try:
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1]})
        node.initialise()
        assert node.update() == Status.SUCCESS
    finally:
        del os.environ["STUDIO_DRY_RUN"]


def test_real_run_writes_blackboard_when_tag_detected():
    """非干跑 + mock SDK 返回 tag → 写黑板 latest_tag_<id> + version。"""
    if "STUDIO_DRY_RUN" in os.environ:
        del os.environ["STUDIO_DRY_RUN"]
    fake_tag = MagicMock(tag_id=1, pose_in_world=MagicMock(), size=0.1, confidence=1.0)
    mock_hw = MagicMock()
    mock_hw.perception.start.return_value = Result.ok()
    mock_hw.perception.stop.return_value = Result.ok()
    mock_hw.perception.get_tag_detections.return_value = [fake_tag]
    with patch("orchestration.nodes.legacy.perception.node_percep.get_shared_hardware", return_value=mock_hw):
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1]})
        node.initialise()
        result = node.update()
        assert result == Status.RUNNING
        assert getattr(node.global_blackboard, "latest_tag_1", None) is fake_tag
        assert getattr(node.global_blackboard, "latest_tag_1_version", 0) == 1
        mock_hw.perception.start.assert_called_once()
        node.terminate(Status.INVALID)
        mock_hw.perception.stop.assert_called_once()
        # 下游可能在检测阶段结束后使用已观测到的 Tag，保留黑板快照。
        assert getattr(node.global_blackboard, "latest_tag_1", None) is fake_tag


def test_real_run_updates_each_target_once_per_tick(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr(Blackboard, "storage", {})
    first_tag = MagicMock(tag_id=1)
    second_tag = MagicMock(tag_id=2)
    duplicate_tag = MagicMock(tag_id=1)
    other_tag = MagicMock(tag_id=3)
    hardware = MagicMock()
    hardware.perception.start.return_value = Result.ok()
    hardware.perception.get_tag_detections.return_value = [other_tag, first_tag, duplicate_tag, second_tag]

    with patch("orchestration.nodes.legacy.perception.node_percep.get_shared_hardware", return_value=hardware):
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1, 2]})
        node.initialise()
        assert node.update() == Status.RUNNING
        assert node.global_blackboard.get("latest_tag_1") is first_tag
        assert node.global_blackboard.get("latest_tag_1_version") == 1
        assert node.global_blackboard.get("latest_tag_2") is second_tag
        assert node.global_blackboard.get("latest_tag_2_version") == 1
        assert "/latest_tag_3" not in Blackboard.storage

        new_second_tag = MagicMock(tag_id=2)
        hardware.perception.get_tag_detections.return_value = [new_second_tag]
        assert node.update() == Status.RUNNING
        assert node.global_blackboard.get("latest_tag_1_version") == 1
        assert node.global_blackboard.get("latest_tag_2") is new_second_tag
        assert node.global_blackboard.get("latest_tag_2_version") == 2


def test_logs_pose_list_and_reports_new_target_before_log_interval(monkeypatch, caplog):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    monkeypatch.setattr(Blackboard, "storage", {})
    caplog.set_level(logging.INFO, logger="orchestration.nodes.legacy.perception.node_percep")

    first = TagDetection(1, Pose6D(z=1.1), frame_id="base_link")
    second = TagDetection(2, Pose6D(x=0.7, y=0.2, z=1.1, yaw=0.3, pitch=0.2, roll=0.1), frame_id="odom")
    hardware = MagicMock()
    hardware.perception.start.return_value = Result.ok()
    hardware.perception.stop.return_value = Result.ok()
    hardware.perception.get_tag_detections.return_value = [first]

    with patch("orchestration.nodes.legacy.perception.node_percep.get_shared_hardware", return_value=hardware), \
         patch("orchestration.nodes.legacy.perception.node_percep.monotonic") as clock:
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1, 2]})
        node.initialise()
        clock.return_value = 10.0
        assert node.update() == Status.RUNNING
        clock.return_value = 10.1
        assert node.update() == Status.RUNNING
        hardware.perception.get_tag_detections.return_value = [first, second]
        clock.return_value = 10.2
        assert node.update() == Status.RUNNING
        clock.return_value = 11.3
        assert node.update() == Status.RUNNING

        node.terminate(Status.INVALID)
        node.initialise()
        clock.return_value = 11.4
        assert node.update() == Status.RUNNING

    logs = [record for record in caplog.records if record.name == "orchestration.nodes.legacy.perception.node_percep"]
    assert len(logs) == 4
    first_pose = {"tag_id": 1, "frame_id": "base_link", "pose": [0.0, 0.0, 1.1, 0.0, 0.0, 0.0]}
    second_pose = {"tag_id": 2, "frame_id": "odom", "pose": [0.7, 0.2, 1.1, 0.3, 0.2, 0.1]}
    both_poses = [first_pose, second_pose]
    assert [record.args[1] for record in logs] == [[first_pose], both_poses, both_poses, both_poses]


def test_start_failure_returns_failure_without_reading(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    hardware = MagicMock()
    hardware.perception.start.return_value = Result.fail("detector unavailable")
    with patch("orchestration.nodes.legacy.perception.node_percep.get_shared_hardware", return_value=hardware):
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1]})
        node.initialise()
        assert node.update() == Status.FAILURE
        assert "detector unavailable" in node.feedback_message
        hardware.perception.get_tag_detections.assert_not_called()
        node.terminate(Status.FAILURE)
        hardware.perception.stop.assert_called_once()


def test_missing_adapter_returns_failure(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    with patch("orchestration.nodes.legacy.perception.node_percep.get_shared_hardware", return_value=MagicMock(perception=None)):
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1]})
        node.initialise()
        assert node.update() == Status.FAILURE
        node.terminate(Status.FAILURE)


def test_virtual_mode_never_starts_or_stops_hardware(monkeypatch):
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    with patch("orchestration.nodes.legacy.perception.node_percep.get_shared_hardware") as hardware:
        node = NodePercep("p", "percep", "ns", {"tag_ids": [1], "use_virtual_tag": True})
        node.initialise()
        assert node.update() == Status.RUNNING
        node.terminate(Status.INVALID)
        hardware.assert_not_called()

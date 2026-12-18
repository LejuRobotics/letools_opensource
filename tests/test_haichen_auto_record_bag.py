"""海晨独立数采的离线回归，不需要 ROS、相机或 rosbag。"""

import json
import logging
import struct
from datetime import datetime
from types import SimpleNamespace

import pytest

from orchestration.scenarios.haicheng_box_internal.tools import auto_record_bag as recorder


def test_pick_events():
    """只认请求、结果和节点异常，不把同一箱的其他日志当成事件。"""
    for message, kind in (
        ("rosout: [纸箱OBB伺服][请求] box=13, layer=3", "pick_start"),
        ("[纸箱OBB伺服][结果] box=13, frame=base_link", "pick_end"),
        ("[CartonSetCarton] box=13, 异常：超时", "pick_error"),
    ):
        assert recorder.pick_event(message, 42) == {
            "event": kind, "pick_box_index": 13, "epoch": 42,
        }
    assert recorder.pick_event("[纸箱OBB伺服][高度] box=13", 42) is None


def test_diagnostic_tail(tmp_path):
    """实时跟踪跳过历史，只交付完整行，损坏行不影响后续读取。"""
    path = tmp_path / "pallet_servo_v2_diag.jsonl"
    path.write_bytes(b'{"slot": 1}\n')
    reader = recorder.DiagnosticLog(path, logging.getLogger(__name__))
    with path.open("ab") as stream:
        stream.write(b'broken\n\x00{"slot":')
    assert list(reader.read_new()) == []
    with path.open("ab") as stream:
        stream.write(b' 2}\n')
    assert list(reader.read_new()) == [{"slot": 2}]
    assert list(reader.read_new()) == []


def test_replay_merges_pick_and_place_without_recording(tmp_path, monkeypatch, caplog):
    """回放合并两类日志，重复镜像只计一次，同一箱的初终伺服共用编号。"""
    def disallow_live(*args, **kwargs):
        pytest.fail("回放不应连接 ROS 或创建录包进程")

    monkeypatch.setattr(recorder, "_listen", disallow_live)
    monkeypatch.setattr(recorder, "BagProcess", disallow_live)
    monkeypatch.setattr(recorder, "_init_logger", lambda: logging.getLogger(__name__))
    caplog.set_level(logging.INFO, logger=__name__)

    start = datetime(2026, 1, 1, 10).timestamp()
    request = "[2026-01-01 10:00:01] [纸箱OBB伺服][请求] box=13, layer=3\n"
    (tmp_path / "LeTools_20260101_100000.log").write_text(
        request * 2 + "[2026-01-01 10:00:02] [纸箱OBB伺服][结果] box=13\n"
        "[2026-01-01 10:00:08] [纸箱OBB伺服][请求] box=15\n",
        encoding="utf-8",
    )
    events = [{"event": "heartbeat", "slot": 0, "epoch": start}]
    for offset, stage in ((3, 1), (5, 0)):
        for i, kind in enumerate(("attempt_start", "attempt_summary")):
            events.append(dict(event=kind, stage=stage, slot=3, epoch=start + offset + i))
    diag = tmp_path / "pallet_servo_v2_diag.jsonl"
    diag.write_text("".join(json.dumps(row) + "\n" for row in events), encoding="utf-8")
    output = tmp_path / "dataset"
    assert recorder.main(["--replay", "--machine-id", "2", "--diag-log", str(diag),
                          "--output-dir", str(output)]) == 0
    assert not output.exists()
    assert [line.rsplit("/", 1)[-1] for line in caplog.messages if "[预览]" in line] == [
        "2_0_empty.bag  pick=None slot=0",
        "2_1_pick.bag  pick=13 slot=None",
        "2_1_initial.bag  pick=13 slot=3",
        "2_1_final.bag  pick=13 slot=3",
        "2_2_pick.bag  pick=15 slot=None",
    ]


@pytest.mark.parametrize("rgbd", [False, True])
def test_sampling_preserves_tf_and_only_saves_matching_pairs(rgbd):
    """单路抽首帧和第三帧，双路按匹配对抽帧，超窗丢弃，TF 不抽。"""
    color, depth = recorder.COLOR, recorder.DEPTH
    topics = (color, depth, "/tf") if rgbd else (color, "/tf")
    saved = []

    def write(topic, msg, t, connection_header):
        bag._topic_connections.setdefault(topic, object())
        saved.append((topic, t))

    bag = SimpleNamespace(_topic_connections={}, write=write)
    writer = recorder.SampledBagWriter(bag, topics, save_every=2)
    for topic, ms in (
        (color, 0), ("/tf", 1), (depth, 9), (color, 40), (depth, 45),
        (depth, 90), (color, 91), (color, 130), (depth, 149), ("/tf", 150),
    ):
        if topic in topics:
            kind = "tf2_msgs/TFMessage" if topic == "/tf" else "sensor_msgs/Image"
            msg = SimpleNamespace(_buff=struct.pack("<III", 0, 1, ms * 1_000_000),
                                  _connection_header={"type": kind, "md5sum": "test"})
            writer.enqueue(topic, msg, ms)
    writer.close()
    writer.drain()

    expected = [(color, 0), ("/tf", 1), (color, 91), ("/tf", 150)]
    if rgbd:
        expected[2:2] = [(depth, 9), (depth, 90)]
    assert saved == expected
    assert writer.stats["saved_images"] == (4 if rgbd else 2)
    assert writer.stats["unmatched_images"] == (2 if rgbd else 0)

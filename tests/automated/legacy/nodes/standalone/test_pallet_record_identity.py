"""Exercise record lifecycle and slot guards without ROS or physical actions."""
from copy import deepcopy
import json

import pytest

from orchestration.nodes.node_pallet_servo_v2 import NodePalletServoV2
from orchestration.nodes.pallet_servo_plan import STAGE_FINAL
from tests.automated.legacy.nodes.standalone.test_node_pallet_servo_v2 import _fake_ros_modules, _fake_servo_msgs
from tests.automated.legacy.nodes.standalone.test_node_pallet_servo_v2_plan import make_box_type_node
from skills.perception.pallet_servo_v2.pallet_identity import bind_record_box_type

pytestmark = pytest.mark.unit


def record_node(path, action="", servo=None):
    node = NodePalletServoV2("record", "record", "", {
        "pallet_record_path": str(path), "action_box_type": action,
        "action_servo_box_type": servo, "diag_log_path": "off",
    })
    node._load_pallet_record()
    return node


def observed_record(node):
    sample = dict(origin_mm=[0.0, 0.0, 1.0], normal=[0.0, 0.0, 1.0], D_mm=1.0)
    node._observe_samples = [sample] * node._record_samples
    return node._finish_pallet_record(timed_out=False)


def legacy_record():
    return {"version": 1, "D_mm": 1.0, "plane_z_mm": 1.0, "normal": [0.0, 0.0, 1.0],
            "action_box_type": "type5", "placements_by_box_type": {"0": {"placed_slots": [1]}}}


@pytest.mark.parametrize("action, servo", [("type5", 0), ("type6", 1), ("type7", 2)])
def test_observed_identity_persists_across_restarts_and_settlement(tmp_path, action, servo):
    path = tmp_path / "record.json"
    first = record_node(path, action, servo)
    assert observed_record(first)
    saved = json.loads(path.read_text())
    assert saved["action_box_type"] == action and saved["action_servo_box_type"] == servo
    assert saved["placements_by_box_type"] == {}
    restarted = record_node(path, action, servo)
    slot = restarted.reserve_carton_slot(servo, "horizontal", "same:1", [1, 2])
    restarted.settle_carton_slot(servo, slot, "same:1", "placed")
    saved = json.loads(path.read_text())
    assert saved["placements_by_box_type"][str(servo)]["placed_slots"] == [slot]
    assert saved["action_box_type"] == action
    before = path.read_bytes()
    changed = record_node(path, "type7" if action != "type7" else "type5")
    with pytest.raises(ValueError, match="新建目标托盘"):
        changed.reserve_carton_slot(servo, "horizontal", "other:1", [1, 2])
    assert path.read_bytes() == before


def test_new_observation_replaces_previous_type_and_pending_reservations(tmp_path):
    path = tmp_path / "record.json"
    first = record_node(path, "type5", 0)
    assert observed_record(first)
    first.reserve_carton_slot(0, "horizontal", "old:1", [1, 2])
    replacement = record_node(path, "type7", 2)
    assert observed_record(replacement)
    record = json.loads(path.read_text())
    assert record["action_box_type"] == "type7"
    assert record["placements_by_box_type"] == {} and "reserved_by_box_type" not in record
    assert replacement._record_epoch == 1  # Existing notification, not a persistent pallet ID.


@pytest.mark.parametrize("failure", ["samples", "save"])
def test_failed_new_observation_keeps_old_file_and_identity(tmp_path, monkeypatch, failure):
    path = tmp_path / "record.json"
    path.write_text(json.dumps(bind_record_box_type(legacy_record(), "type5")))
    before = path.read_bytes()
    node = record_node(path, "type6", 1)
    original = deepcopy(node._record)
    if failure == "samples":
        assert not node._finish_pallet_record(timed_out=True)
    else:
        def fail_save(record):
            raise OSError("simulated record write failure")
        monkeypatch.setattr(node, "_save_pallet_record", fail_save)
        assert not observed_record(node)
    assert path.read_bytes() == before and node._record == original


def test_explicit_type5_adds_servo_metadata_only_on_successful_existing_writer(tmp_path):
    path = tmp_path / "record.json"
    path.write_text(json.dumps(legacy_record()))
    original = path.read_bytes()
    node = record_node(path, "type5", 0)
    assert path.read_bytes() == original
    assert node.reserve_carton_slot(0, "horizontal", "continued:1", [1, 2]) == 2
    record = json.loads(path.read_text())
    assert record["action_box_type"] == "type5"
    assert record["placements_by_box_type"]["0"]["placed_slots"] == [1]


def test_unbound_static_caller_cannot_write_another_servo_type_to_bound_pallet(tmp_path, monkeypatch):
    _fake_ros_modules(monkeypatch)
    _fake_servo_msgs(monkeypatch)
    path = tmp_path / "record.json"
    path.write_text(json.dumps(bind_record_box_type(legacy_record(), "type5")))
    node = make_box_type_node(tmp_path, pallet_record_path=str(path))
    original = path.read_bytes()
    prior = (node._active_slot, node._slot_version, node._active_plan)
    ok, message = node._activate_slot(1, box_type=1, stage=STAGE_FINAL)
    assert not ok and "拒绝箱型" in message
    assert (node._active_slot, node._slot_version, node._active_plan) == prior
    assert path.read_bytes() == original
    ok, message = node._activate_slot(2, box_type=0, stage=STAGE_FINAL)
    assert ok, message
    saved = json.loads(path.read_text())
    assert saved["action_box_type"] == "type5"
    assert saved["placements_by_box_type"]["0"]["placed_slots"] == [1, 2]


def test_unmarked_old_type_zero_requires_new_observation_after_restart(tmp_path):
    path = tmp_path / "record.json"
    old = legacy_record()
    del old["action_box_type"]
    path.write_text(json.dumps(old))
    original = path.read_bytes()
    node = record_node(path, "type5", 0)
    with pytest.raises(ValueError, match="缺少动作箱型标记"):
        node.reserve_carton_slot(0, "horizontal", "continued:1", [1, 2])
    assert path.read_bytes() == original
    assert observed_record(node)
    record = json.loads(path.read_text())
    assert record["action_box_type"] == "type5" and record["placements_by_box_type"] == {}

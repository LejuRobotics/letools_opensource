"""Single-type pallet ownership is opt-in and stays in the existing record."""
from copy import deepcopy
from pathlib import Path

import pytest

from skills.perception.pallet_servo_v2.pallet_identity import (
    bind_record_box_type,
    resolve_record_path,
    validate_record_box_type,
    validate_record_servo_type,
)
from skills.perception.pallet_servo_v2.reservations import reserve, settle

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("action, servo", [("type5", 0), ("type6", 1), ("type7", 2)])
def test_fresh_bound_record_reserves_and_settles_only_its_type(action, servo):
    fresh = {"version": 1, "normal": [0, 0, 1]}
    record = bind_record_box_type(fresh, action)
    assert record["action_box_type"] == action
    assert record["action_servo_box_type"] == servo
    assert "action_box_type" not in fresh
    validate_record_box_type(record, action)
    reserved, slot = reserve(record, servo, "horizontal", "order:1", [1, 2])
    assert slot == 2
    assert reserve(reserved, servo, "horizontal", "order:1", [1, 2])[1] == slot
    placed = settle(reserved, servo, slot, "order:1", "placed")
    assert set(placed["placements_by_box_type"]) == {str(servo)}
    validate_record_box_type(placed, action)
    validate_record_servo_type(placed, servo)
    with pytest.raises(ValueError, match="拒绝箱型"):
        reserve(placed, (servo + 1) % 3, "horizontal", "order:2", [1, 2])
    with pytest.raises(ValueError, match="新建目标托盘"):
        validate_record_box_type(placed, "type7" if action != "type7" else "type5")


@pytest.mark.parametrize("old", [
    {"placed_slots": [1]},
    {"placements": {"1": {"slot": 1}}},
    {"placements_by_box_type": {"0": {"placed_slots": [1]}}},
    {"reserved_by_box_type": {"0": {"1": "old-order:1"}}},
])
def test_explicit_type5_record_can_add_servo_metadata_without_losing_slots(old):
    old["action_box_type"] = "type5"
    before = deepcopy(old)
    validate_record_box_type(old, "type5")
    migrated = bind_record_box_type(old, "type5")
    assert old == before
    assert all(migrated[key] == value for key, value in old.items())
    with pytest.raises(ValueError, match="新建目标托盘"):
        validate_record_box_type(old, "type6")


@pytest.mark.parametrize("old", [
    {"placed_slots": [1]},
    {"placements": {"1": {"slot": 1}}},
    {"placements_by_box_type": {"0": {"placed_slots": [1]}}},
    {"reserved_by_box_type": {"0": {"1": "old-order:1"}}},
])
def test_unmarked_legacy_table_zero_does_not_prove_type5(old):
    before = deepcopy(old)
    with pytest.raises(ValueError, match="缺少动作箱型标记"):
        validate_record_box_type(old, "type5")
    with pytest.raises(ValueError, match="缺少动作箱型标记"):
        bind_record_box_type(old, "type5")
    assert old == before


@pytest.mark.parametrize("record", [
    None, {}, {"placements_by_box_type": {}},
    {"placements_by_box_type": {"0": {"placed_slots": []}}},
    {"placements_by_box_type": {"1": {"placed_slots": [1]}}},
    {"placements_by_box_type": {"0": {"placed_slots": [1]}, "2": {}}},
    {"placements_by_box_type": {"0": {"placed_slots": [1]}},
     "reserved_by_box_type": {"1": {"2": "other-order:1"}}},
    {"action_box_type": "type5", "placements_by_box_type": {"1": {"placed_slots": [1]}}},
    {"action_box_type": "", "placements_by_box_type": {}},
    {"action_box_type": "type5", "reserved_by_box_type": {"0": {"1": None}}},
])
def test_unknown_inconsistent_or_mixed_record_cannot_continue(record):
    before = deepcopy(record)
    with pytest.raises(ValueError):
        validate_record_box_type(record, "type5")
    assert record == before


def test_binding_cannot_relabel_an_existing_pallet_even_if_empty():
    original = bind_record_box_type({"placements_by_box_type": {}}, "type5")
    with pytest.raises(ValueError, match="新建目标托盘"):
        bind_record_box_type(original, "type6")
    assert original["action_box_type"] == "type5"


def test_profile_servo_identifier_is_preserved_when_explicitly_injected():
    record = bind_record_box_type({}, "type6", servo_box_type=12)
    validate_record_box_type(record, "type6")
    validate_record_servo_type(record, 12)
    with pytest.raises(ValueError):
        validate_record_servo_type(record, 1)
    with pytest.raises(ValueError):
        bind_record_box_type(record, "type6", servo_box_type=1)


def test_unbound_generic_scene_retains_independent_type_buckets():
    record = {"placements_by_box_type": {}}
    for servo in (0, 1):
        record, slot = reserve(record, servo, "horizontal", f"generic-{servo}:1", [1, 2])
        record = settle(record, servo, slot, f"generic-{servo}:1", "placed")
    assert set(record["placements_by_box_type"]) == {"0", "1"}
    assert "action_box_type" not in record


def test_default_and_explicit_paths_use_the_same_repository_record(tmp_path):
    expected = Path(__file__).resolve().parents[4] / "log" / "pallet_servo_pallet_record.json"
    assert resolve_record_path() == expected
    assert resolve_record_path(tmp_path / "record.json") == tmp_path / "record.json"

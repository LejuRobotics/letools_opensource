"""Optional single-carton-type ownership of the existing pallet record.

Generic V2 scenes keep their multi-type buckets. Studio opts in by binding an
actuation profile to a freshly observed pallet; a bound record also protects
against later writes made by unbound/manual callers.
"""
from copy import deepcopy
from pathlib import Path
from typing import Any, Mapping, Optional, Set, Tuple, Union

from .next_slot import _occupied_from_record

# Historical Haichen action profiles use these V2 table identifiers. Production
# callers pass the identifier from their loaded profile when creating a record.
_DEFAULT_SERVO_TYPES = {"type5": 0, "type6": 1, "type7": 2}


def resolve_record_path(raw: Union[str, Path, None] = "") -> Path:
    """Resolve the same target-pallet file for admission and its vision owner."""
    value = str(raw or "").strip()
    path = Path(value).expanduser() if value else (
        Path(__file__).resolve().parents[3] / "log" / "pallet_servo_pallet_record.json")
    return path.resolve()


def _action_name(value: Any) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("目标托盘缺少有效的 action_box_type，须建立新托盘")
    return value.strip().lower()


def _servo_number(value: Any) -> int:
    if type(value) is not int or value < 0:
        raise ValueError("目标托盘 action_servo_box_type 必须为非负整数")
    return value


def _record_buckets(record: Mapping[str, Any]) -> Tuple[Set[int], bool]:
    """Read all buckets, including pending reservations and legacy flat slots."""
    buckets = set()
    occupied = False
    for field in ("placements_by_box_type", "reserved_by_box_type"):
        table = record.get(field, {})
        if not isinstance(table, dict):
            raise ValueError(f"目标托盘 {field} 不是对象")
        for key, bucket in table.items():
            try:
                number = int(key)
            except (ValueError, TypeError):
                raise ValueError(f"目标托盘含未知箱型桶 {key!r}") from None
            if number < 0 or str(number) != str(key) or not isinstance(bucket, dict):
                raise ValueError(f"目标托盘含无效箱型桶 {key!r}")
            buckets.add(number)
            if field == "placements_by_box_type":
                occupied = bool(_occupied_from_record({field: {str(number): bucket}}, number)) or occupied
            else:
                for slot, owner in bucket.items():
                    if not str(slot).isdigit() or int(slot) < 1 or not isinstance(owner, str) or not owner:
                        raise ValueError("目标托盘预留槽或归属无效")
                occupied = bool(bucket) or occupied
    flat = {key: record[key] for key in ("placed_slots", "placements") if key in record}
    if flat:
        flat_occupied = bool(_occupied_from_record(flat, 0))
        if flat_occupied:
            buckets.add(0)
            occupied = True
    if len(buckets) > 1:
        raise ValueError("目标托盘记录含多个箱型桶，禁止混码；须建立新托盘")
    return buckets, occupied


def _record_identity(record: Mapping[str, Any]) -> Tuple[str, int]:
    if not isinstance(record, dict):
        raise ValueError("未取得有效的目标托盘记录，须建立新托盘")
    buckets, _ = _record_buckets(record)
    if "action_box_type" in record:
        action = _action_name(record["action_box_type"])
        servo = record.get("action_servo_box_type", _DEFAULT_SERVO_TYPES.get(action))
        servo = _servo_number(servo)
        if buckets - {servo}:
            raise ValueError("目标托盘动作箱型与占位桶不一致，须建立新托盘")
        return action, servo
    if "action_servo_box_type" in record:
        raise ValueError("目标托盘只有伺服编号而无动作箱型，须建立新托盘")
    # V2 table 0 was shared by several action profiles, including type1/type4.
    # Neither its occupancy nor task_id owners prove a historical type5 pallet.
    raise ValueError("目标托盘缺少动作箱型标记，箱型无法确认，须先重新观测新托盘")


def validate_record_box_type(record: Mapping[str, Any], action_box_type: str) -> None:
    """Reject a continuation that would change the current pallet's carton type."""
    expected = _action_name(action_box_type)
    actual, _ = _record_identity(record)
    if actual != expected:
        raise ValueError(f"当前目标托盘为 {actual}，本单为 {expected}；更换箱型必须新建目标托盘")


def bind_record_box_type(record: Mapping[str, Any], action_box_type: str,
                         *, servo_box_type: Optional[int] = None) -> dict:
    """Bind a fresh record or annotate a matching legacy record without clearing it."""
    action = _action_name(action_box_type)
    if not isinstance(record, dict):
        raise ValueError("未取得有效的目标托盘记录")
    servo = _servo_number(_DEFAULT_SERVO_TYPES.get(action) if servo_box_type is None else servo_box_type)
    buckets, occupied = _record_buckets(record)
    if "action_box_type" in record or "action_servo_box_type" in record or occupied:
        validate_record_box_type(record, action)
        _, previous_servo = _record_identity(record)
        if previous_servo != servo:
            raise ValueError("目标托盘已绑定其他伺服槽位表，须建立新托盘")
    if buckets - {servo}:
        raise ValueError("目标托盘动作箱型与占位桶不一致，须建立新托盘")
    updated = deepcopy(record)
    updated["action_box_type"] = action
    updated["action_servo_box_type"] = servo
    return updated


def validate_record_servo_type(record: Any, servo_box_type: int) -> None:
    """Protect bound records even when a manual caller has no action context."""
    if not isinstance(record, dict) or "action_box_type" not in record:
        return
    action, expected = _record_identity(record)
    if int(servo_box_type) != expected:
        raise ValueError(f"当前目标托盘绑定 {action} 的伺服箱型 {expected}，拒绝箱型 {servo_box_type}")

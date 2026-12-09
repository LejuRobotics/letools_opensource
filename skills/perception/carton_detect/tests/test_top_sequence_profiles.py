"""Validate per-carton routing and uncalibrated field templates without ROS."""
import sys
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))
from top_sequence import infer_top_sequence, load_profile_configs

SCENE = PACKAGE.parents[2] / "orchestration/scenarios/scenarios_internal/carton_obb_trt_service_v2"


def test_shipped_profiles_match_carton_layouts_and_require_field_calibration():
    configs = load_profile_configs(str(SCENE / "top_sequence_profiles.yaml"))
    assert set(configs) == {f"/carton_obb/top_sequence/type{number}" for number in (5, 6, 7)}
    for box_type, per_layer, layers, height in (("type5", 5, 5, 0.22),
                                               ("type6", 6, 4, 0.25),
                                               ("type7", 6, 4, 0.27)):
        config = configs[f"/carton_obb/top_sequence/{box_type}"]
        assert (config["carton_type"], config["boxes_per_layer"], config["max_layers"],
                config["box_height_m"]) == (box_type, per_layer, layers, height)
        assert sorted(config["slot_xy_map"]) == list(range(1, per_layer + 1))
        assert not config["slots_calibrated"]
        assert all(xy == (0.0, 0.0) for xy in config["slot_xy_map"].values())
        result = infer_top_sequence([], config, 0, 0)
        assert not result["success"] and "未标定" in result["message"]
        assert not result["top_ids"]


def write_catalog(tmp_path, profiles):
    for number in (5, 6, 7):
        filename = f"top_sequence_type{number}.yaml"
        (tmp_path / filename).write_bytes((SCENE / filename).read_bytes())
    path = tmp_path / "catalog.yaml"
    path.write_text(yaml.safe_dump({"profiles": profiles}))
    return path


def test_profile_files_resolve_relative_to_catalog_not_working_directory(tmp_path, monkeypatch):
    path = write_catalog(tmp_path, {"type6": {
        "service_name": "/site/top/type6", "config": "top_sequence_type6.yaml"}})
    monkeypatch.chdir("/tmp")
    config = load_profile_configs(str(path))["/site/top/type6"]
    assert config["carton_type"] == "type6"
    assert config["boxes_per_layer"] == 6


@pytest.mark.parametrize("profiles,reason", [
    ({"type5": {"service_name": "/carton_obb/top_sequence", "config": "top_sequence_type5.yaml"}},
     "覆盖默认入口"),
    ({"type5": {"service_name": "/same", "config": "top_sequence_type5.yaml"},
      "type6": {"service_name": "/same", "config": "top_sequence_type6.yaml"}}, "重复"),
    ({"type5": {"service_name": "/top/type5", "config": "top_sequence_type6.yaml"}}, "不一致"),
    ({"type6": {"service_name": "relative/type6", "config": "top_sequence_type6.yaml"}}, "绝对 ROS"),
    ({"type6": {"service_name": "/top/type6"}}, "缺少 config"),
    ({}, "非空 profiles"),
])
def test_invalid_profile_routes_are_rejected_before_ros_startup(tmp_path, profiles, reason):
    path = write_catalog(tmp_path, profiles)
    with pytest.raises(ValueError, match=reason):
        load_profile_configs(str(path))


def test_custom_default_endpoint_cannot_be_shadowed(tmp_path):
    path = write_catalog(tmp_path, {"type6": {
        "service_name": "/site/default", "config": "top_sequence_type6.yaml"}})
    with pytest.raises(ValueError, match="覆盖默认入口"):
        load_profile_configs(str(path), "/site/default")


@pytest.mark.parametrize("box_type,per_layer,total", [("type5", 5, 25), ("type6", 6, 24), ("type7", 6, 24)])
def test_each_profile_matches_every_slot_with_synthetic_calibration(box_type, per_layer, total):
    config = load_profile_configs(str(SCENE / "top_sequence_profiles.yaml"))[
        f"/carton_obb/top_sequence/{box_type}"]
    config.update(slots_calibrated=True, slot_match_max_dist_m=0.05)
    config["slot_xy_map"] = {slot: (1.0, -0.6 + 0.2 * slot)
                             for slot in range(1, per_layer + 1)}
    z_center = config["pallet_height_m"] + (config["max_layers"] - 0.5) * config["box_height_m"]
    points = [{"index": slot - 1, "x": xy[0], "y": xy[1], "z": z_center}
              for slot, xy in config["slot_xy_map"].items()]
    result = infer_top_sequence(points, config, per_layer, per_layer)
    assert result["success"], result["message"]
    assert result["top_ids"] == list(range(1, per_layer + 1))
    assert result["total_count"] == total
    assert f"carton_type={box_type};" in result["message"]

# -*- coding: utf-8 -*-
"""加载应用配置和本机底盘品牌。"""

from pathlib import Path
from typing import Any, Dict, Mapping

import yaml

_APP_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "app_config.yaml"
_ROBOT_CONFIG_PATH = _APP_CONFIG_PATH.with_name("robot_config.yaml")
_cached: Dict[str, Any] = None


def get_app_config_path() -> Path:
    return _APP_CONFIG_PATH


def load_app_config(reload: bool = False) -> Dict[str, Any]:
    global _cached
    if _cached is not None and not reload:
        return _cached
    if not _APP_CONFIG_PATH.exists():
        raise FileNotFoundError(f"app_config not found: {_APP_CONFIG_PATH}")
    with open(_APP_CONFIG_PATH, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    _cached = data
    return data


def get_chassis_brand(config: Mapping[str, Any]) -> str:
    """获取 ROS 1 底盘品牌，兼容历史的后端配置键。"""
    if "chassis_brand" in config:
        brand = config["chassis_brand"]
        if isinstance(brand, str) and brand in ("jaten", "jibot"):
            return brand
        raise ValueError(f"chassis_brand 仅支持 jaten 和 jibot，当前值为 {brand!r}")

    backend = str(config.get("navigation_chassis_backend", "")).strip().lower()
    if backend == "jiateng":
        return "jaten"
    if backend in ("jaten", "jibot"):
        return backend
    raise ValueError(
        "请配置 chassis_brand 为 jaten 或 jibot，"
        f"当前 navigation_chassis_backend 为 {backend!r}"
    )


def get_hardware_factory_config() -> Dict[str, Any]:
    """供 HardwareFactory.create_hardware 使用的配置 dict。"""
    config = dict(load_app_config())
    if not config.get("robot_type"):
        raise ValueError("app_config.yaml missing robot_type")
    if _ROBOT_CONFIG_PATH.is_file():
        with _ROBOT_CONFIG_PATH.open(encoding="utf-8") as stream:
            robot_config = yaml.safe_load(stream)
        if robot_config is not None and not isinstance(robot_config, dict):
            raise ValueError("robot_config.yaml 必须包含 YAML 键值配置")
        if robot_config and "chassis_brand" in robot_config:
            config["chassis_brand"] = robot_config["chassis_brand"]
    if "chassis_brand" in config:
        get_chassis_brand(config)
    return config

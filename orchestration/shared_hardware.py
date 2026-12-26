# -*- coding: utf-8 -*-
"""共享 IHardware 单例，供编排节点与 Skill 注入。

注意：硬件导入链（openai/numpy/kuavo_humanoid_sdk）通过懒加载延迟到首次调用，
避免在模块导入阶段触发约 0.5s 的初始化开销。
"""

import threading

_shared_hardware = None
_lock = threading.Lock()
_config_override = None


def set_hardware_config(config: dict):
    """在首次 get_shared_hardware() 前设置配置覆盖（如 skip 选项）。

    必须在硬件初始化前调用。ROS 1 轮式底盘品牌以 config/ 下的配置为准。
    """
    global _config_override
    with _lock:
        if _shared_hardware is not None:
            raise RuntimeError("硬件已初始化，无法更改配置")
        _config_override = config


def get_shared_hardware():
    """获取共享 IHardware 实例（单例，线程安全）。"""
    global _shared_hardware
    with _lock:
        if _shared_hardware is None:
            from adapters.hardware.factory import HardwareFactory  # 懒加载
            from core.common.app_config import get_hardware_factory_config

            config = get_hardware_factory_config()
            if _config_override:
                # 测试入口可能传入完整的本机配置，允许同值，禁止场景切换品牌。
                configured = config.get("chassis_brand")
                config.update(_config_override)
                requested = config.get("chassis_brand")
                if config.get("robot_type") == "leju_wheeled" and requested != configured:
                    raise ValueError(
                        f"硬件配置中的 chassis_brand={requested!r} 与本机配置 "
                        f"{configured!r} 冲突。请移除硬件配置中的 chassis_brand，"
                        "在 config/robot_config.yaml 中设置底盘品牌。"
                    )

            candidate = HardwareFactory.create_hardware(config=config)
            if hasattr(candidate, "initialize"):
                result = candidate.initialize()
                if result is not None and not getattr(result, "success", True):
                    try:
                        if hasattr(candidate, "shutdown"):
                            candidate.shutdown()
                    finally:
                        raise RuntimeError(
                            getattr(result, "message", "硬件初始化失败")
                        )
            # 仅在初始化成功后发布单例，避免缓存半初始化对象。
            _shared_hardware = candidate
        return _shared_hardware


def reset_shared_hardware():
    """重置单例（测试或重新初始化）。"""
    global _shared_hardware
    with _lock:
        if _shared_hardware is not None and hasattr(_shared_hardware, "shutdown"):
            try:
                _shared_hardware.shutdown()
            except Exception:
                pass
        _shared_hardware = None

# kuavo_application_framework/drivers/leju/__init__.py
"""
驱动层：乐聚机器人原始 SDK 入口。
根据架构定义，此处不进行业务逻辑封装，仅提供底层通信能力。
"""

from typing import Any

__all__ = ["KuavoRobot", "KuavoRobotState", "SDK_AVAILABLE"]


def __getattr__(name: str) -> Any:
    """仅在访问 SDK 导出时加载厂商包，ROS 直连驱动无需相机依赖。"""
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

    try:
        from kuavo_humanoid_sdk import KuavoRobot, KuavoRobotState
        available = True
    except ImportError:
        # 保留未安装 SDK 时原有的占位类。
        available = False

        class KuavoRobot:
            def __init__(self, *args: Any, **kwargs: Any) -> None:
                pass

        class KuavoRobotState:
            def __init__(self, *args: Any, **kwargs: Any) -> None:
                pass

    globals().update(KuavoRobot=KuavoRobot, KuavoRobotState=KuavoRobotState, SDK_AVAILABLE=available)
    return globals()[name]

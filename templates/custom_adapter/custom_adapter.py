"""轮式Adapter方法示例，使用已有的 IHardware.get_torso_joint 契约。

新增能力时，先核对接口，再把所需导入和方法放入职责对应的 Mixin。
此方法已由 TorsoMixin 实现，正式硬件类无需再继承本示例。
"""

from core.common.math_utils import convert_angle
from core.domain.result import Result
from core.domain.torso import validate_torso_joint


class CustomAdapterMixin:
    """复制到现有职责域时，只取需要的方法。Manager由硬件生命周期负责初始化。"""

    def get_torso_joint(self) -> Result:
        """读取SDK缓存，依次返回膝、腿、腰俯仰、腰偏航角度（deg）。"""
        manager = getattr(self, "_low_level_sdk_manager", None)
        if manager is None:
            return Result.fail("LowLevelSDKManager未初始化")

        try:
            result = manager.get_torso_joint()
            if not result.success:
                return result
            # 确认长度和有限性后，在Adapter边界做一次单位转换。
            radians = validate_torso_joint(result.data)
            degrees = [convert_angle(angle, "rad", "deg") for angle in radians]
            return Result.ok("已读取躯干关节缓存，未检查时间戳", data=degrees)
        except Exception as exc:
            return Result.fail(f"get_torso_joint读取失败，{exc}")

"""手臂控制模式的公共整数契约。"""

ARM_CONTROL_MODE_NAMES = {0: "ArmFixed", 1: "AutoSwing", 2: "ExternalControl"}


def validate_arm_control_mode(control_mode: int) -> int:
    """校验手臂模式，拒绝布尔值和其他非整数。"""
    if type(control_mode) is not int or control_mode not in ARM_CONTROL_MODE_NAMES:
        raise ValueError("control_mode 必须为整数0、1或2")
    return control_mode

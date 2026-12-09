"""ROS1 MPC 控制模式的公共整数契约。"""

MPC_MODE_NAMES = {0: "NoControl", 1: "ArmOnly", 2: "BaseOnly", 3: "BaseArm"}


def validate_mpc_mode(value: object) -> int:
    """只接受严格整数，不接受bool/字符串/浮点数/错误枚举值。"""
    if type(value) is not int or value not in MPC_MODE_NAMES:
        raise ValueError(f"mode 必须为整数 {list(MPC_MODE_NAMES)}，不接受bool")
    return value

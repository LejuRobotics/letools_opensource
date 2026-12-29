#!/usr/bin/env python3
"""通过下位机ROS 1继电器服务手动测试气泵。

先启动ROS Master和继电器服务，在LeTools仓库根目录运行
    python3 tests/manual/legacy/adapters/test_relay_pump.py
"""

import sys
from pathlib import Path

# 支持从仓库根目录或其他工作目录直接运行脚本。
REPO_ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO_ROOT))

import rospy
from adapters.vacuum_485.relay_pump_client import RelayPumpClient


if __name__ == "__main__":
    rospy.init_node('relay_pump_upper_client', anonymous=True)

    try:
        pump = RelayPumpClient()
    except Exception as e:
        rospy.logfatal(f"客户端初始化失败: {e}")
        rospy.logfatal("请检查：下位机服务是否启动、ROS_MASTER_URI 及参数配置")
        exit(1)

    print("\n气泵控制客户端已启动，输入命令控制")
    while not rospy.is_shutdown():
        print("\n" + "=" * 36)
        print("  1 → 吹气")
        print("  2 → 吸气")
        print("  3 → 循环测试 (吸气→断电)")
        print("  4 → 断电全关")
        print("  q → 退出")
        print("=" * 36)

        try:
            cmd = input("请输入选项: ").strip()
        except (EOFError, KeyboardInterrupt):
            rospy.loginfo("用户中断输入，退出")
            break

        if cmd == "1":
            pump.blow()
        elif cmd == "2":
            pump.suck()
        elif cmd == "3":
            pump.cycle_test()
        elif cmd == "4":
            pump.power_off()
        elif cmd.lower() == "q":
            print("退出气泵控制程序")
            break
        else:
            print("无效选项，请输入 1-4 或 q")

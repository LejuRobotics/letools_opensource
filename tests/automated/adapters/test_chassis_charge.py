"""底盘回充离线测试。ROS 服务和话题都由进程内替身提供。"""

import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_srvs.srv import SetBool

from adapters.hardware.leju_wheeled.mixins.chassis_mixin import ChassisMixin
from adapters.hardware.leju_wheeled.services.ros_manager import chassis_ros_manager as module
from core.domain.result import Result
from skills.motion.charge_chassis import ChargeChassisParams, ChargeChassisSkill

pytestmark = pytest.mark.unit
CHARGE = "/move_base/charge"
CHECK = "/move_base/check_charge"
BATTERY = "/battery"
BMS = "/driver_base/bms"
ROBOT = "/jaten_behavior_manager/robot_state"


@pytest.fixture
def ros(monkeypatch):
    # CI 的最小 ROS 工作空间不含底盘专用消息。
    srv = SimpleNamespace(CheckCharge=object)
    msg = SimpleNamespace(Battery=SimpleNamespace(STATUS_CHARGING=1, STATUS_NOT_CHARGING=3), BMS=object)
    jaten = SimpleNamespace(RobotChassisState=object)
    monkeypatch.setitem(sys.modules, "leju_mobile_base_msgs.srv", srv)
    monkeypatch.setitem(sys.modules, "leju_mobile_base_msgs.msg", msg)
    monkeypatch.setitem(sys.modules, "jaten_msgs.msg", jaten)
    charge = Mock(return_value=SimpleNamespace(success=True, message="accepted"))
    check = Mock(return_value=SimpleNamespace(success=True, charging=False, status=0, message="ok"))
    services = {(CHARGE, SetBool): charge, (CHECK, srv.CheckCharge): check}
    monkeypatch.setattr(module.rospy.core, "is_initialized", lambda: True)
    monkeypatch.setattr(module.rospy, "wait_for_service", Mock())
    monkeypatch.setattr(module.rospy, "ServiceProxy", lambda name, cls: services[name, cls])
    monkeypatch.setattr(module.rospy, "Subscriber", Mock(side_effect=AssertionError("意外订阅")))
    return SimpleNamespace(charge=charge, check=check)


def manager(brand):
    instance = module.ChassisRosManager(brand)
    assert instance.initialize().success
    return instance


def battery_frame(seq, percentage, connection=None):
    return SimpleNamespace(header=SimpleNamespace(seq=seq, stamp=seq),
                           percentage=percentage, status=3, _connection_header=connection)


@pytest.mark.parametrize("brand", ["jaten", "jibot"])
def test_battery_subscribes_on_demand_and_filters_replays(ros, monkeypatch, brand):
    clock = Mock(return_value=10.0)
    monkeypatch.setattr(time, "monotonic", clock)
    subscriber = Mock()
    monkeypatch.setattr(module.rospy, "Subscriber", subscriber)
    chassis = manager(brand)
    adapter = ChassisMixin()
    adapter._chassis_ros_manager = chassis
    subscriber.assert_not_called()
    assert adapter.get_chassis_battery().error_code == "BATTERY_PENDING"
    topic, _, receive = subscriber.call_args.args
    assert topic == BATTERY
    connection = {"latching": "1"}
    receive(battery_frame(1, 100, connection))
    receive(battery_frame(1, 100, connection))
    assert adapter.get_chassis_battery().error_code == "BATTERY_PENDING"
    receive(battery_frame(2, 29.99, connection))
    assert adapter.get_chassis_battery().data == {"percentage": 29.99, "received_at": 10.0}
    clock.return_value = 12.0
    receive(battery_frame(2, 100, connection))
    receive(battery_frame(1, 100, connection))
    assert adapter.get_chassis_battery().data == {"percentage": 29.99, "received_at": 10.0}
    clock.return_value = 13.0
    assert adapter.get_chassis_battery().error_code == "BATTERY_PENDING"
    receive(battery_frame(3, 99.99, connection))
    assert adapter.get_chassis_battery().data["percentage"] == 99.99
    unknown = battery_frame(4, 0, connection)
    unknown.status = 0
    receive(unknown)
    assert adapter.get_chassis_battery().error_code == "BATTERY_PENDING"
    receive(battery_frame(5, 100, dict(connection)))
    assert adapter.get_chassis_battery().error_code == "BATTERY_PENDING"
    assert chassis.shutdown().success
    assert not adapter.get_chassis_battery().success
    subscriber.assert_called_once()
    subscriber.return_value.unregister.assert_called_once_with()
    ros.charge.assert_not_called()
    ros.check.assert_not_called()


@pytest.mark.parametrize("invalid", [None, False, "100", -1, 101, float("nan"), float("inf")])
def test_invalid_battery_does_not_reuse_last_percentage(ros, monkeypatch, invalid):
    subscriber = Mock()
    monkeypatch.setattr(module.rospy, "Subscriber", subscriber)
    chassis = manager("jaten")
    assert not chassis.get_chassis_battery().success
    receive = subscriber.call_args.args[2]
    receive(battery_frame(0, 100))
    assert chassis.get_chassis_battery().data["percentage"] == 100.0
    receive(battery_frame(1, invalid))
    assert chassis.get_chassis_battery().error_code == "BATTERY_INVALID"
    receive(battery_frame(2, 0))
    assert chassis.get_chassis_battery().data["percentage"] == 0.0
    assert chassis.shutdown().success


def test_battery_subscription_error_is_not_pending(ros):
    chassis = manager("jibot")
    module.rospy.Subscriber.side_effect = RuntimeError("offline")
    result = chassis.get_chassis_battery()
    assert not result.success and result.error_code != "BATTERY_PENDING"
    assert "offline" in result.message
    assert chassis.shutdown().success


def test_jibot_submits_once_and_polls_without_blocking(ros):
    chassis = manager("jibot")
    assert not chassis.charge_chassis().success
    assert chassis.prepare_chassis_charge().success
    ros.check.assert_called_once_with(False, 1.0)
    assert not chassis.prepare_chassis_charge().success
    ros.charge.assert_not_called()
    assert chassis.charge_chassis().success
    assert not chassis.charge_chassis().success
    assert chassis.check_chassis_charge().data["charging"] is False
    ros.check.return_value.charging = True
    assert chassis.check_chassis_charge().data["charging"] is True
    ros.check.assert_called_with(False, 1.0)
    assert chassis.close_chassis_charge().success
    ros.charge.assert_called_once_with(True)


@pytest.mark.parametrize("brand,wait", [("jibot", True), ("jaten", "false"), ("jaten", 1)])
def test_undock_preflight_rejects_unsupported_requests_before_ros_calls(ros, brand, wait):
    chassis = manager(brand)
    assert not chassis.prepare_chassis_charge(wait_for_undock=wait).success
    assert not chassis.charge_chassis().success
    module.rospy.wait_for_service.assert_not_called()
    module.rospy.Subscriber.assert_not_called()
    ros.check.assert_not_called()
    ros.charge.assert_not_called()


@pytest.mark.parametrize("charging", [True, None, "false"])
def test_jibot_rejects_active_or_invalid_feedback_before_submission(ros, charging):
    ros.check.return_value.charging = charging
    chassis = manager("jibot")
    assert not chassis.prepare_chassis_charge().success
    assert not chassis.charge_chassis().success
    ros.charge.assert_not_called()


def test_jibot_rejects_unavailable_feedback_and_refused_charge(ros):
    chassis = manager("jibot")
    ros.check.side_effect = module.rospy.ServiceException("unavailable")
    assert not chassis.prepare_chassis_charge().success
    ros.charge.assert_not_called()
    ros.check.side_effect = None
    assert chassis.prepare_chassis_charge().success
    ros.charge.return_value.success = False
    assert not chassis.charge_chassis().success
    assert chassis.close_chassis_charge().success
    ros.charge.assert_called_once_with(True)


@pytest.mark.parametrize("already_charging", [True, False])
def test_jibot_rechecks_charge_and_cancel_signal_before_write(ros, already_charging):
    chassis = manager("jibot")
    assert chassis.prepare_chassis_charge().success
    ros.check.return_value.charging = already_charging
    assert not chassis.charge_chassis(cancelled=lambda: not already_charging).success
    assert chassis.close_chassis_charge().success
    ros.charge.assert_not_called()


@pytest.fixture
def topics(ros, monkeypatch):
    callbacks = {}
    battery_callbacks = []
    subscriptions = {BATTERY: Mock(), ROBOT: Mock(), BMS: Mock()}

    def state(charging, moving, **fields):
        callbacks[ROBOT](SimpleNamespace(start_charge=charging, is_moving=moving, **fields))

    def bms(seq, code=0, connection=None):
        callbacks[BMS](SimpleNamespace(
            header=SimpleNamespace(seq=seq, stamp=seq), error_code=code, _connection_header=connection,
        ))

    def battery(seq, status, current=-2.0, percentage=80.0, connection=None):
        frame = SimpleNamespace(
            header=SimpleNamespace(seq=seq, stamp=seq), status=status,
            current=current, percentage=percentage, _connection_header=connection,
        )
        for receive in battery_callbacks:
            receive(frame)

    def subscribe(topic, cls, callback, **kwargs):
        assert topic not in callbacks, "回充和退桩必须复用原订阅"
        callbacks[topic] = callback
        if topic == BATTERY:
            battery_callbacks.append(callback)
        if len(callbacks) == 3:
            state(False, False)
            battery(1, 3)
            battery(2, 3)
            bms(1)
        return subscriptions[topic]

    monkeypatch.setattr(module, "_SERVICE_WAIT_TIMEOUT", 0.0)
    monkeypatch.setattr(module, "BMS_FEEDBACK_TIMEOUT", 0.0)
    monkeypatch.setattr(module.rospy, "Subscriber", subscribe)
    yield SimpleNamespace(state=state, battery=battery, bms=bms, subscriptions=subscriptions,
                          battery_callbacks=battery_callbacks)
    for subscription in subscriptions.values():
        subscription.unregister.assert_called_once_with()
    ros.check.assert_not_called()


def test_jaten_missing_feedback_cancels_subscriptions(monkeypatch, ros):
    subscription = Mock()
    monkeypatch.setattr(module, "_SERVICE_WAIT_TIMEOUT", 0.0)
    monkeypatch.setattr(module, "BMS_FEEDBACK_TIMEOUT", 0.0)
    monkeypatch.setattr(module.rospy, "Subscriber", Mock(return_value=subscription))
    chassis = manager("jaten")
    assert not chassis.prepare_chassis_charge().success
    assert subscription.unregister.call_count == 3
    ros.charge.assert_not_called()
    ros.check.assert_not_called()


@pytest.mark.parametrize("failure", ["missing", "fault", "subscribe"])
def test_bms_required_before_preflight_and_releases_other_subscriptions(ros, monkeypatch, failure):
    subscriptions = {}

    def subscribe(topic, cls, callback, **kwargs):
        if topic == BATTERY:
            for seq in (1, 2):
                frame = battery_frame(seq, 20)
                frame.current = -2.0
                callback(frame)
        elif topic == ROBOT:
            callback(SimpleNamespace(start_charge=False, is_moving=False))
        elif topic == BMS:
            if failure == "subscribe":
                raise RuntimeError("BMS offline")
            if failure == "fault":
                callback(SimpleNamespace(header=SimpleNamespace(seq=1, stamp=1), error_code=17))
        subscriptions[topic] = Mock()
        return subscriptions[topic]

    monkeypatch.setattr(module, "BMS_FEEDBACK_TIMEOUT", 0.0)
    monkeypatch.setattr(module.rospy, "Subscriber", subscribe)
    chassis = manager("jaten")
    result = chassis.prepare_chassis_charge(wait_for_undock=True)
    assert not result.success and "BMS" in result.message
    assert not chassis.charge_chassis().success
    ros.charge.assert_not_called()
    for subscription in subscriptions.values():
        subscription.unregister.assert_called_once_with()


@pytest.mark.parametrize("stage", ["handover", "docking", "charging", "undocking"])
def test_jaten_bms_error_latched_through_next_poll(ros, topics, stage):
    chassis = manager("jaten")
    assert chassis.prepare_chassis_charge(wait_for_undock=True).success
    if stage != "handover":
        assert chassis.charge_chassis().success
    if stage in ("charging", "undocking"):
        topics.state(True, False)
        topics.bms(2)
        topics.battery(3, 1, 2.0, 99.0)
        topics.battery(4, 1, 2.0, 100.0)
        assert chassis.check_chassis_charge().data["charging"]
    if stage == "undocking":
        topics.battery(5, 2, 0.0, 100.0)
    topics.bms(3, code=42)
    topics.bms(4)  # 即使下次轮询前故障已恢复，本轮也不允许成功。
    if stage == "handover":
        result = chassis.charge_chassis()
        ros.charge.assert_not_called()
    elif stage == "docking":
        result = chassis.check_chassis_charge()
    else:
        result = chassis.check_chassis_undock()
    assert not result.success and "error_code=42" in result.message
    assert chassis.close_chassis_charge().success


@pytest.mark.parametrize("resume_before_poll", [True, False])
def test_jaten_bms_outage_during_docking(ros, topics, monkeypatch, resume_before_poll):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    chassis = manager("jaten")
    assert chassis.prepare_chassis_charge(wait_for_undock=True).success
    assert chassis.charge_chassis().success
    topics.bms(2)
    clock.return_value = 109.9
    topics.bms(2)  # 重复帧不刷新 BMS 断流期限。
    assert chassis.check_chassis_charge().success
    clock.return_value = 110
    if resume_before_poll:
        topics.bms(3)
    result = chassis.check_chassis_charge()
    assert not result.success and "10 秒" in result.message and "/driver_base/bms" in result.message
    assert chassis.close_chassis_charge().success


def test_jaten_requires_new_battery_samples_and_stationary_charge_signal(ros, topics):
    chassis = manager("jaten")
    assert chassis.prepare_chassis_charge().success
    assert chassis.charge_chassis().success
    topics.state(True, False)
    topics.battery(3, 1, 2.0)
    topics.battery(3, 1, 2.0)  # 重播同一帧不能确认已充电。
    assert chassis.check_chassis_charge().data["charging"] is False
    topics.state(True, True)
    topics.battery(4, 1, 2.0)
    assert chassis.check_chassis_charge().data["charging"] is False
    topics.state(True, False)
    assert chassis.check_chassis_charge().data["charging"] is True
    assert not chassis.check_chassis_undock().success
    assert chassis.shutdown().success
    ros.charge.assert_called_once_with(True)


@pytest.mark.parametrize("immediate", [True, False])
def test_charge_skill_waits_for_jaten_motion_stop_and_discharge(ros, topics, monkeypatch, immediate):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hw = ChassisMixin()
    hw._chassis_ros_manager = manager("jaten")
    hw.get_chassis_control_mode = Mock(return_value=Result.ok(data={"mode": 0}))
    hw.set_chassis_control_mode = Mock()
    query = Mock()
    subscribe_charge = module.rospy.Subscriber

    def subscribe_query(topic, cls, callback, **kwargs):
        # 首个订阅是按需创建的电量查询。后续回充和退桩只允许共用一组订阅。
        assert topic == BATTERY
        topics.battery_callbacks.append(callback)
        monkeypatch.setattr(module.rospy, "Subscriber", subscribe_charge)
        if immediate:
            topics.battery(0, 3, percentage=29.99)
        return query

    monkeypatch.setattr(module.rospy, "Subscriber", subscribe_query)
    skill = ChargeChassisSkill(hw)
    assert skill.initialize(ChargeChassisParams()).success
    if not immediate:
        assert skill.execute().success and not skill.is_finished()
        module.rospy.wait_for_service.assert_not_called()
        hw.get_chassis_control_mode.assert_not_called()
        ros.charge.assert_not_called()
        clock.return_value = 100.5
        topics.battery(0, 3, percentage=29.99)
    assert skill.execute().data == {"chassis_status": "DOCKING"}
    ros.charge.assert_called_once_with(True)
    assert len(topics.battery_callbacks) == 2

    clock.return_value = 101
    topics.bms(2)
    topics.state(True, False)
    topics.battery(3, 1, 2.0, 99.0)
    topics.battery(4, 1, 2.0, 99.0)
    clock.return_value = 101.5
    assert skill.execute().data == {"chassis_status": "CHARGING"} and not skill.is_finished()

    clock.return_value = 102
    topics.battery(5, 2, 0.0, 100.0)
    topics.state(False, True)
    topics.state(False, True)
    assert skill.execute().data == {"chassis_status": "UNDOCKING"} and not skill.is_finished()
    clock.return_value = 103
    topics.bms(3)
    topics.state(False, False)
    topics.state(False, False)
    topics.battery(6, 3, -2.0, 99.0)
    assert skill.execute().data == {"chassis_status": "UNDOCKING"} and not skill.is_finished()

    clock.return_value = 104
    topics.bms(4)
    topics.state(False, False)
    topics.battery(7, 3, -2.0, 99.0)
    result = skill.execute()
    assert skill.is_finished() and result.success and result.data == {"chassis_status": "UNDOCKED"}
    ros.charge.assert_called_once_with(True)
    hw.set_chassis_control_mode.assert_not_called()
    for subscription in topics.subscriptions.values():
        subscription.unregister.assert_called_once_with()
    query.unregister.assert_not_called()
    assert hw.get_chassis_battery().data["percentage"] == 99.0
    assert hw._chassis_ros_manager.shutdown().success
    query.unregister.assert_called_once_with()


@pytest.mark.parametrize("bms_fault", [True, False])
def test_charge_and_exit_between_polls_never_reclaim_control(ros, topics, monkeypatch, bms_fault):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hw = ChassisMixin()
    hw._chassis_ros_manager = manager("jaten")
    hw.get_chassis_control_mode = Mock(return_value=Result.ok(data={"mode": 0}))
    hw.set_chassis_control_mode = Mock()
    hw.get_chassis_battery = Mock(return_value=Result.ok(data={"percentage": 20, "received_at": 100.0}))
    skill = ChargeChassisSkill(hw)
    assert skill.initialize(ChargeChassisParams()).success
    assert skill.execute().data == {"chassis_status": "DOCKING"}
    clock.return_value += 0.1
    topics.bms(2)
    topics.state(True, False)
    topics.battery(3, 1, 1.0, 99.0)
    topics.battery(4, 1, 1.0, 100.0)
    topics.battery(5, 2, 0.0, 99.0)
    if bms_fault:
        topics.bms(3, code=17)
    clock.return_value += 0.2
    result = skill.execute()
    assert skill.charging_confirmed
    if bms_fault:
        assert not result.success and "error_code=17" in result.message
        assert result.data == {"chassis_status": "FAILED"}
    else:
        assert result.success and result.data == {"chassis_status": "UNDOCKING"}
        assert skill.cancel().success
    hw.set_chassis_control_mode.assert_not_called()
    ros.charge.assert_called_once_with(True)


@pytest.mark.parametrize("robot_last", [True, False])
def test_jaten_charge_and_undock_share_feedback_until_cleanup(ros, topics, monkeypatch, robot_last):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hw = ChassisMixin()
    hw._chassis_ros_manager = manager("jaten")
    assert hw.prepare_chassis_charge(wait_for_undock=True).success
    assert not hw.start_chassis_undock_monitor().success
    assert not hw.check_chassis_undock().success
    assert hw.charge_chassis().success
    assert hw.check_chassis_undock().error_code == "UNDOCK_PENDING"

    if not robot_last:
        topics.state(True, False)
    clock.return_value = 100.5
    topics.bms(2)
    topics.battery(3, 1, 2.0, 100.0)
    topics.battery(4, 1, 2.0, 100.0)
    if robot_last:
        assert not hw.check_chassis_charge().data["charging"]
        clock.return_value = 101.0
        topics.state(True, False)
    assert hw.check_chassis_charge().data == {"charging": True}
    assert hw.close_chassis_undock_monitor().success  # 独立监测的清理不能关闭回充订阅。
    assert hw.check_chassis_undock().data == {
        "percentage": 100.0, "received_at": 100.5 if robot_last else 100.0,
        "full_at": 101.0 if robot_last else 100.5, "undock_started_at": None, "undocked": False,
    }
    for subscription in topics.subscriptions.values():
        subscription.unregister.assert_not_called()

    # 不再收到充电帧，直接观察到退桩，电量从 100% 回落到 99%。
    clock.return_value = 101.5
    topics.state(False, True)
    topics.state(False, True)
    topics.battery(5, 3, -2.0, 99.0)
    clock.return_value = 102.0
    topics.bms(3)
    topics.state(False, False)
    topics.state(False, False)
    topics.battery(6, 3, -2.0, 99.0)
    assert not hw.check_chassis_undock().data["undocked"]
    topics.battery(7, 3, -2.0, 99.0)
    assert hw.check_chassis_undock().data == {
        "percentage": 99.0, "received_at": 102.0, "full_at": 101.0 if robot_last else 100.5,
        "undock_started_at": 101.5, "undocked": True,
    }
    assert hw.close_chassis_charge().success
    assert not hw.check_chassis_undock().success
    assert hw._chassis_ros_manager.shutdown().success
    ros.charge.assert_called_once_with(True)


def test_jaten_undock_ignores_feedback_before_acceptance_and_stale_data(ros, topics, monkeypatch):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    chassis = manager("jaten")
    assert chassis.prepare_chassis_charge(wait_for_undock=True).success

    def before_acceptance(_):
        topics.state(True, False)
        topics.battery(3, 1, 2.0, 100.0)
        topics.battery(4, 1, 2.0, 100.0)
        topics.battery(5, 2, 0.0, 99.0)
        return SimpleNamespace(success=True)

    ros.charge.side_effect = before_acceptance
    assert chassis.charge_chassis().success
    topics.bms(2)
    topics.battery(5, 1, 2.0, 100.0)  # 重播受理前的帧序号。
    topics.battery(6, 1, 2.0, 90.0)
    assert not chassis.check_chassis_charge().data["charging"]
    topics.battery(7, 1, 2.0, 90.0)
    assert not chassis.check_chassis_charge().data["charging"]
    assert chassis.check_chassis_undock().error_code == "UNDOCK_PENDING"
    topics.state(True, False)
    assert chassis.check_chassis_charge().data["charging"]
    topics.state(False, True)
    topics.state(False, True)
    topics.state(False, False)
    topics.state(False, False)
    topics.battery(8, 3, -2.0, 90.0)
    topics.battery(9, 3, -2.0, 90.0)
    result = chassis.check_chassis_undock()
    assert not result.data["undocked"] and result.data["undock_started_at"] is None
    clock.return_value += 3.0
    assert chassis.check_chassis_undock().error_code == "UNDOCK_PENDING"
    assert chassis.close_chassis_charge().success


def test_charge_cleanup_keeps_battery_monitor_for_full_charge(ros, topics, monkeypatch):
    chassis = manager("jaten")
    subscribe = module.rospy.Subscriber
    battery = Mock()
    monkeypatch.setattr(module.rospy, "Subscriber", battery)
    assert chassis.get_chassis_battery().error_code == "BATTERY_PENDING"
    receive = battery.call_args.args[2]
    receive(battery_frame(1, 20.0))
    monkeypatch.setattr(module.rospy, "Subscriber", subscribe)
    assert chassis.prepare_chassis_charge().success
    assert chassis.charge_chassis().success
    topics.state(True, False)
    topics.battery(3, 1, 2.0)
    topics.battery(4, 1, 2.0)
    assert chassis.check_chassis_charge().data["charging"] is True
    assert chassis.close_chassis_charge().success
    battery.return_value.unregister.assert_not_called()
    receive(battery_frame(2, 100.0))
    assert chassis.get_chassis_battery().data["percentage"] == 100.0
    assert chassis.shutdown().success
    battery.return_value.unregister.assert_called_once_with()
    ros.charge.assert_called_once_with(True)


@pytest.mark.parametrize("moving,current", [(True, -2.0), (False, 0.0), (False, float("nan"))])
def test_jaten_rechecks_idle_after_handover(ros, topics, moving, current):
    chassis = manager("jaten")
    assert chassis.prepare_chassis_charge().success
    topics.state(False, moving)
    topics.battery(3, 3, current)
    topics.battery(4, 3, current)
    assert not chassis.charge_chassis().success
    assert chassis.close_chassis_charge().success
    ros.charge.assert_not_called()


@pytest.fixture
def monitor(ros, topics, monkeypatch):
    clock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    hw = ChassisMixin()
    hw._chassis_ros_manager = manager("jaten")
    assert hw.start_chassis_undock_monitor().success
    assert not hw.start_chassis_undock_monitor().success
    assert not hw.prepare_chassis_charge().success
    assert not hw.prepare_chassis_charge(wait_for_undock=True).success
    assert hw.close_chassis_charge().success
    assert hw.check_chassis_undock().error_code == "UNDOCK_PENDING"
    topics.state(True, False)
    topics.battery(3, 1, 2.0)
    assert hw.check_chassis_undock().error_code == "UNDOCK_PENDING"
    topics.battery(4, 1, 2.0)
    assert hw.check_chassis_undock().data["undock_started_at"] is None
    yield SimpleNamespace(hw=hw, read=hw.check_chassis_undock, clock=clock)
    assert hw._chassis_ros_manager.shutdown().success
    ros.charge.assert_not_called()
    module.rospy.wait_for_service.assert_not_called()


def test_jaten_full_exit_motion_and_stationary_discharge(monitor, topics):
    topics.battery(5, 1, 1.0, 100.0)
    assert monitor.read().data["full_at"] == 100.0
    topics.state(False, False)
    topics.battery(6, 3, -2.0, 99.0)
    topics.battery(7, 3, -2.0, 99.0)
    assert monitor.read().data["undock_started_at"] is None
    assert not monitor.read().data["undocked"]  # 原地停充
    monitor.clock.return_value += 1
    topics.bms(2)
    topics.state(False, True)
    topics.state(False, True)
    topics.battery(8, 2, -2.0, 96.0)
    topics.battery(9, 2, -2.0, 96.0)
    assert not monitor.read().data["undocked"]
    topics.state(False, False)
    topics.state(False, False)
    topics.battery(10, 3, -2.0, 95.9)
    topics.battery(10, 3, -2.0, 95.9)
    assert not monitor.read().data["undocked"]  # 重复帧、重复查询都不累计
    assert not monitor.read().data["undocked"]
    topics.battery(11, 3, -2.0, 95.9)
    assert monitor.read().data == {
        "full_at": 100.0, "undock_started_at": 101.0, "received_at": 101.0,
        "percentage": 95.9, "undocked": True,
    }
    assert monitor.hw.close_chassis_undock_monitor().success
    assert not monitor.read().success


def test_deprecated_battery_status_cannot_confirm_full_or_undock(monitor, topics):
    topics.battery(5, 4, -2.0, 96.0)
    result = monitor.read()
    assert not result.success and "电池状态" in result.message


def test_unknown_battery_does_not_supply_full_reading(monitor, topics):
    topics.battery(5, 0, 0.0, 100.0)
    assert monitor.read().error_code == "UNDOCK_PENDING"
    topics.battery(6, 1, 2.0, 99.9)
    assert monitor.read().data["full_at"] is None


@pytest.mark.parametrize("resume", [True, False])
def test_other_topics_cannot_mask_bms_outage_or_release_chassis(monitor, topics, resume):
    topics.battery(5, 1, 2.0, 100.0)
    for seq in range(6, 15):
        monitor.clock.return_value += 1
        topics.state(True, False)
        topics.battery(seq, 1, 2.0, 100.0)
    topics.battery(15, 2, 0.0, 100.0)
    topics.state(False, True)
    topics.state(False, True)
    topics.state(False, False)
    topics.state(False, False)
    topics.battery(16, 3, -2.0, 99.0)
    topics.battery(17, 3, -2.0, 99.0)
    assert monitor.read().error_code == "UNDOCK_PENDING"
    if resume:
        topics.bms(2)
        assert monitor.read().data["undocked"] is True
    else:
        monitor.clock.return_value += 1
        result = monitor.read()
        assert not result.success and "10 秒" in result.message and "/driver_base/bms" in result.message


def test_jaten_recorded_pause_restart_then_exit_without_status_two(monitor, topics):
    topics.battery(5, 1, 14.3, 100.0)
    assert monitor.read().data["undock_started_at"] is None
    topics.state(False, False)
    topics.battery(6, 3, 0.0, 100.0)
    topics.battery(7, 3, 0.0, 100.0)
    assert not monitor.read().data["undocked"]
    topics.state(True, False)
    topics.battery(8, 1, 18.8, 100.0)
    topics.battery(9, 1, 24.3, 99.0)
    assert not monitor.read().data["undocked"]
    topics.state(False, True)
    topics.state(False, True)
    topics.battery(10, 3, -5.2, 99.0)
    topics.battery(11, 3, -5.2, 99.0)
    assert not monitor.read().data["undocked"]
    topics.state(False, False)
    topics.state(False, False)
    topics.battery(12, 3, -5.2, 99.0)
    topics.battery(13, 3, -5.2, 99.0)
    assert monitor.read().data["undocked"]


@pytest.mark.parametrize("reason", [
    "single_motion", "single_stop", "no_full", "exiting", "charging", "zero_current",
    "stale", "reconnected", "no_robot_updates",
])
def test_incomplete_or_contradictory_feedback_never_confirms_undock(monitor, topics, reason):
    topics.battery(5, 2, 0.0, 95.0 if reason == "no_full" else 100.0)
    assert monitor.read().data["undock_started_at"] == 100.0
    topics.state(False, True)
    if reason != "single_motion":
        topics.state(False, True)
    topics.state(False, False)
    if reason != "single_stop":
        topics.state(False, False)
    if reason == "charging":
        topics.state(True, False)
    if reason in ("stale", "no_robot_updates"):
        monitor.clock.return_value += 3
        topics.bms(2)
        if reason == "stale":
            topics.state(False, False)
            topics.state(False, False)
    status = 2 if reason == "exiting" else 3
    current = 0.0 if reason == "zero_current" else -2.0
    connection = {"latching": "0"} if reason == "reconnected" else None
    for seq in (6, 7, 8):
        topics.battery(seq, status, current, 95.0, connection)
    result = monitor.read()
    assert result.error_code == "UNDOCK_PENDING" or (result.success and not result.data["undocked"])


@pytest.mark.parametrize("flag", ["manual_mode", "driver_error", "estop", "soft_estop", "bumper"])
def test_jaten_abnormal_robot_feedback_aborts_monitor(monitor, topics, flag):
    topics.state(False, False, **{flag: True})
    topics.state(False, False)
    result = monitor.read()
    assert not result.success and flag in result.message


def test_jibot_has_no_joint_undock_feedback(ros):
    chassis = manager("jibot")
    assert not chassis.start_chassis_undock_monitor().success
    assert not chassis.check_chassis_undock().success
    module.rospy.Subscriber.assert_not_called()
    ros.charge.assert_not_called()

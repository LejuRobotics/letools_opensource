"""Offline contracts for DHPG commands and feedback."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from core.domain.dhpg import DhpgClawState, DhpgGripState, DhpgState
from core.domain.result import Result
from core.interfaces.i_hardware import IHardware
from skills.legacy.manipulation.get_dhpg_state import GetDhpgStateParams, GetDhpgStateSkill
from skills.legacy.manipulation.set_dhpg_pos import SetDhpgPosParams, SetDhpgPosSkill


# Load the manager without importing the wheel hardware package and ROS.
_manager_path = (
    Path(__file__).resolve().parents[1]
    / "adapters/hardware/leju_wheeled/services/ros_manager/dhpg_ros_manager.py"
)
_spec = importlib.util.spec_from_file_location("offline_dhpg_ros_manager", _manager_path)
_manager_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_manager_module)
DhpgRosManager = _manager_module.DhpgRosManager


class FakeCommand:
    def __init__(self):
        self.header = SimpleNamespace(stamp=None)
        self.data = SimpleNamespace(name=[], position=[], velocity=[], effort=[])


class FakeState:
    def __init__(self):
        self.header = SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 23.0))
        self.feedback_sequence = 7
        self.state = [4, 3]
        self.data = SimpleNamespace(name=["right_claw", "left_claw"], position=[29.0, 17.5])


class FakeRos:
    def __init__(self, connections=1):
        self.now = 0.0
        self.core = SimpleNamespace(is_initialized=lambda: True)
        self.Time = SimpleNamespace(now=lambda: self.now)
        self.is_shutdown = lambda: False
        self.publisher = Mock()
        self.publisher.get_num_connections.return_value = connections
        self.Publisher = Mock(return_value=self.publisher)
        self.subscriber = Mock()
        self.Subscriber = Mock(return_value=self.subscriber)

    def sleep(self, seconds):
        self.now += seconds

    def manager(self):
        return DhpgRosManager(
            ros=self, command_type=FakeCommand, state_type=FakeState,
            clock=lambda: self.now, sleep=self.sleep,
        )


@pytest.fixture
def dhpg_state():
    return DhpgState(
        left=DhpgClawState(position_pct=17.5, state=DhpgGripState.GRABBED),
        right=DhpgClawState(position_pct=29.0, state=DhpgGripState.DROPPED),
        feedback_sequence=7,
        stamp=23.0,
        received_at=1.0,
    )


@pytest.mark.parametrize("speed,current,velocity,effort", [
    (None, None, [], []),
    (60, None, [60.0, 60.0], []),
    (None, 2.0, [], [2.0, 2.0]),
    (60, 2.0, [60.0, 60.0], [2.0, 2.0]),
])
def test_set_dhpg_pos_skill_publishes_distinct_targets_once(speed, current, velocity, effort):
    ros = FakeRos()
    manager = ros.manager()
    assert manager.initialize().success
    ros.publisher.publish.assert_not_called()

    hardware = Mock(spec=IHardware)
    hardware.set_dhpg_pos.side_effect = manager.set_positions
    skill = SetDhpgPosSkill(hardware)
    assert skill.name == "set_dhpg_pos"
    assert skill.initialize(SetDhpgPosParams(
        left_position_pct=17.5, right_position_pct=29.0, speed=speed, current=current,
    )).success
    assert not skill.is_finished()
    hardware.set_dhpg_pos.assert_not_called()
    result = skill.execute()
    assert result.success and skill.is_finished()
    assert skill.execute() is result
    hardware.set_dhpg_pos.assert_called_once()

    ros.publisher.publish.assert_called_once()
    assert ros.Publisher.call_args.args == ("/dh_claw_command", FakeCommand)
    command, = ros.publisher.publish.call_args.args
    assert command.data.name == ["left_claw", "right_claw"]
    assert command.data.position == [17.5, 29.0]
    assert command.data.velocity == velocity
    assert command.data.effort == effort


@pytest.mark.parametrize("field,value", [
    ("left_position_pct", None), ("right_position_pct", 101),
    ("speed", True), ("speed", 0), ("current", -0.1), ("current", 20),
])
def test_set_dhpg_pos_rejects_invalid_parameters_without_sending(field, value):
    hardware = Mock(spec=IHardware)
    parameters = {"left_position_pct": 17.5, "right_position_pct": 29.0, field: value}
    skill = SetDhpgPosSkill(hardware)
    assert not skill.initialize(SetDhpgPosParams(**parameters)).success
    assert not skill.execute().success
    hardware.set_dhpg_pos.assert_not_called()


@pytest.mark.parametrize("dry_run", [True, False])
def test_set_dhpg_pos_node_reads_nested_targets_and_sends_once(monkeypatch, dry_run):
    from py_trees.blackboard import Client
    from py_trees.common import Access, Status
    from orchestration.nodes.legacy.manipulation import set_dhpg_pos

    board = Client(name="test_dhpg_node")
    key = "test_dhpg_node_positions"
    board.register_key(key, access=Access.WRITE)
    board.set(key, {"left": 17.5, "right": 29.0})
    hardware = Mock(spec=IHardware)
    hardware.set_dhpg_pos.return_value = Result.ok("published")
    get_hardware = Mock(return_value=hardware)
    monkeypatch.setattr(set_dhpg_pos, "get_shared_hardware", get_hardware)
    monkeypatch.setenv("STUDIO_DRY_RUN", "1" if dry_run else "0")
    node = set_dhpg_pos.SetDhpgPos("SetDhpgPos", "test", None, {
        "left_position_pct__board_key": f"{key}.left",
        "right_position_pct__board_key": f"{key}.right",
    })

    node.initialise()
    assert node.update() is Status.SUCCESS
    assert node.update() is Status.SUCCESS
    if dry_run:
        get_hardware.assert_not_called()
        hardware.set_dhpg_pos.assert_not_called()
    else:
        get_hardware.assert_called_once_with()
        hardware.set_dhpg_pos.assert_called_once_with(17.5, 29.0, speed=None, current=None)


def test_set_dhpg_pos_node_reports_publish_failure(monkeypatch):
    from py_trees.common import Status
    from orchestration.nodes.legacy.manipulation import set_dhpg_pos

    hardware = Mock(spec=IHardware)
    hardware.set_dhpg_pos.return_value = Result.fail("no subscriber")
    monkeypatch.setattr(set_dhpg_pos, "get_shared_hardware", lambda: hardware)
    monkeypatch.setenv("STUDIO_DRY_RUN", "0")
    node = set_dhpg_pos.SetDhpgPos("SetDhpgPos", "test", None, {
        "left_position_pct": 17.5,
        "right_position_pct": 29.0,
    })

    node.initialise()
    assert node.update() is Status.FAILURE
    assert node.update() is Status.FAILURE
    assert node.feedback_message == "no subscriber"
    hardware.set_dhpg_pos.assert_called_once()


def test_manager_waits_for_subscriber_during_startup_only():
    ros = FakeRos()
    ros.publisher.get_num_connections.side_effect = [0, 0, 1, 1]
    manager = ros.manager()
    assert manager.set_positions(17.5, 29.0).error_code == "DHPG_UNAVAILABLE"
    ros.Publisher.assert_not_called()

    assert manager.initialize().success
    assert ros.now > 0
    ros.publisher.publish.assert_not_called()

    ready_at = ros.now
    assert manager.set_positions(17.5, 29.0).success
    assert ros.now == ready_at
    ros.Publisher.assert_called_once()
    ros.publisher.publish.assert_called_once()


def test_startup_timeout_keeps_publisher_and_late_connection_only_sends_new_target():
    ros = FakeRos(connections=0)
    manager = ros.manager()
    assert manager.initialize().error_code == "DHPG_NO_SUBSCRIBER"
    expired_at = ros.now
    assert manager.set_positions(17.5, 29.0).error_code == "DHPG_NO_SUBSCRIBER"
    assert ros.now == expired_at

    ros.publisher.get_num_connections.return_value = 1
    ros.publisher.publish.assert_not_called()
    assert manager.set_positions(30, 40).success
    ros.Publisher.assert_called_once()
    ros.publisher.publish.assert_called_once()
    command, = ros.publisher.publish.call_args.args
    assert command.data.position == [30, 40]


def test_manager_returns_publish_failure_and_releases_publisher_once():
    ros = FakeRos()
    manager = ros.manager()
    assert manager.initialize().success
    ros.publisher.publish.side_effect = RuntimeError("transport failed")
    result = manager.set_positions(30, 40)
    assert result.error_code == "DHPG_PUBLISH_FAILED"
    ros.publisher.publish.assert_called_once()

    assert manager.shutdown().success
    assert manager.shutdown().success
    ros.publisher.unregister.assert_called_once()
    assert manager.set_positions(30, 40).error_code == "DHPG_UNAVAILABLE"
    ros.publisher.publish.assert_called_once()


def test_manager_subscribes_once_and_caches_latest_valid_dual_state(dhpg_state):
    ros = FakeRos()
    manager = ros.manager()
    assert manager.get_state() is None
    assert manager.initialize().success
    assert manager.initialize().success
    ros.Subscriber.assert_called_once()
    topic, msg_type, callback = ros.Subscriber.call_args.args
    assert (topic, msg_type) == ("/dh_claw_state", FakeState)
    ros.now = 1.0
    callback(FakeState())
    assert manager.get_state() == dhpg_state

    msg = FakeState()
    msg.state.pop()
    callback(msg)
    assert manager.get_state() == dhpg_state

    msg = FakeState()
    del msg.feedback_sequence
    ros.now = 2.0
    callback(msg)
    assert manager.get_state().feedback_sequence is None
    assert manager.get_state().received_at == 2.0
    ros.publisher.publish.assert_not_called()

    assert manager.shutdown().success
    assert manager.shutdown().success
    ros.subscriber.unregister.assert_called_once_with()
    callback(FakeState())
    assert manager.get_state() is None


def test_feedback_subscription_failure_keeps_set_path_usable():
    ros = FakeRos()
    ros.Subscriber.side_effect = RuntimeError("feedback unavailable")
    manager = ros.manager()

    assert manager.initialize().success
    assert manager.get_state() is None
    assert manager.set_positions(17.5, 29.0).success
    ros.publisher.publish.assert_called_once()


def test_get_dhpg_state_skill_reads_once(dhpg_state):
    hardware = Mock(spec=IHardware)
    hardware.get_dhpg_state.return_value = dhpg_state
    skill = GetDhpgStateSkill(hardware)

    assert skill.initialize(GetDhpgStateParams()).success
    result = skill.execute()
    assert result.success
    assert result.data is dhpg_state
    assert skill.execute() is result
    hardware.get_dhpg_state.assert_called_once_with()
    hardware.set_dhpg_pos.assert_not_called()


def test_get_dhpg_state_node_writes_and_clears_blackboard(monkeypatch, dhpg_state):
    from py_trees.common import Status
    from orchestration.nodes.legacy.manipulation import get_dhpg_state

    hardware = Mock(spec=IHardware)
    hardware.get_dhpg_state.side_effect = [dhpg_state, None]
    get_hardware = Mock(return_value=hardware)
    monkeypatch.setattr(get_dhpg_state, "get_shared_hardware", get_hardware)
    monkeypatch.delenv("STUDIO_DRY_RUN", raising=False)
    key = "test_dhpg_feedback"
    node = get_dhpg_state.GetDhpgState("GetDhpgState", "test", None, {"output_key": key})

    node.initialise()
    assert node.update() is Status.SUCCESS
    assert node.global_blackboard.get(key) == {
        "left": {"position_pct": 17.5, "state": 3},
        "right": {"position_pct": 29.0, "state": 4},
        "feedback_sequence": 7,
        "stamp": 23.0,
        "received_at": 1.0,
    }
    node.initialise()
    assert node.update() is Status.FAILURE
    assert node.global_blackboard.get(key) is None

    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    node.initialise()
    assert node.update() is Status.SUCCESS
    assert node.global_blackboard.get(key) is None
    assert hardware.get_dhpg_state.call_count == 2
    assert get_hardware.call_count == 2


def test_set_dhpg_pos_optional_hardware_interface():
    assert "set_dhpg_pos" not in IHardware.__abstractmethods__
    assert IHardware.set_dhpg_pos(None, 0, 0).error_code == "DHPG_UNAVAILABLE"
    assert "get_dhpg_state" not in IHardware.__abstractmethods__
    assert IHardware.get_dhpg_state(None) is None


@pytest.fixture
def end_effector_runtime(tmp_path, monkeypatch):
    from adapters.hardware.leju_wheeled import hardware
    from adapters.hardware.leju_wheeled.mixins import lifecycle_mixin
    from adapters.hardware.leju_wheeled.services.ros_manager import dhpg_ros_manager

    config_path = tmp_path / "end_effector_config.yaml"
    leju_driver = Mock()
    manager = Mock()
    manager.initialize.return_value = Result.ok()
    manager.set_positions.return_value = Result.ok()
    manager.shutdown.return_value = Result.ok()
    manager_factory = Mock(return_value=manager)
    monkeypatch.setattr(hardware, "_END_EFFECTOR_CONFIG_PATH", config_path)
    monkeypatch.setattr(hardware, "LejuEndEffector", leju_driver)
    monkeypatch.setattr(dhpg_ros_manager, "DhpgRosManager", manager_factory)
    monkeypatch.setattr(lifecycle_mixin.rospy.core, "is_initialized", lambda: True)
    ros_io = ("init_node", "wait_for_service", "ServiceProxy", "Publisher", "Subscriber", "Timer")
    for name in ros_io:
        monkeypatch.setattr(lifecycle_mixin.rospy, name, Mock(side_effect=AssertionError(name)))
    monkeypatch.setattr(lifecycle_mixin.os, "makedirs", Mock())

    def create(**overrides):
        config = {
            "skip_camera": True,
            "skip_force_publishers": True,
            "skip_state_manager": True,
            "skip_ros_managers": True,
            "skip_sdk_managers": True,
        }
        config.update(overrides)
        return hardware.LejuWheeledArmHardware(config)

    yield SimpleNamespace(
        path=config_path, create=create, leju_driver=leju_driver,
        manager=manager, manager_factory=manager_factory,
    )
    for name in ros_io:
        getattr(lifecycle_mixin.rospy, name).assert_not_called()


@pytest.mark.parametrize("require_end_effector", [False, True])
def test_none_skips_end_effector_and_rejects_dhpg_calls(end_effector_runtime, require_end_effector):
    runtime = end_effector_runtime
    runtime.path.write_text("end_effector:\n  type: none\n")
    hardware = runtime.create(require_end_effector=require_end_effector)
    assert hardware.initialize().success is not require_end_effector
    assert hardware.set_dhpg_pos(0, 0).error_code == "DHPG_UNAVAILABLE"
    assert hardware.get_dhpg_state() is None
    assert not hardware.control_end_effector(None, None).success
    assert hardware.shutdown().success
    runtime.leju_driver.assert_not_called()
    runtime.manager_factory.assert_not_called()


@pytest.mark.parametrize("overrides,expected", [
    (None, "leju_claw"),
    ({"type": "sg100"}, "sg100"),
    ({"type": "sg100", "end_effector": {"type": "qiangnao"}}, "qiangnao"),
])
def test_explicit_end_effector_types_and_legacy_fallback(end_effector_runtime, overrides, expected):
    runtime = end_effector_runtime
    if overrides is not None:
        runtime.path.write_text("end_effector:\n  type: none\n")
    hardware = runtime.create(**(overrides or {}))
    assert hardware._end_effector_type.value == expected
    runtime.leju_driver.assert_called_once()
    runtime.manager_factory.assert_not_called()


def test_dhpg_initializes_manager_at_hardware_startup(end_effector_runtime, dhpg_state):
    runtime = end_effector_runtime
    runtime.path.write_text("end_effector:\n  type: dhpg\n")
    hardware = runtime.create()
    runtime.manager_factory.assert_not_called()

    assert hardware.initialize().success
    runtime.manager_factory.assert_called_once()
    runtime.manager.initialize.assert_called_once_with()
    runtime.manager.set_positions.assert_not_called()
    assert hardware.set_dhpg_pos(17.5, 29.0).success
    runtime.manager.set_positions.assert_called_once_with(17.5, 29.0, speed=None, current=None)
    runtime.manager.get_state.return_value = dhpg_state
    assert hardware.get_dhpg_state() is dhpg_state
    assert hardware.shutdown().success
    runtime.manager.shutdown.assert_called_once_with()
    assert hardware.get_dhpg_state() is None
    runtime.leju_driver.assert_not_called()


@pytest.mark.parametrize("require_end_effector", [False, True])
def test_dhpg_startup_respects_required_end_effector(end_effector_runtime, require_end_effector):
    runtime = end_effector_runtime
    runtime.path.write_text("end_effector:\n  type: dhpg\n")
    runtime.manager.initialize.return_value = Result.fail("no subscriber", error_code="DHPG_NO_SUBSCRIBER")
    hardware = runtime.create(require_end_effector=require_end_effector)
    assert hardware.initialize().success is not require_end_effector
    assert hardware.shutdown().success
    runtime.manager.initialize.assert_called_once_with()
    runtime.manager.shutdown.assert_called_once_with()
    runtime.manager.set_positions.assert_not_called()

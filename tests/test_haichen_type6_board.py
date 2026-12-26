"""Native type6 regression with a temporary board and real JSON control flow.

Motion and perception leaves only record execution. Native preparation, ForEach,
RunIfBlackboard, single-step gates and initial-servo decisions stay executable.
The test-only board is never deployed and does not require a type6 board in the repo.
"""
from importlib.util import find_spec, module_from_spec
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import py_trees
import pytest

from apps.test_upper_init.run_behavior_tree_json import _load_board_into_blackboard
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory


pytestmark = pytest.mark.unit
ROOT = Path(__file__).resolve().parents[1]
SCENARIO = ROOT / "orchestration/scenarios/haicheng_box_internal"
TYPE6_STATION = 8
PLACES = [2, 1, 4, 3, 5, 6]
STATUS = py_trees.common.Status


def _local_module(name):
    # ROS shims must not leak through a cached production module into other tests.
    spec = find_spec(name)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _load_board(path):
    board = py_trees.blackboard.Client(name="native_type6_board", namespace="/")
    _load_board_into_blackboard(board, str(path))
    keys = [item["key"] for group in json.loads(path.read_text()).values() for item in group]
    return board, {key: board.get(key) for key in keys}


@pytest.fixture(autouse=True)
def offline(monkeypatch, tmp_path):
    from adapters.hardware.factory import HardwareFactory
    from orchestration import shared_hardware

    def forbidden(*args, **kwargs):
        pytest.fail("This board regression must never access hardware or the network")

    monkeypatch.setattr(py_trees.blackboard.Blackboard, "storage", {})
    monkeypatch.setattr(HardwareFactory, "create_hardware", forbidden)
    monkeypatch.setattr(shared_hardware, "get_shared_hardware", forbidden)
    monkeypatch.setattr("socket.socket.connect", forbidden)
    monkeypatch.setenv("LETOOLS_LOG_DIR", str(tmp_path / "log"))
    monkeypatch.setenv("STUDIO_DRY_RUN", "0")
    monkeypatch.delenv("RING_SIM_CONFIG", raising=False)
    monkeypatch.setenv("CARTON_PROFILE_DIR", str(SCENARIO / "carton_profiles"))
    monkeypatch.chdir(ROOT)


@pytest.fixture
def native_board(monkeypatch, tmp_path):
    from orchestration.nodes.haichen_internal import CartonProfiles

    # The CLI selects the profile by station. Use the same profile for the graph.
    for key in ("_PROFILE_DIR", "_PROFILE_CACHE", "_ALIAS_CACHE"):
        monkeypatch.setattr(CartonProfiles, key, getattr(CartonProfiles, key))
    CartonProfiles.configure_carton_station(SCENARIO, TYPE6_STATION)
    profile = CartonProfiles.get_carton_profile("type6")
    per_layer = profile["layout"]["boxes_per_layer"]
    total = profile["layout"]["total_cartons"]
    assert per_layer == 6
    picks = list(range(total - per_layer + 1, total + 1))

    # Keep a complete grouped board for the native loader and JSON macros, while
    # choosing test control inputs explicitly instead of deploying another board.
    data = json.loads((SCENARIO / "board.json").read_text())
    overrides = {
        "offline_fixture_id": ("string", "native-type6-test-only"),
        "carton_station_id": ("int", str(TYPE6_STATION)),
        "box_type": ("string", "type6"),
        "top_orientation": ("string", "pose_1"),
        "skip_top_sequence_infer": ("bool", "true"),
        "default_sequence": ("intArr", ",".join(map(str, picks))),
        "place_sequence": ("intArr", ",".join(map(str, PLACES))),
        "use_wms_pick_plan": ("bool", "true"),
        "wms_box_type": ("string", ""),
        "wms_layer_count": ("int", "1"),
        "wms_pick_count": ("int", "1"),
        "depalletize_mode": ("string", "composed"),
        "enable_dynamic_place_slot": ("bool", "true"),
        "enable_pallet_calibration": ("bool", "true"),
        "enable_initial_place_servo": ("bool", "true"),
        "place_servo_event_driven": ("bool", "true"),
        "enable_direct_drop": ("bool", "false"),
        "single_step_enabled": ("bool", "false"),
        "single_step_hold_timeout_s": ("float", "25.0"),
        "place_servo_window": ("int", "1"),
    }
    for entries in data.values():
        for item in entries:
            if item["key"] in overrides:
                kind, value = overrides[item["key"]]
                item.update(type=kind, value=value, defaultValue=value)
    present = {item["key"] for entries in data.values() for item in entries}
    data["test_inputs"] = [
        {"key": key, "type": kind, "value": value, "defaultValue": value}
        for key, (kind, value) in overrides.items() if key not in present
    ]
    path = tmp_path / "native_type6_board.json"
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    return SimpleNamespace(path=path, picks=picks, profile=profile)


def test_native_cli_explicit_board_loads_type6_instead_of_scene_default(monkeypatch, tmp_path, native_board):
    from apps.test_upper_init_internal import run_carton_behavior_tree_json as entry
    from orchestration.engine.behavior_tree_controller import BehaviorTreeController

    captured = {}

    def load_only(_controller, path, blackboard_client):
        captured.update(tree=Path(path), board=blackboard_client)
        # This test stops at the runner/loader boundary; graph execution is below.
        return SimpleNamespace(root=SimpleNamespace(name="offline_loader_boundary"))

    monkeypatch.setattr(BehaviorTreeController, "load_tree_only", load_only)
    monkeypatch.setattr(entry, "CARTON_LOG_DIR", tmp_path / "entry_log")
    monkeypatch.setattr(entry, "init_logging", lambda: None)
    monkeypatch.setattr(entry, "_install_terminal_tee", lambda: None)
    monkeypatch.setattr(entry.generic_runner, "init_logging", lambda: None)
    monkeypatch.setattr(sys, "argv", [str(ROOT / "apps/test_upper_init_internal/run_carton_behavior_tree_json.py"),
                                     "--board", str(native_board.path), "--dry-run"])

    entry.main()  # Real wrapper, argument parsing and grouped-board loader.

    board = captured["board"]
    assert captured["tree"] == SCENARIO / "py_tree.json"
    assert board.get("offline_fixture_id") == "native-type6-test-only"
    assert board.get("carton_station_id") == TYPE6_STATION
    assert board.get("box_type") == "type6"
    assert board.get("place_servo_event_driven") is True
    assert board.get("default_sequence") == native_board.picks
    assert board.get("place_sequence") == PLACES
    assert board.get("enable_direct_drop") is False
    assert board.get("single_step_enabled") is False
    assert board.get("single_step_hold_timeout_s") == 25.0
    assert board.get("place_servo_window") == 1
    assert board.get("wms_pick_count") == 1  # Visual-mode quantity is not the fixed test count.


@pytest.fixture
def native_planner(monkeypatch, native_board):
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace(
        loginfo=lambda *args: None, logwarn=lambda *args: None, logerr=lambda *args: None,
    ))

    def no_vision(**kwargs):
        pytest.fail("skip_top_sequence_infer=true must not invoke perception")

    monkeypatch.setitem(sys.modules, "orchestration.nodes.haichen_internal.CartonPerceptionControl",
                        SimpleNamespace(CartonPreActionError=RuntimeError, get_top_layer_slots=no_vision))
    monkeypatch.setattr("builtins.input", lambda prompt: "")  # Simulate the original start confirmation.
    module = _local_module("orchestration.nodes.haichen_internal.carton_prepare_workflow")
    board, values = _load_board(native_board.path)
    ctx = SimpleNamespace(main_flow_params=values, box_type=values["box_type"], hardware=None,
                          cancellation=SimpleNamespace(is_cancelled=lambda: False),
                          enable_pressure_drop_guard=False)
    return SimpleNamespace(module=module, board=board, values=values, ctx=ctx,
                           profile=native_board.profile, picks=native_board.picks)


def test_native_prepare_uses_six_valid_type6_boxes_despite_wms_count_one(native_planner):
    rig = native_planner
    assert len(rig.picks) == rig.profile["layout"]["boxes_per_layer"] == 6
    assert rig.values["skip_top_sequence_infer"] is True
    assert rig.values["wms_pick_count"] == 1
    node = rig.module.CartonPrepareWorkflow("prepare", "prepare", "", {})
    node.bind_runtime(rig.ctx)
    node.tick_once()
    assert node.status == STATUS.SUCCESS, node.feedback_message
    assert rig.ctx.workflow_pick_sequence == rig.picks
    assert rig.ctx.workflow_place_sequence == PLACES
    assert rig.ctx.workflow_pick_place_pairs == [
        {"pick_box_index": pick, "place_box_index": place} for pick, place in zip(rig.picks, PLACES)
    ]
    assert all(1 <= box <= rig.profile["layout"]["total_cartons"] for box in rig.picks)


def test_native_prepare_rejects_sequence_above_type6_capacity(native_planner):
    rig = native_planner
    total = rig.profile["layout"]["total_cartons"]
    rig.ctx.main_flow_params["default_sequence"] = list(range(total + 1, total + 7))
    node = rig.module.CartonPrepareWorkflow("prepare", "prepare", "", {})
    node.bind_runtime(rig.ctx)
    node.tick_once()
    assert node.status == STATUS.FAILURE
    assert "越界" in node.feedback_message and f"1-{total}" in node.feedback_message


@pytest.fixture
def native_graph(native_planner, monkeypatch):
    from orchestration.nodes.control import async_decorator
    from orchestration.nodes.haichen_internal import carton_tree_factory as factory
    from orchestration.nodes.haichen_internal.carton_select_box import CartonSelectBox
    from orchestration.nodes.haichen_internal.carton_resolve_initial_place_servo import CartonResolveInitialPlaceServo
    from orchestration.nodes.haichen_internal import carton_step_gate

    rig = native_planner
    rig.traces = []
    rig.built_pairs = []
    rig.box_trees = []
    for key in ("current_box_index", "current_carton_layer", "current_carton_slot"):
        rig.board.register_key(key=key, access=py_trees.common.Access.READ)
    # Keep the background alive instead of dry-run SUCCESS short-circuiting Parallel.
    monkeypatch.setattr(async_decorator, "_DRY_RUN", False)
    monkeypatch.setattr(carton_step_gate, "_DRY_RUN", False)

    class InactiveGuard(py_trees.decorators.Decorator):
        def __init__(self, child, name, **kwargs):
            super().__init__(name=name, child=child)

        def update(self):
            return self.decorated.status

    monkeypatch.setitem(sys.modules, "orchestration.nodes.haichen_internal.CartonGuards",
                        SimpleNamespace(CartonPressureDropGuard=InactiveGuard,
                                        CartonManualPauseGuard=InactiveGuard))

    def composed_tree(ctx, source, target, depalletize_mode):
        assert depalletize_mode == "composed"
        rig.built_pairs.append((source, target))
        tree = factory.create_composed_single_box_tree(ctx, source, target)
        rig.box_trees.append(tree)
        return tree

    # The legacy timer wrapper imports ROS motion packages. Route its composed
    # delegate directly to the real native JSON builder; keep the real pair node.
    monkeypatch.setitem(sys.modules, "orchestration.nodes.haichen_internal.CartonWorkflow",
                        SimpleNamespace(create_single_box_tree=composed_tree))
    pair_module = _local_module("orchestration.nodes.haichen_internal.carton_run_pick_place_pair")
    production_controls = {
        "CartonPrepareWorkflow": rig.module.CartonPrepareWorkflow,
        "CartonRunPickPlacePair": pair_module.CartonRunPickPlacePair,
        "CartonSelectBox": CartonSelectBox,
        "CartonResolveInitialPlaceServo": CartonResolveInitialPlaceServo,
        "CartonStepGate": carton_step_gate.CartonStepGate,
    }
    physical_leaves = {
        "NodePalletServoV2", "CartonArmResetMove", "CartonFoldArmMove", "CartonHeadMove",
        "CartonPalletCalibrationThenPickNavigate", "CartonPalletServoSlot",
        "CartonPickEeBaseTimedMove", "CartonPickNavigate", "CartonPickPoseGate",
        "CartonPickPrepareLegMove", "CartonPickTargets", "CartonPlaceArmMove",
        "CartonPlaceTorsoMove", "CartonPlaceVisionServoTimeout", "CartonPostPlaceChassisRetreat",
        "CartonPreGraspMove", "CartonResolveNextPlaceSlot", "CartonVacuumOff", "CartonVacuumOn",
        "NodeBoxObsV2", "NodeChassisServoCalc", "NodeChassisServoExec", "NodeChassisServoJudge",
        "NodeChassisServoPhase", "NodeEnableVelControl", "NodePalletObsV2", "NodeServoErrorFromTopic",
    }

    class RecordingLeaf(py_trees.behaviour.Behaviour):
        def __init__(self, name, label, params):
            super().__init__(label)
            self.node_type, self.params = name, params

        def bind_runtime(self, ctx):
            self.ctx = ctx

        def initialise(self):
            if self.node_type == "NodePalletServoV2":
                return
            try:
                source = rig.board.get("current_box_index")
            except KeyError:  # Background vision can start before preparation.
                source = None
            rig.traces.append((source, self.node_type, self.name, self.params.get("stage")))
            if self.node_type == "CartonResolveNextPlaceSlot":
                # Slot allocation/physical records are outside this board regression.
                rig.board.register_key(key="current_place_box_index", access=py_trees.common.Access.WRITE)
                rig.board.set("current_place_box_index", int(self.params.get("fallback_place_box_index")))

        def update(self):
            return STATUS.RUNNING if self.node_type == "NodePalletServoV2" else STATUS.SUCCESS

    def create_node(_factory, name, label, namespace, params):
        if name in production_controls:
            return production_controls[name](name, label, namespace, params)
        assert name in physical_leaves, f"Unexpected node must be classified explicitly: {name}"
        return RecordingLeaf(name, label, params)

    # ServoTreeMixin constructs these leaves directly outside the generic factory.
    def vision_source(label, ctx, engine):
        return py_trees.behaviours.Running(name=label)

    def place_servo(label, ctx, params):
        return RecordingLeaf("CartonPlaceVisualServo", label, params["CartonPalletServoSlot"])

    monkeypatch.setitem(sys.modules, "orchestration.nodes.haichen_internal.carton_pallet_vision_source",
                        SimpleNamespace(CartonPalletVisionSource=vision_source))
    monkeypatch.setitem(sys.modules, "orchestration.nodes.haichen_internal.carton_place_visual_servo",
                        SimpleNamespace(CartonPlaceVisualServo=place_servo))
    monkeypatch.setattr(BehaviorTreeFactory, "_create_node_instance", create_node)
    rig.build_tree = lambda: factory.create_workflow_tree(rig.ctx)
    return rig


def _run_graph(rig):
    tree = rig.build_tree()
    background = tree.children[0]
    try:
        for _ in range(100):
            tree.tick_once()
            if tree.status in (STATUS.SUCCESS, STATUS.FAILURE):
                rig.failures = [(node.name, node.feedback_message)
                                for root in [tree] + rig.box_trees for node in root.iterate()
                                if node.feedback_message]
                return tree.status
        pytest.fail("Native six-box JSON workflow did not terminate within 100 ticks")
    finally:
        tree.stop(STATUS.INVALID)
        if background._thread is not None:
            background._thread.join(timeout=2)
            assert not background._thread.is_alive()


@pytest.mark.parametrize("direct_drop", [False, True], ids=["board_palletize", "direct_drop"])
def test_native_json_completes_six_boxes_through_selected_release_branch(native_graph, direct_drop):
    rig = native_graph
    assert rig.board.get("enable_direct_drop") is False
    # JSON conditions read the board; the servo factory reads the startup snapshot.
    rig.board.set("enable_direct_drop", direct_drop)
    rig.ctx.main_flow_params["enable_direct_drop"] = direct_drop
    assert _run_graph(rig) == STATUS.SUCCESS, repr(rig.failures)
    assert rig.built_pairs == list(zip(rig.picks, PLACES))
    assert (getattr(rig.ctx, "pallet_servo", None) is None) == direct_drop
    servo_stages = [(source, int(stage)) for source, kind, _, stage in rig.traces
                    if kind == "CartonPlaceVisualServo"]
    assert servo_stages == ([] if direct_drop else [
        (source, stage) for source in rig.picks for stage in (1, 0)
    ])
    releases = [(source, label) for source, kind, label, _ in rig.traces if kind == "CartonVacuumOff"]
    release_label = "turn_off_vacuum_direct_drop" if direct_drop else "turn_off_vacuum"
    assert releases == [(source, release_label) for source in rig.picks]
    pick_moves = [source for source, kind, _, _ in rig.traces if kind == "CartonPickEeBaseTimedMove"]
    assert pick_moves == rig.picks
    place_moves = [(source, stage) for source, kind, _, stage in rig.traces if kind == "CartonPlaceArmMove"]
    assert place_moves == ([] if direct_drop else [
        (source, stage) for source in rig.picks for stage in ("default", "forward", "post_release")
    ])
    tails = [source for source, _, label, _ in rig.traces if label == "post_place_torso"]
    assert tails == ([] if direct_drop else rig.picks)
    assert rig.board.get("current_carton_layer") == rig.profile["layout"]["total_layers"]
    assert rig.board.get("current_carton_slot") == 6


def test_missing_direct_drop_key_reproduces_native_json_condition_failure(native_graph):
    rig = native_graph
    rig.board.unset("enable_direct_drop")
    assert _run_graph(rig) == STATUS.FAILURE
    assert rig.built_pairs == [(rig.picks[0], PLACES[0])]
    assert any("enable_direct_drop" in message and "读取执行条件失败" in message
               for _, message in rig.failures), rig.failures
    assert not [row for row in rig.traces if row[1] in ("CartonPlaceArmMove", "CartonVacuumOff")]

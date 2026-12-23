"""检查公共入口的配置读取、退出码和可选的节点观察器。"""

import json
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock

import py_trees
import pytest

from orchestration.engine import behavior_tree_controller as controller


@pytest.mark.unit
@pytest.mark.parametrize("outcome", ["SUCCESS", "FAILURE", "INTERRUPTED", "FAILED"])
def test_tree_observer_lifecycle(monkeypatch, outcome):
    """只加载时不安装，执行时先安装再通知就绪，退出时通知一次。"""
    monkeypatch.setattr(controller, "HAS_ROSPY", False)
    node = py_trees.behaviours.Success(name="observed")
    tree = py_trees.trees.BehaviourTree(node)
    core = Mock()
    core.load_tree_from_json.return_value = tree
    runner = controller.BehaviorTreeController(core)
    ready = Mock()
    close = Mock()

    def start(instance, path):
        ready.set.assert_not_called()
        return close

    node.start_tree_observer = Mock(side_effect=start)
    runner.load_tree_only("tree.json")
    node.start_tree_observer.assert_not_called()

    def tick():
        if outcome == "FAILED":
            raise RuntimeError("test tick failed")
        if outcome == "INTERRUPTED":
            runner.running_flag = False
            node.status = py_trees.common.Status.RUNNING
        else:
            node.status = py_trees.common.Status[outcome]

    core.tick.side_effect = tick
    runner.start_behavior_tree("tree.json", ready_event=ready)
    node.start_tree_observer.assert_called_once_with(tree, "tree.json")
    ready.set.assert_called_once_with()
    close.assert_called_once_with(outcome)


@pytest.mark.unit
def test_observer_errors_do_not_change_tree_result(monkeypatch):
    monkeypatch.setattr(controller, "HAS_ROSPY", False)
    first = py_trees.behaviours.Success(name="first")
    second = py_trees.behaviours.Success(name="second")
    first.start_tree_observer = Mock(side_effect=ImportError("optional observer"))
    close = Mock(side_effect=OSError("cannot write summary"))
    second.start_tree_observer = Mock(return_value=close)
    root = py_trees.composites.Sequence(name="root", memory=True, children=[first, second])
    tree = py_trees.trees.BehaviourTree(root)
    core = Mock()
    core.load_tree_from_json.return_value = tree
    core.tick.side_effect = tree.tick
    runner = controller.BehaviorTreeController(core)

    assert runner.start_behavior_tree("tree.json") == py_trees.common.Status.SUCCESS
    first.start_tree_observer.assert_called_once()
    close.assert_called_once_with("SUCCESS")


@pytest.mark.unit
@pytest.mark.parametrize("use_scenario", [True, False])
@pytest.mark.parametrize("case, expected, code", [
    ("flat", "Status.SUCCESS", 0),
    ("grouped", "Status.SUCCESS", 0),
    ("missing_yaw", "Status.FAILURE", 1),
    ("running", "Status.RUNNING", 0),
    ("missing_file", "找不到指定的黑板文件", 2),
])
def test_dry_run_head_board_and_exit_code(tmp_path, use_scenario, case, expected, code):
    """只干跑教学案例01。两种黑板应能读到头部目标，缺少必需的偏航角应使CI失败。"""
    root = Path(__file__).resolve().parents[1]
    scenario = root / "orchestration/scenarios/instructional_case_01"
    data = json.loads((scenario / "board.json").read_text(encoding="utf-8"))
    if case == "grouped":
        data = {"head": [{"key": k, "value": v, "type": "float"} for k, v in data.items()]}
    elif case == "missing_yaw":
        del data["head_left_yaw_deg"]
    tree = scenario / "py_tree.json"
    if case == "running":
        child = json.loads(tree.read_text(encoding="utf-8"))["tree"]
        tree = tmp_path / "running.json"
        tree.write_text(json.dumps({"tree": {"name": "SuccessIsRunning", "childs": [child]}}),
                        encoding="utf-8")
    board = tmp_path / "board.json"
    if case != "missing_file":
        board.write_text(json.dumps(data), encoding="utf-8")
    entry = root / "apps/test_upper_init/run_behavior_tree_json.py"
    options = ["--scenario", str(scenario)] if use_scenario else ["--tree", str(tree)]
    if use_scenario and case == "running":
        options.extend(["--tree", str(tree)])
    env = dict(os.environ, STUDIO_DRY_RUN="1", LETOOLS_LOG_DIR=str(tmp_path / "log"))
    env.pop("RING_SIM_CONFIG", None)
    run = subprocess.run(
        [sys.executable, str(entry), "--dry-run", "--tick-once", *options, "--board", str(board)],
        cwd=tmp_path, env=env,
        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30,
    )
    assert expected in run.stdout, run.stdout
    assert run.returncode == code, run.stdout

"""计算大寰夹爪搬箱的抓取、持箱和放置关键点。"""

from copy import deepcopy
from typing import Any, Dict, Optional

from core.domain.pose import validate_arm_pose
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.grasp_mtbf.compute_key_points import ComputeKeyPoints
from orchestration.nodes.utils.blackboard import read_node_param
from orchestration.utils.manifest_decorators import define_manifest

_ARM_PLANNERS = {6, 7}


@define_manifest(
    label="计算大寰夹爪搬箱关键点",
    category=["grasp_mtbf_dhpg", "calc"],
    tree_type="studio_smoke",
    description="计算抓放关键点，或用抓取高度生成持箱目标",
    params=[
        {"name": "phase", "type": "string", "default": "pick",
         "description": "pick、hold 或 place", "options": ["pick", "hold", "place"]},
        {"name": "tag_xyz", "type": "json", "default": "[0,0,0]",
         "description": "目标 Tag 的 [x,y,z]，单位米"},
        {"name": "position_offset", "type": "json", "default": "[0,0,0]",
         "description": "目标位置相对 Tag 的 [x,y,z] 偏置，单位米"},
        {"name": "box_size", "type": "json", "default": "[0.4,0.3,0.25]",
         "description": "箱子在 BASE 系下的尺寸 [x,y,z]，单位米"},
        {"name": "pick_lift", "type": "json", "description": "hold 阶段的本轮上提组合指令"},
        {"name": "pick", "type": "json", "description": "hold 阶段的本轮抓取组合指令"},
    ],
    inputs=[], outputs=[{"name": "hold", "type": "json", "default_key": "hold"}],
)
class DhpgComputeKeyPoints(ComputeKeyPoints):
    """复用标准抓放计算，并支持从抓取和上提指令派生持箱目标。"""

    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        if str(params.get("phase", "pick")).strip().lower() == "hold":
            BaseAction.__init__(self, name, label, namespace, params)
            self._phase = "hold"
        else:
            super().__init__(name, label, namespace, params)

    def initialise(self) -> None:
        if self._phase != "hold":
            super().initialise()
            return

        self._commands = {}
        self._error = ""
        try:
            pick = _local_arm_commands(read_node_param(self, "pick"), "pick")
            hold = deepcopy(read_node_param(self, "pick_lift"))
            for planner, command in _local_arm_commands(hold, "pick_lift").items():
                pose = list(command["cmd_vec"])
                pose[2] = pick[planner]["cmd_vec"][2]
                command["cmd_vec"] = pose
            self._commands["hold"] = hold
        except (KeyError, TypeError, ValueError) as exc:
            self._error = str(exc)


def _local_arm_commands(commands: Any, key: str) -> Dict[int, dict]:
    """返回双侧局部末端指令并检查各自的位姿。"""
    if not isinstance(commands, (list, tuple)):
        raise ValueError(f"{key} 必须为组合指令列表")
    arms = {}
    for command in commands:
        if not isinstance(command, dict) or type(command.get("planner_index")) is not int:
            raise ValueError(f"{key} 包含无效的组合指令")
        planner = command["planner_index"]
        if planner not in _ARM_PLANNERS:
            continue
        if planner in arms:
            raise ValueError(f"{key} 重复使用 planner {planner}")
        pose = command.get("cmd_vec")
        validate_arm_pose(pose)
        if any(isinstance(value, bool) for value in pose):
            raise ValueError(f"{key} planner {planner} 的末端位姿必须为有限数字")
        arms[planner] = command
    if set(arms) != _ARM_PLANNERS:
        raise ValueError(f"{key} 需要包含左右两侧的局部末端指令")
    return arms

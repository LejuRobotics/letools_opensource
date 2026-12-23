"""计算大寰夹爪搬箱的抓取、持箱和放置关键点。"""

import json
import math
from copy import deepcopy
from typing import Any, Optional

from py_trees.common import Access, Status

from core.domain.pose import validate_arm_pose
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run, read_node_param
from orchestration.utils.manifest_decorators import define_manifest

_ARM_PLANNERS = {6, 7}

# 相对本阶段 Tag 目标的位置偏置，单位米。Y 在半箱宽基础上对称外扩。
_STAGE_OFFSETS = {
    "pick_align": (-0.15, 0.15, 0.0),
    "pick_approach": (0.0, 0.15, 0.0),
    "pick": (0.0, 0.0, 0.0),
    "pick_lift": (-0.15, 0.0, 0.25),
    "place_above": (-0.15, 0.0, 0.15),
    "place": (0.0, 0.0, 0.0),
    "place_release": (0.0, 0.25, 0.0),
    "place_retreat": (-0.25, 0.25, 0.0),
}
_PHASE_STAGES = {
    "pick": ("pick_align", "pick_approach", "pick", "pick_lift"),
    "place": ("place_above", "place", "place_release", "place_retreat"),
}


@define_manifest(
    label="计算大寰夹爪搬箱关键点",
    category=["grasp_mtbf_dhpg", "calc"],
    tree_type="studio_smoke",
    description="计算抓放关键点、持箱目标和保持双臂关节角的躯干动作",
    params=[
        {"name": "phase", "type": "string", "default": "pick",
         "description": "抓取、持箱、持箱调整躯干或放置", "options": ["pick", "hold", "hold_torso", "place"]},
        {"name": "tag_xyz", "type": "json", "default": "[0,0,0]",
         "description": "目标 Tag 的 [x,y,z]，单位米"},
        {"name": "position_offset", "type": "json", "default": "[0,0,0]",
         "description": "目标位置相对 Tag 的 [x,y,z] 偏置，单位米"},
        {"name": "box_size", "type": "json", "default": "[0.4,0.3,0.25]",
         "description": "箱子在 BASE 系下的尺寸 [x,y,z]，单位米"},
        {"name": "pick_lift", "type": "json", "description": "hold 阶段的本轮上提组合指令"},
        {"name": "torso_pose", "type": "json", "description": "持箱躯干目标 [x,z,yaw,pitch]（m/deg）"},
        {"name": "arm_joints", "type": "json", "description": "本轮双臂关节反馈（左 7、右 7，度）"},
        {"name": "dry_run_initial", "type": "json", "description": "仅干跑时使用的初始姿态组合指令"},
    ],
    inputs=[], outputs=[
        {"name": "hold", "type": "json", "default_key": "hold"},
        {"name": "hold_torso", "type": "json", "default_key": "hold_torso"},
    ],
)
class DhpgComputeKeyPoints(BaseAction):
    """按大寰场景的阶段偏置计算双臂和躯干目标。"""

    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._phase = str(self.params.get("phase", "pick")).strip().lower()
        if self._phase not in ("pick", "hold", "hold_torso", "place"):
            raise ValueError("phase 必须是 pick、hold、hold_torso 或 place")
        self._commands = {}
        self._error = ""
        self._eulers = {
            stage: self._read_eulers(stage) for stage in _PHASE_STAGES.get(self._phase, ())
        }

    def initialise(self) -> None:
        self._commands = {}
        self._error = ""
        try:
            if self._phase == "hold":
                pick_lift = read_node_param(self, "pick_lift")
                _validate_pick_lift(pick_lift)
                self._commands["hold"] = deepcopy(pick_lift)
                return
            if self._phase == "hold_torso":
                self._commands["hold_torso"] = self._hold_torso_commands()
                return

            tag_xyz = _vector(read_node_param(self, "tag_xyz", [0.0, 0.0, 0.0]), "tag_xyz")
            size = _vector(self.params["box_size"], "box_size", positive=True)
            offset = _vector(self.params["position_offset"], "position_offset")
            target = [value + delta for value, delta in zip(tag_xyz, offset)]
            torso_x, _, torso_z = _arm_xyz(self._phase, target, size)
            torso = [0.12 + 0.5 * (torso_x - 0.6), 1.0 + 0.5 * (torso_z - 1.0), 0.0, 0.0]
            for stage in _PHASE_STAGES[self._phase]:
                x, y_offset, z = _arm_xyz(stage, target, size)
                eulers = self._eulers[stage]
                self._commands[stage] = [
                    {"planner_index": 2, "cmd_vec": torso},
                    {"planner_index": 6, "cmd_vec": [x, target[1] + y_offset, z] + eulers[6]},
                    {"planner_index": 7, "cmd_vec": [x, target[1] - y_offset, z] + eulers[7]},
                ]
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            self._error = str(exc)

    def update(self) -> Status:
        if self._error:
            self.feedback_message = f"关键点计算失败: {self._error}"
            return Status.FAILURE
        try:
            for key, commands in self._commands.items():
                self.global_blackboard.register_key(key=key, access=Access.WRITE)
                self.global_blackboard.set(key, commands)
        except Exception as exc:
            self.feedback_message = f"关键点写入黑板失败: {exc}"
            return Status.FAILURE
        self.feedback_message = f"已覆盖黑板关键点: {', '.join(self._commands)}"
        return Status.SUCCESS

    def _hold_torso_commands(self) -> list:
        """用本轮关节快照组装 2+8+9，交给 TimedMultiCommand 校验和下发。"""
        joints = read_node_param(self, "arm_joints")
        if is_dry_run() and joints is None:
            # GetArmJoint 干跑时不读硬件，仅用场景初始关节目标校验指令结构。
            initial = {cmd["planner_index"]: cmd["cmd_vec"] for cmd in read_node_param(self, "dry_run_initial")}
            joints = initial[8] + initial[9]
        if not isinstance(joints, (list, tuple)) or len(joints) != 14:
            raise ValueError("arm_joints 必须包含左、右臂各 7 个关节角")
        return [
            {"planner_index": 2, "cmd_vec": read_node_param(self, "torso_pose")},
            {"planner_index": 8, "cmd_vec": joints[:7]},
            {"planner_index": 9, "cmd_vec": joints[7:]},
        ]

    def _read_eulers(self, key: str) -> dict:
        """从各阶段黑板初值读取双臂欧拉角。"""
        self.global_blackboard.register_key(key=key, access=Access.READ)
        planners = {
            command["planner_index"]: command
            for command in self.global_blackboard.get(key)
        }
        return {index: planners[index]["cmd_vec"][3:] for index in _ARM_PLANNERS}


def _arm_xyz(stage: str, target: list, size: list) -> tuple:
    """计算末端 X、相对目标中心的 Y 间距和 Z。"""
    dx, dy, dz = _STAGE_OFFSETS[stage]
    return target[0] + size[0] / 2.0 + dx, size[1] / 2.0 + dy, target[2] + dz


def _vector(raw: Any, name: str, positive: bool = False) -> list:
    if isinstance(raw, str):
        raw = json.loads(raw)
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        raise ValueError(f"{name} 必须包含 3 个数")
    values = [float(value) for value in raw]
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{name} 必须是有限数")
    if positive and any(value <= 0.0 for value in values):
        raise ValueError(f"{name} 中的尺寸必须大于 0")
    return values


def _validate_pick_lift(commands: Any) -> None:
    """检查上提目标包含有效的双侧局部末端指令。"""
    if not isinstance(commands, (list, tuple)):
        raise ValueError("pick_lift 必须为组合指令列表")
    arm_planners = set()
    for command in commands:
        if not isinstance(command, dict) or type(command.get("planner_index")) is not int:
            raise ValueError("pick_lift 包含无效的组合指令")
        planner = command["planner_index"]
        if planner not in _ARM_PLANNERS:
            continue
        if planner in arm_planners:
            raise ValueError(f"pick_lift 重复使用 planner {planner}")
        pose = command.get("cmd_vec")
        validate_arm_pose(pose)
        if any(isinstance(value, bool) for value in pose):
            raise ValueError(f"pick_lift planner {planner} 的末端位姿必须为有限数字")
        arm_planners.add(planner)
    if arm_planners != _ARM_PLANNERS:
        raise ValueError("pick_lift 需要包含左右两侧的局部末端指令")

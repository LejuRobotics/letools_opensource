"""向左右 DHPG 夹爪一次发布位置目标。"""

import json
from typing import Optional

from py_trees.common import Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run, read_node_param
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.legacy.manipulation.set_dhpg_pos import SetDhpgPosParams, SetDhpgPosSkill


@define_manifest(
    label="设置大寰夹爪位置",
    category=["end_effector", "control"],
    tree_type="studio_smoke",
    description="一次发布左右大寰夹爪的位置目标。",
    params=[
        {"name": "left_position_pct", "type": "float", "required": True,
         "description": "左夹爪目标位置，行程百分比 0 到 100"},
        {"name": "right_position_pct", "type": "float", "required": True,
         "description": "右夹爪目标位置，行程百分比 0 到 100"},
        {"name": "speed", "type": "float", "description": "可选速度百分比，省略使用下位机默认值"},
        {"name": "current", "type": "float", "description": "可选电流（A），省略使用下位机默认值"},
    ],
    inputs=[],
    outputs=[],
)
class SetDhpgPos(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[SetDhpgPosSkill] = None
        self._initial_result = Result.fail("SetDhpgPos 尚未初始化")

    def initialise(self) -> None:
        self._skill = None
        try:
            values = {}
            for name in ("left_position_pct", "right_position_pct", "speed", "current"):
                value = read_node_param(self, name)
                values[name] = json.loads(value) if isinstance(value, str) else value
            skill = SetDhpgPosSkill(hardware=None)
            self._initial_result = skill.initialize(SetDhpgPosParams(**values))
            if not self._initial_result.success:
                return
            if is_dry_run():
                self._initial_result = Result.ok("dry-run set_dhpg_pos")
                return
            skill.hardware = get_shared_hardware()
            self._skill = skill
        except Exception as exc:
            self._initial_result = Result.fail(f"SetDhpgPos 初始化失败: {exc}")

    def update(self) -> Status:
        result = self._skill.execute() if self._skill is not None else self._initial_result
        self.feedback_message = result.message
        return Status.SUCCESS if result.success else Status.FAILURE

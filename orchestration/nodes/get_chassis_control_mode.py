"""读取原生底盘控制模式。"""

from typing import Optional

from py_trees.common import Access, Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run, read_node_param, read_output_key
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.motion.get_chassis_control_mode import GetChassisControlModeParams, GetChassisControlModeSkill


@define_manifest(
    label="查询底盘控制模式",
    category=["motion", "chassis", "navigation"],
    tree_type="studio_smoke",
    description="读取底盘控制模式并写入黑板，0 为底盘导航，1 为外部控制。",
    params=[
        {"name": "query_timeout", "type": "float", "default": 3.0,
         "description": "等待控制模式话题的超时秒数"},
        {"name": "mode_output_key", "type": "string", "default": "chassis_control_mode",
         "description": "控制模式写入的黑板键"},
    ],
    outputs=[{"name": "mode", "type": "int", "default_key": "chassis_control_mode"}],
)
class GetChassisControlMode(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._result: Optional[Result] = None

    def initialise(self) -> None:
        self._result = None

    def update(self) -> Status:
        if self._result is None:
            try:
                self._result = self._get_mode()
            except Exception as exc:
                self._result = Result.fail(f"GetChassisControlMode 失败: {exc}")
        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def _get_mode(self) -> Result:
        output_key = read_output_key(self, "mode_output_key", "chassis_control_mode")
        if is_dry_run():
            return Result.ok("dry-run get_chassis_control_mode")

        try:
            query_timeout = read_node_param(self, "query_timeout", 3.0)
        finally:
            self.global_blackboard.register_key(key=output_key, access=Access.WRITE)
            self.global_blackboard.set(output_key, None)

        skill = GetChassisControlModeSkill(get_shared_hardware())
        result = skill.initialize(GetChassisControlModeParams(query_timeout=query_timeout))
        if result.success:
            result = skill.execute()
        if result.success:
            self.global_blackboard.set(output_key, result.data["mode"])
        return result


get_chassis_control_mode = GetChassisControlMode

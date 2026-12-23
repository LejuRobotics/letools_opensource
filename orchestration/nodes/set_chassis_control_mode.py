"""切换原生底盘控制模式。"""

from typing import Optional

from py_trees.common import Access, Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run, read_node_param, read_output_key
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.motion.set_chassis_control_mode import SetChassisControlModeParams, SetChassisControlModeSkill


@define_manifest(
    label="切换底盘控制模式",
    category=["motion", "chassis", "navigation"],
    tree_type="studio_smoke",
    description="将底盘控制权交给底盘导航或外部控制。",
    params=[
        {"name": "mode", "type": "int", "required": True, "options": [0, 1],
         "description": "0 为底盘导航，1 为外部控制"},
        {"name": "mode_output_key", "type": "string", "default": "chassis_control_mode",
         "description": "控制模式写入的黑板键"},
    ],
    outputs=[{"name": "mode", "type": "int", "default_key": "chassis_control_mode"}],
)
class SetChassisControlMode(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._result: Optional[Result] = None

    def initialise(self) -> None:
        self._result = None

    def update(self) -> Status:
        if self._result is None:
            try:
                self._result = self._set_mode()
            except Exception as exc:
                self._result = Result.fail(f"SetChassisControlMode 失败: {exc}")
        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def _set_mode(self) -> Result:
        output_key = read_output_key(self, "mode_output_key", "chassis_control_mode")
        if is_dry_run():
            return Result.ok("dry-run set_chassis_control_mode")

        try:
            mode = read_node_param(self, "mode")
        finally:
            self.global_blackboard.register_key(key=output_key, access=Access.WRITE)
            self.global_blackboard.set(output_key, None)
        if isinstance(mode, str) and mode.strip() in ("0", "1"):
            mode = int(mode)
        if type(mode) is not int or mode not in (0, 1):
            return Result.fail("mode 必须为整数 0 或 1")

        skill = SetChassisControlModeSkill(get_shared_hardware())
        result = skill.initialize(SetChassisControlModeParams(mode=mode))
        if result.success:
            result = skill.execute()
        if result.success:
            self.global_blackboard.set(output_key, result.data["mode"])
        return result


set_chassis_control_mode = SetChassisControlMode

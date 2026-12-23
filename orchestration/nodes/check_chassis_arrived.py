"""按任务 ID 查询原生底盘是否到达。"""

from typing import Optional

from py_trees.common import Access, Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import as_bool_param, is_dry_run, read_node_param, read_output_key
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.motion.check_chassis_arrived import CheckChassisArrivedParams, CheckChassisArrivedSkill


@define_manifest(
    label="查询底盘任务是否到达",
    category=["motion", "chassis", "navigation"],
    tree_type="studio_smoke",
    description="查询指定任务。查询成功时输出 arrived，确认到达后返回 SUCCESS。",
    params=[
        {"name": "task_id", "type": "string", "required": True, "description": "原生导航任务 ID"},
        {"name": "blocking", "type": "bool", "default": False,
         "description": "是否在底盘服务调用内等待到达"},
        {"name": "query_timeout", "type": "float", "default": 20.0,
         "description": "阻塞查询的超时秒数"},
        {"name": "arrived_output_key", "type": "string", "default": "chassis_arrived",
         "description": "到达状态写入的黑板键"},
    ],
    outputs=[{"name": "arrived", "type": "bool", "default_key": "chassis_arrived"}],
)
class CheckChassisArrived(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._result: Optional[Result] = None

    def initialise(self) -> None:
        self._result = None

    def update(self) -> Status:
        if self._result is None:
            try:
                self._result = self._check_arrived()
            except Exception as exc:
                self._result = Result.fail(f"CheckChassisArrived 失败: {exc}")
        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def _check_arrived(self) -> Result:
        output_key = read_output_key(self, "arrived_output_key", "chassis_arrived")
        if is_dry_run():
            return Result.ok("dry-run check_chassis_arrived")

        try:
            params = CheckChassisArrivedParams(
                task_id=read_node_param(self, "task_id", ""),
                blocking=as_bool_param(read_node_param(self, "blocking", False), "blocking"),
                query_timeout=read_node_param(self, "query_timeout", 20.0),
            )
        finally:
            self.global_blackboard.register_key(key=output_key, access=Access.WRITE)
            self.global_blackboard.set(output_key, None)

        skill = CheckChassisArrivedSkill(get_shared_hardware())
        result = skill.initialize(params)
        if result.success:
            result = skill.execute()
        if result.success:
            arrived = result.data["arrived"]
            self.global_blackboard.set(output_key, arrived)
            if arrived is not True:
                return Result.fail("底盘尚未到达目标", data=result.data)
        return result


check_chassis_arrived = CheckChassisArrived

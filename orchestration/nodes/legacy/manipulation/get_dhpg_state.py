"""读取左右 DHPG 夹爪状态并写入黑板。"""

from dataclasses import asdict
from typing import Optional

from py_trees.common import Access, Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run, read_output_key
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.legacy.manipulation.get_dhpg_state import GetDhpgStateParams, GetDhpgStateSkill


@define_manifest(
    label="读取大寰夹爪状态",
    category=["end_effector", "state"],
    tree_type="studio_smoke",
    description="读取最近一次有效的双爪反馈，将位置、状态、采样序号和时间写入黑板。",
    params=[{"name": "output_key", "type": "string", "default": "dhpg_state",
             "description": "状态快照写入的黑板键"}],
    inputs=[],
    outputs=[{"name": "dhpg_state", "type": "json", "default_key": "dhpg_state",
              "description": "左右夹爪的状态快照"}],
)
class GetDhpgState(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._result: Optional[Result] = None

    def initialise(self) -> None:
        self._result = None

    def update(self) -> Status:
        if self._result is None:
            try:
                self._result = self._read_state()
            except Exception as exc:
                self._result = Result.fail(f"GetDhpgState 失败: {exc}")
        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def _read_state(self) -> Result:
        output_key = read_output_key(self, "output_key", "dhpg_state")
        self.global_blackboard.register_key(key=output_key, access=Access.WRITE)
        self.global_blackboard.set(output_key, None)
        if is_dry_run():
            return Result.ok("dry-run get_dhpg_state")

        skill = GetDhpgStateSkill(get_shared_hardware())
        result = skill.initialize(GetDhpgStateParams())
        if result.success:
            result = skill.execute()
            if result.success:
                self.global_blackboard.set(output_key, asdict(result.data))
        return result

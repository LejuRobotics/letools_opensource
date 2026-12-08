"""以底盘原生速度持续移动指定时长。"""

from typing import Optional

from py_trees.common import Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run, read_node_param
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.motion.move_chassis_velocity import MoveChassisVelocityParams, MoveChassisVelocitySkill


@define_manifest(
    label="底盘原生速度移动",
    category=["motion", "chassis", "velocity"],
    tree_type="studio_smoke",
    description="确认或切换到底盘导航模式 0，持续发送底盘原生速度，到时停止。",
    params=[
        {"name": "vx", "type": "float", "required": True, "description": "本体 X 方向线速度（m/s）"},
        {"name": "vy", "type": "float", "required": True, "description": "本体 Y 方向线速度（m/s）"},
        {"name": "wz", "type": "float", "required": True, "description": "本体偏航角速度（rad/s）"},
        {"name": "duration_sec", "type": "float", "required": True, "description": "速度持续时长（秒）"},
        {"name": "rate_hz", "type": "float", "default": 100.0, "description": "速度话题发布频率（Hz）"},
    ],
    outputs=[],
)
class MoveChassisVelocity(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[MoveChassisVelocitySkill] = None
        self._result: Optional[Result] = None

    def initialise(self) -> None:
        self._skill = None
        self._result = None
        if is_dry_run():
            self._result = Result.ok("dry-run move_chassis_velocity")
            return

        try:
            params = MoveChassisVelocityParams(
                vx=read_node_param(self, "vx"),
                vy=read_node_param(self, "vy"),
                wz=read_node_param(self, "wz"),
                duration_sec=read_node_param(self, "duration_sec"),
                rate_hz=read_node_param(self, "rate_hz", 100.0),
            )
            skill = MoveChassisVelocitySkill(hardware=None)
            result = skill.initialize(params)
            if not result.success:
                self._result = result
                return
            skill.hardware = get_shared_hardware()
            self._skill = skill
        except Exception as exc:
            self._result = Result.fail(f"底盘速度移动初始化失败: {exc}")

    def update(self) -> Status:
        if self._result is None:
            if self._skill is None:
                self._result = Result.fail("底盘速度移动尚未初始化")
            else:
                try:
                    result = self._skill.execute()
                    self.feedback_message = result.message
                    if result.success and not self._skill.is_finished():
                        return Status.RUNNING
                    self._result = result
                except Exception as exc:
                    self._result = Result.fail(f"底盘速度移动失败: {exc}")

        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def terminate(self, new_status: Status) -> None:
        if self._skill is None or new_status == Status.SUCCESS or self._skill.is_finished():
            return
        try:
            result = self._skill.cancel()
            if result.message:
                self.feedback_message = f"{self.feedback_message}。{result.message}"
        except Exception as exc:
            self.feedback_message = f"{self.feedback_message}。底盘速度移动取消失败: {exc}"


move_chassis_velocity = MoveChassisVelocity

"""电量低于阈值时启动底盘回充，确认自动退桩后完成。"""

from typing import Optional

from py_trees.common import Access, Status

from core.common.logger import get_logger
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.control.repeat_until import RepeatUntil
from orchestration.nodes.utils.blackboard import as_bool_param, is_dry_run, read_node_param
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.motion.charge_chassis import ChargeChassisParams, ChargeChassisSkill, ChargePhase

logger = get_logger(__name__)


@define_manifest(
    label="底盘自动回充",
    category=["motion", "chassis", "navigation"],
    tree_type="studio_smoke",
    description="查询电量，低于阈值才切换至内部导航模式回充，等待自动退桩并停稳。",
    params=[
        {"name": "enable", "type": "bool", "default": True, "description": "关闭时跳过回充"},
        {"name": "dock_timeout", "type": "float", "default": 300.0,
         "description": "从回充请求受理到确认开始充电的最长秒数"},
        {"name": "undock_timeout", "type": "float", "default": 300.0,
         "description": "从首次满电或收到退出充电状态到确认离桩停稳的最长秒数，按先发生者计时"},
        {"name": "chassis_battery_low", "type": "float", "default": 30.0,
         "description": "低于该电量百分比时回充，范围 0 到 100"},
    ],
    outputs=[{"name": "chassis_status", "type": "string", "default_key": "chassis_status"}],
)
class ChargeChassis(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[ChargeChassisSkill] = None
        self._last_log = None

    def _loop_stopping(self) -> bool:
        """循环准备收尾时跳过新回充，沿用所在循环的停止条件。"""
        parent = self.parent
        while parent is not None:
            if isinstance(parent, RepeatUntil) and parent.wait_for_child_completion and parent.condition_met():
                return True
            parent = parent.parent
        return False

    def initialise(self) -> None:
        self._skill = None
        self._last_log = None
        self._status = Status.FAILURE
        try:
            self.global_blackboard.register_key(key="chassis_status", access=Access.WRITE)
            self.global_blackboard.set("chassis_status", ChargePhase.UNKNOWN.value)
            if (is_dry_run() or not as_bool_param(read_node_param(self, "enable", True), "enable")
                    or self._loop_stopping()):
                self.feedback_message = "已跳过底盘回充"
                self._status = Status.SUCCESS
                return
            params = ChargeChassisParams(
                dock_timeout=read_node_param(self, "dock_timeout", 300.0),
                undock_timeout=read_node_param(self, "undock_timeout", 300.0),
                chassis_battery_low=read_node_param(self, "chassis_battery_low", 30.0),
            )
            skill = ChargeChassisSkill(get_shared_hardware(), skip_requested=self._loop_stopping)
            result = skill.initialize(params)
            if not result.success:
                self.global_blackboard.set("chassis_status", ChargePhase.FAILED.value)
                self.feedback_message = result.message
                return
            self._skill = skill
        except Exception as exc:
            self.global_blackboard.set("chassis_status", ChargePhase.FAILED.value)
            self.feedback_message = f"底盘回充初始化失败: {exc}"

    def update(self) -> Status:
        if self._skill is None:
            return self._status
        try:
            result = self._skill.execute()
            self.feedback_message = result.message
            if not result.success:
                self.global_blackboard.set("chassis_status", ChargePhase.FAILED.value)
                return Status.FAILURE
            status = result.data["chassis_status"]
            self.global_blackboard.set("chassis_status", status)
            if (result.message, status) != self._last_log:
                logger.info("[%s] %s，回充阶段 %s", self.label, result.message, status)
                self._last_log = result.message, status
            if not self._skill.is_finished():
                return Status.RUNNING
            if status not in (ChargePhase.UNDOCKED.value, ChargePhase.NOT_REQUIRED.value, ChargePhase.UNKNOWN.value):
                raise RuntimeError("回充结束时未确认自动退桩")
            return Status.SUCCESS
        except KeyboardInterrupt:
            self.global_blackboard.set("chassis_status", ChargePhase.FAILED.value)
            self.terminate(Status.INVALID)
            raise
        except Exception as exc:
            self.global_blackboard.set("chassis_status", ChargePhase.FAILED.value)
            self.feedback_message = f"底盘回充执行失败: {exc}"
            return Status.FAILURE

    def terminate(self, new_status: Status) -> None:
        if self._skill is None or self._skill.is_finished():
            return
        self.global_blackboard.set("chassis_status", ChargePhase.FAILED.value)
        try:
            closed = self._skill.cancel()
            if not closed.success:
                self.feedback_message = f"{self.feedback_message}。{closed.message}"
        except Exception as exc:
            self.feedback_message = f"{self.feedback_message}。取消底盘回充失败: {exc}"


charge_chassis = ChargeChassis

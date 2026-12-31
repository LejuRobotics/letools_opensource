"""获取底盘电量并将百分比写入黑板。"""

from typing import Optional

from py_trees.common import Access, Status

from core.common.logger import get_logger
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import as_bool_param, is_dry_run, read_node_param
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.state.get_chassis_battery import GetChassisBatteryParams, GetChassisBatterySkill

logger = get_logger(__name__)


@define_manifest(
    label="获取底盘电量",
    category=["state", "chassis"],
    tree_type="studio_smoke",
    description="读取本次查询开始后的首帧有效底盘电量，输出 0 到 100 的百分比。",
    params=[
        {"name": "enable", "type": "bool", "default": True, "description": "关闭时跳过并清空电量"},
        {"name": "timeout", "type": "float", "default": 10.0, "description": "等待新电量反馈的最长秒数"},
    ],
    outputs=[{"name": "chassis_battery", "type": "float", "default_key": "chassis_battery"}],
)
class GetChassisBattery(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[GetChassisBatterySkill] = None

    def initialise(self) -> None:
        self._skill = None
        self._status = Status.FAILURE
        try:
            self.global_blackboard.register_key(key="chassis_battery", access=Access.WRITE)
            self.global_blackboard.set("chassis_battery", None)
            if is_dry_run() or not as_bool_param(read_node_param(self, "enable", True), "enable"):
                self.feedback_message = "已跳过底盘电量查询"
                self._status = Status.SUCCESS
                return
            params = GetChassisBatteryParams(timeout=read_node_param(self, "timeout", 10.0))
            skill = GetChassisBatterySkill(get_shared_hardware())
            result = skill.initialize(params)
            if not result.success:
                self.feedback_message = result.message
                return
            self._skill = skill
            self.feedback_message = "等待新的底盘电量反馈"
        except Exception as exc:
            self.feedback_message = f"底盘电量查询初始化失败: {exc}"

    def update(self) -> Status:
        if self._skill is None:
            return self._status
        try:
            result = self._skill.execute()
            self.feedback_message = result.message
            if not result.success:
                return Status.FAILURE
            if not self._skill.is_finished():
                return Status.RUNNING
            self.global_blackboard.set("chassis_battery", result.data["chassis_battery"])
            logger.info("[%s] %s", self.label, result.message)
            return Status.SUCCESS
        except Exception as exc:
            self.feedback_message = f"底盘电量查询失败: {exc}"
            return Status.FAILURE


get_chassis_battery = GetChassisBattery

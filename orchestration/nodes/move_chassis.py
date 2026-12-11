"""通过原生导航移动底盘并等待到达。"""

import json
import math
from typing import Dict, Optional

from py_trees.common import Access, Status

from core.domain.chassis_options import MoveToTargetOptions
from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import as_bool_param, is_dry_run, read_node_param, read_output_key
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.manifest_decorators import define_manifest
from skills.motion.move_chassis import MoveChassisParams, MoveChassisSkill


@define_manifest(
    label="移动底盘并等待到达",
    category=["motion", "chassis", "navigation"],
    tree_type="studio_smoke",
    description="确认或切换到导航模式，提交相对或地图目标，轮询到达。",
    params=[
        {"name": "enable", "type": "bool", "default": True,
         "description": "为 False 时跳过导航并返回成功"},
        {"name": "mode", "type": "string", "default": "relative", "options": ["relative", "map"],
         "description": "relative 为本体相对，map 为地图绝对"},
        {"name": "x", "type": "float", "required": True, "description": "x 坐标或位移，单位米"},
        {"name": "y", "type": "float", "required": True, "description": "y 坐标或位移，单位米"},
        {"name": "theta", "type": "float", "required": True, "description": "偏航角或偏航角增量，单位为度（deg）"},
        {"name": "options", "type": "json", "default": {},
         "description": "原生导航选项，默认启用避障"},
        {"name": "timeout", "type": "float", "default": 60.0,
         "description": "等待到达的总超时时间，单位秒"},
        {"name": "poll_interval", "type": "float", "default": 0.2,
         "description": "到达查询间隔，单位秒"},
        {"name": "auto_switch_navigation", "type": "bool", "default": True,
         "description": "处于外部控制时是否自动切换到导航模式"},
        {"name": "stop_on_terminate", "type": "bool", "default": True,
         "description": "失败、超时或中止时是否停止在途任务"},
        {"name": "task_id_output_key", "type": "string", "default": "chassis_task_id",
         "description": "原生导航任务 ID 写入的黑板键"},
        {"name": "arrived_output_key", "type": "string", "default": "chassis_arrived",
         "description": "导航到达状态写入的黑板键"},
    ],
    outputs=[
        {"name": "task_id", "type": "string", "default_key": "chassis_task_id"},
        {"name": "arrived", "type": "bool", "default_key": "chassis_arrived"},
    ],
)
class MoveChassis(BaseAction):
    def __init__(self, name: str, label: str, namespace: Optional[str], params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[MoveChassisSkill] = None
        self._result: Optional[Result] = None
        self._output_keys: Dict[str, str] = {}

    def initialise(self) -> None:
        self._skill = None
        self._result = None
        self._output_keys = {}
        try:
            if not as_bool_param(read_node_param(self, "enable", True), "enable"):
                self._result = Result.ok("已跳过底盘导航")
                return
            task_key = read_output_key(self, "task_id_output_key", "chassis_task_id")
            arrived_key = read_output_key(self, "arrived_output_key", "chassis_arrived")
            if task_key == arrived_key:
                raise ValueError("任务 ID 和到达状态必须使用不同的黑板键")
            if is_dry_run():
                self._result = Result.ok("dry-run move_chassis")
                return

            # 先读取输入，允许 READ_BOARD 指向本节点上一次的输出。
            self._output_keys = {"task_id": task_key, "arrived": arrived_key}
            try:
                params = self._skill_params()
            finally:
                for key in self._output_keys.values():
                    self.global_blackboard.register_key(key=key, access=Access.WRITE)
                    self.global_blackboard.set(key, None)

            skill = MoveChassisSkill(get_shared_hardware())
            result = skill.initialize(params)
            if result.success:
                self._skill = skill
            else:
                self._result = result
        except Exception as exc:
            self._result = Result.fail(f"MoveChassis 初始化失败: {exc}")

    def update(self) -> Status:
        if self._result is None:
            if self._skill is None:
                self._result = Result.fail("MoveChassis 尚未初始化")
            else:
                try:
                    result = self._skill.execute()
                    self.feedback_message = result.message
                    if result.success and isinstance(result.data, dict):
                        for field, key in self._output_keys.items():
                            if field in result.data:
                                self.global_blackboard.set(key, result.data[field])
                    if result.success and not self._skill.is_finished():
                        return Status.RUNNING
                    self._result = result
                except Exception as exc:
                    self._result = Result.fail(f"MoveChassis 执行失败: {exc}")

        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def terminate(self, new_status: Status) -> None:
        if self._skill is None or new_status == Status.SUCCESS or self._skill.is_finished():
            return
        try:
            cancelled = self._skill.cancel()
            self.feedback_message = f"{self.feedback_message}。{cancelled.message}"
        except Exception as exc:
            self.feedback_message = f"{self.feedback_message}。取消 MoveChassis 失败: {exc}"

    def _skill_params(self) -> MoveChassisParams:
        return MoveChassisParams(
            mode=read_node_param(self, "mode", "relative"),
            x=read_node_param(self, "x"),
            y=read_node_param(self, "y"),
            theta=read_node_param(self, "theta"),
            options=self._options(),
            timeout=read_node_param(self, "timeout", 60.0),
            poll_interval=read_node_param(self, "poll_interval", 0.2),
            auto_switch_navigation=as_bool_param(
                read_node_param(self, "auto_switch_navigation", True), "auto_switch_navigation"
            ),
            stop_on_terminate=as_bool_param(
                read_node_param(self, "stop_on_terminate", True), "stop_on_terminate"
            ),
        )

    def _options(self) -> MoveToTargetOptions:
        defaults = vars(MoveToTargetOptions(
            avoid_enabled=True, linear_velocity=0.08, angular_velocity=0.15,
            position_threshold=0.03, angle_threshold=0.08,
        ))
        raw = read_node_param(self, "options")
        if raw is None:
            # 工厂会展平静态 JSON 对象，例如 options.linear_velocity。
            raw = {key[len("options."):]: value for key, value in self.params.items()
                   if key.startswith("options.")}
        elif isinstance(raw, str):
            raw = json.loads(raw)
        if isinstance(raw, MoveToTargetOptions):
            raw = vars(raw)
        if not isinstance(raw, dict) or raw.keys() - defaults.keys():
            raise ValueError("options 必须是原生导航选项对象")

        values = defaults.copy()
        for name, value in raw.items():
            if isinstance(defaults[name], bool):
                values[name] = as_bool_param(value, name)
            else:
                if isinstance(value, bool):
                    raise ValueError(f"options.{name} 必须为有限数")
                number = float(value)
                if not math.isfinite(number) or number < 0 or (number == 0 and name != "avoid_distance"):
                    raise ValueError(f"options.{name} 超出允许范围")
                values[name] = number
        return MoveToTargetOptions(**values)


move_chassis = MoveChassis

"""躯干与手臂组合节点，可将规划时长写入黑板。"""

import json
import math
import os
from typing import Any, Optional

from py_trees.common import Access, Status

from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.blackboard_path import read_blackboard_path
from orchestration.utils.manifest_decorators import define_manifest
from skills.atomic.refactored_sdk.timed_multi_command import TimedMultiCommandParams, TimedMultiCommandSkill


@define_manifest(
    label="定时躯干与手臂组合目标", category=["motion", "timed_cmd"], tree_type="studio_smoke",
    description="一次提交一个躯干目标（2/3）和至少一侧手臂目标（左 4/6/8，右 5/7/9），双侧末端位姿须使用同一坐标系。",
    params=[
        {"name": "commands", "type": "json", "required": True,
         "description": "非空列表，各项包含 planner_index、cmd_vec（m/deg）及可选 desire_time（秒）"},
        {"name": "desire_time", "type": "float", "description": "指令未指定时使用的期望时长（秒）"},
        {"name": "is_sync", "type": "bool", "default": True, "description": "同步各规划器的规划时长"},
        {"name": "wait_for_duration", "type": "bool", "default": True,
         "description": "指令受理后等待规划时长结束，期间节点保持 RUNNING"},
        {"name": "prepare_arm_control", "type": "bool", "default": True,
         "description": "先请求手臂模式2，失败时停止提交；切换前须确认控制器残留目标"},
        {"name": "focus_ee", "type": "bool", "description": "可选，提交前设置末端解算焦点"},
        {"name": "focus_z", "type": "bool", "description": "可选，提交前设置 Z 焦点"},
        {"name": "actual_time_output_key", "type": "string",
         "description": "可选规划时长输出键，缺字段时取本组最长请求时长"},
    ],
    inputs=[], outputs=[],
)
class TimedMultiCommand(BaseAction):
    def __init__(self, name: str, label: str, namespace: str, params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[TimedMultiCommandSkill] = None
        self._result: Optional[Result] = None
        self._dry_run = False
        self._actual_time_output_key: Optional[str] = None

    def initialise(self) -> None:
        self._skill = None
        self._result = None
        self._actual_time_output_key = None
        self._dry_run = os.environ.get("STUDIO_DRY_RUN", "").lower() in ("1", "true", "yes")
        try:
            output_key = self.params.get("actual_time_output_key")
            if output_key is not None:
                if not isinstance(output_key, str) or not output_key.strip():
                    raise ValueError("actual_time_output_key 必须为非空字符串")
                self._actual_time_output_key = output_key.strip()
                self.global_blackboard.register_key(key=self._actual_time_output_key, access=Access.WRITE)
                self.global_blackboard.set(self._actual_time_output_key, None)
            params = TimedMultiCommandParams(
                commands=self._param("commands"),
                desire_time=self._param("desire_time"),
                is_sync=self._param("is_sync", True),
                wait_for_duration=self._param("wait_for_duration", True),
                prepare_arm_control=self._param("prepare_arm_control", True),
                focus_ee=self._param("focus_ee"),
                focus_z=self._param("focus_z"),
            )
            self._skill = TimedMultiCommandSkill(hardware=None)
            initialized = self._skill.initialize(params)
            if not initialized.success:
                self._result = initialized
            elif not self._dry_run:
                self._skill.hardware = get_shared_hardware()
        except Exception as exc:
            self._result = Result.fail(f"TimedMultiCommand 初始化失败: {exc}")

    def update(self) -> Status:
        if self._result is None:
            if self._skill is None:
                self._result = Result.fail("TimedMultiCommand 未初始化")
            elif self._dry_run:
                self._result = Result.ok("dry-run timed_multi_command")
            else:
                result = self._skill.execute()
                if result.success and not self._skill.is_finished():
                    self.feedback_message = "组合动作已受理，等待规划时长结束"
                    return Status.RUNNING
                self._result = result
            if self._result.success and self._actual_time_output_key:
                self._write_actual_time(self._result, self._skill.requested_duration)
        self.feedback_message = self._result.message
        return Status.SUCCESS if self._result.success else Status.FAILURE

    def terminate(self, new_status: Status) -> None:
        if (new_status == Status.INVALID and self.status == Status.RUNNING
                and self._skill is not None and not self._skill.is_finished()):
            self.feedback_message = self._skill.cancel().message

    def _write_actual_time(self, result: Result, fallback: Optional[float]) -> None:
        data = result.data if isinstance(result.data, dict) else {}
        duration = data.get("actual_time", fallback)
        try:
            if isinstance(duration, bool):
                raise ValueError("actual_time 不能为bool")
            duration = float(duration)
            if not math.isfinite(duration) or duration < 0:
                raise ValueError("actual_time 必须为非负有限秒数")
            self.global_blackboard.set(self._actual_time_output_key, duration)
        except (TypeError, ValueError, OverflowError) as exc:
            self._result = Result.fail(f"TimedMultiCommand 规划时长无效: {exc}")

    def _param(self, key: str, default: Any = None) -> Any:
        board_key = self.params.get(key + "__board_key")
        if board_key:
            value = read_blackboard_path(self.global_blackboard, board_key)
        else:
            value = self.params.get(key, default)
        return json.loads(value) if isinstance(value, str) else value

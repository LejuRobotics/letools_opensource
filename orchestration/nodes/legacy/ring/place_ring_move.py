# -*- coding: utf-8 -*-
"""PlaceRingMove：放置圆环薄节点 → place_ring Skill。

薄节点职责：
  - 参数解析（board JSON dict → PlaceRingParams dataclass）
  - py_trees 生命周期（initialise / update / terminate）
  - 委托 PlaceRingSkill 执行全部业务逻辑
"""

import os
import sys

from py_trees.common import Status

from orchestration.nodes.base_node import BaseAction
from orchestration.shared_hardware import get_shared_hardware
from skills.legacy.manipulation.place_ring import (
    PlaceRingParams,
    PlaceRingSkill,
)

_DRY_RUN = os.environ.get("STUDIO_DRY_RUN", "").lower() in ("1", "true", "yes")


class PlaceRingMove(BaseAction):
    """薄节点：参数解析 + py_trees 生命周期 → PlaceRingSkill。"""

    def __init__(self, name, label, namespace, params):
        super().__init__(name, label, namespace, params)
        self._skill = None
        self._init_result = None
        self._real_stage = None
        self._backend_error = None

    def initialise(self):
        self._real_stage = None
        self._backend_error = None
        backend = str(self.params.get("place_backend", "standard")).strip().lower()
        if backend not in ("standard", "real_ring"):
            self._backend_error = "Unsupported place_backend: " + backend
            self.feedback_message = self._backend_error
            return
        if _DRY_RUN:
            self.feedback_message = "dry-run place_ring_move"
            self._skill = None
            self._init_result = None
            return

        if backend == "real_ring":
            try:
                from orchestration.nodes.legacy.ring.real_ring_runtime import RealStage
                self._real_stage = RealStage("place")
                self._real_stage.start()
            except Exception as exc:
                self._backend_error = str(exc)
                self.feedback_message = self._backend_error
            return

        # A standard place following real-ring carry must release that
        # explicit session after its carry result has been verified.
        runtime = sys.modules.get("orchestration.nodes.legacy.ring.real_ring_runtime")
        if runtime is not None:
            try:
                runtime.handoff_to_standard_place()
            except Exception as exc:
                self._backend_error = str(exc)
                self.feedback_message = self._backend_error
                runtime.reset_session()
                return

        try:
            hw = get_shared_hardware()
        except Exception:
            hw = None

        pitch_offset = self.params.get("retreat_pitch_offset_deg")
        skill_params = PlaceRingParams(
            place_target_x=float(self.params.get("place_target_x", 0.7)),
            place_target_y=float(self.params.get("place_target_y", -0.3)),
            place_target_z=float(self.params.get("place_target_z", 1.05)),
            gripper_pre_position=float(self.params.get("gripper_pre_position", 50)),
            retreat_distance=float(self.params.get("retreat_distance", 0.30)),
            retreat_time=float(self.params.get("retreat_time", 9.5)),
            retreat_pitch_offset_deg=float(pitch_offset) if pitch_offset is not None else None,
            retreat_orientation_tolerance_deg=float(self.params.get("retreat_orientation_tolerance_deg", 5.0)),
            return_joint_stages=self.params.get("return_joint_stages"),
            return_left_joint_degrees=self.params.get("return_left_joint_degrees"),
            return_match_left=self.params.get("return_match_left", False),
            return_sync=self.params.get("return_sync", False),
            return_time=float(self.params.get("return_time", 4.0)),
            return_max_forward=float(self.params.get("return_max_forward", 0.45)),
            timeout=float(self.params.get("timeout", 60.0)),
        )
        self._skill = PlaceRingSkill(hardware=hw)
        self._init_result = self._skill.initialize(skill_params)
        if not self._init_result.success:
            self.feedback_message = self._init_result.message or "init failed"

    def update(self):
        if self._backend_error:
            return Status.FAILURE
        if _DRY_RUN:
            return Status.SUCCESS

        if self._real_stage is not None:
            state = self._real_stage.update()
            if state == "failure":
                self.feedback_message = self._real_stage.error or "real place failed"
            return {"running": Status.RUNNING, "success": Status.SUCCESS,
                    "failure": Status.FAILURE}[state]

        if self._skill is None:
            return Status.FAILURE

        if not self._init_result or not self._init_result.success:
            self.feedback_message = (
                self._init_result.message if self._init_result else "init failed"
            )
            return Status.FAILURE

        if self._skill.is_finished():
            return Status.SUCCESS if self._skill._success else Status.FAILURE

        result = self._skill.execute()
        if not result.success:
            self.feedback_message = result.message or "execute failed"
            return Status.FAILURE

        return Status.RUNNING

    def terminate(self, new_status):
        if self._real_stage is not None:
            self._real_stage.terminate(new_status == Status.SUCCESS)
            self._real_stage = None
        elif new_status != Status.SUCCESS:
            runtime = sys.modules.get("orchestration.nodes.legacy.ring.real_ring_runtime")
            if runtime is not None:
                runtime.reset_session()
        if self._skill is not None:
            try:
                self._skill.cancel()
            except Exception:
                pass
        self._skill = None

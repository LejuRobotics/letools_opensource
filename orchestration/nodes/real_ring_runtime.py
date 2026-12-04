"""Behavior-tree entry point for the optional real-ring runtime."""
from importlib import import_module
import os
import sys
import threading
from types import ModuleType
from typing import Any, Iterator

from py_trees.behaviour import Behaviour
from py_trees.common import Access, Status

from core.common.logger import get_logger
from orchestration.nodes.base_node import BaseAction

_MODULE = "LeTools-Learning.tools.ring_real.stage_skill"
logger = get_logger(__name__)
_ROUND_COMPLETE = "real_ring_rounds_complete"


def get_runtime() -> ModuleType:
    try:
        return import_module(_MODULE)
    except ModuleNotFoundError as exc:
        if exc.name and (_MODULE == exc.name or _MODULE.startswith(exc.name + ".")):
            raise ImportError("缺少圆环执行文件，请先应用配套 Learning 补丁") from exc
        raise


def __getattr__(name: str) -> Any:
    # Earlier callers import RealStage and the session helpers from this bridge.
    if name.startswith("_"):
        raise AttributeError(name)
    return getattr(get_runtime(), name)


def reset_session() -> None:
    if _MODULE in sys.modules:
        sys.modules[_MODULE].reset_session()


def handoff_to_standard_place() -> None:
    if _MODULE in sys.modules:
        sys.modules[_MODULE].handoff_to_standard_place()


class RealRingRuntime(BaseAction):
    """Adapt a circular-task run to the behavior-tree tick and stop lifecycle."""

    def __init__(self, name: str, label: str, namespace: str, params: Any) -> None:
        super().__init__(label, label, namespace, params)
        self.stage = params.get("stage", "legacy")
        self._owner = None
        self._is_phase = self.stage not in ("legacy", "session")
        if self._is_phase:
            if self.stage not in ("prepare", "grasp", "carry", "place", "return"):
                raise ValueError("未知圆环阶段: %s" % self.stage)
            return
        if self.stage == "session":
            self.global_blackboard.register_key(key=_ROUND_COMPLETE, access=Access.WRITE)
        self._bound = False
        self._armed = False
        self.round_count = params.get("rounds")
        if type(self.round_count) is not int or self.round_count < 1:
            raise ValueError("真机圆环轮数必须为正整数")
        self.iterations = 0
        self._dry_run = os.environ.get("STUDIO_DRY_RUN", "").lower() in ("1", "true", "yes")
        self._runner = None
        self._tick_lock = threading.Lock()
        self._stop_requested = threading.Event()

    def tick(self) -> Iterator[Behaviour]:
        if self._is_phase:
            yield from super().tick()
            return
        with self._tick_lock:
            if self.status not in (Status.SUCCESS, Status.FAILURE):
                try:
                    state = self.update()
                    if self._stop_requested.is_set():
                        state = Status.FAILURE
                    if state == Status.RUNNING:
                        self.status = state
                    else:
                        self._finish(state)
                except Exception as exc:
                    self.feedback_message = str(exc)
                    self._finish(Status.FAILURE)
        yield self

    def update(self) -> Status:
        if self._is_phase:
            if self._owner is None:
                self.feedback_message = "圆环阶段缺少会话监督节点"
                return Status.FAILURE
            return self._owner.tick_stage(self)
        if self._stop_requested.is_set():
            return Status.FAILURE
        if self.stage == "session":
            if not self._bound:
                # Bind only leaves in this tree; a concurrent tree owns a separate runner.
                for leaf in self.parent.iterate():
                    if isinstance(leaf, RealRingRuntime) and leaf is not self:
                        leaf._owner = self
                self._bound = True
                self.global_blackboard.set(_ROUND_COMPLETE, False)
                return Status.RUNNING
            # Expose a running, cancellable owner for one tick before starting a worker.
            self._armed = True
            return Status.SUCCESS if self.iterations == self.round_count else Status.RUNNING
        if self._dry_run:
            self.iterations += 1
            logger.info("RING LOOP: 干跑已完成 %d/%d 轮", self.iterations, self.round_count)
            return Status.SUCCESS if self.iterations == self.round_count else Status.RUNNING
        if self._runner is None:
            self._runner = get_runtime().RingRounds(self.round_count)
        if self._stop_requested.is_set():
            return Status.FAILURE
        state = self._runner.update()
        self.iterations = self._runner.iterations
        self.feedback_message = self._runner.error or ""
        return {"running": Status.RUNNING, "success": Status.SUCCESS, "failure": Status.FAILURE}[state]

    def tick_stage(self, node: "RealRingRuntime") -> Status:
        with self._tick_lock:
            if self._stop_requested.is_set() or self.status != Status.RUNNING:
                return Status.FAILURE
            if not self._armed:
                return Status.RUNNING
            try:
                if self._dry_run:
                    state = "success"
                    if node.stage == "return":
                        self.iterations += 1
                else:
                    if self._runner is None:
                        self._runner = get_runtime().RingRounds(self.round_count)
                    if self._stop_requested.is_set():
                        return Status.FAILURE
                    state = self._runner.update_stage(node.stage)
                    self.iterations = self._runner.iterations
                    node.feedback_message = self._runner.error or ""
                    if state == "failure":
                        self.feedback_message = node.feedback_message
                if self._stop_requested.is_set():
                    return Status.FAILURE
                if state == "success" and node.stage == "return":
                    logger.info("圆环行为树已完成 %d/%d 轮", self.iterations, self.round_count)
                    self.global_blackboard.set(_ROUND_COMPLETE, self.iterations == self.round_count)
                return {"running": Status.RUNNING, "success": Status.SUCCESS, "failure": Status.FAILURE}[state]
            except Exception as exc:
                self.feedback_message = node.feedback_message = "第%d轮 / %s / %s" % (
                    self.iterations + 1, node.stage, exc)
                return Status.FAILURE

    def _finish(self, status: Status) -> None:
        if status == Status.FAILURE and not self.feedback_message:
            self.feedback_message = "圆环任务已中止"
        try:
            if self._runner is not None:
                self._runner.terminate(status == Status.SUCCESS)
        except Exception as exc:
            status = Status.FAILURE
            if not self.feedback_message or str(exc) not in self.feedback_message:
                self.feedback_message = "；".join(filter(None, (
                    self.feedback_message, "圆环停止或清理未确认: %s" % exc)))
            logger.exception(self.feedback_message)
        self.status = status
        if status == Status.FAILURE and self.stage == "session" and self.parent is not None:
            # The standard entry point displays the root Parallel's feedback.
            self.parent.feedback_message = self.feedback_message

    def stop(self, new_status: Status) -> None:
        if self._is_phase:
            super().stop(new_status)
            return
        # Signal the native worker before waiting for a concurrent tick to return.
        if new_status != Status.SUCCESS and self.status not in (Status.SUCCESS, Status.FAILURE):
            self._stop_requested.set()
            runner = self._runner
            if runner is not None:
                runner.interrupt()
        with self._tick_lock:
            if self.status not in (Status.SUCCESS, Status.FAILURE):
                self._finish(Status.SUCCESS if new_status == Status.SUCCESS else Status.FAILURE)

# kuavo_application_framework/skills/skill_base.py

import math
import time
from dataclasses import replace
from threading import Lock
from typing import Optional
from core.interfaces.i_skill import ISkill
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.common.logger import get_logger

logger = get_logger("skills.base.skill_base")

class SkillBase(ISkill):
    """
    技能通用基类。
    提供了超时监控、日志记录和异常处理的默认实现。
    具体的原子技能应继承此类。
    """
    
    def __init__(self, name: str):
        self._name = name
        self._start_time = 0
        self._params: SkillParams = None

    @property
    def name(self) -> str:
        return self._name

    def initialize(self, params: SkillParams) -> Result:
        self._params = params
        self._start_time = time.time()
        logger.debug(f"Skill [{self.name}] initialized.")
        return self.on_initialize(params)

    def execute(self) -> Result:
        # 1. 超时检查
        if time.time() - self._start_time > self._params.timeout:
            logger.error(f"Skill [{self.name}] timed out.")
            return Result.fail("Timeout")
        
        # 2. 执行具体逻辑
        try:
            return self.on_execute()
        except Exception as e:
            logger.exception(f"Skill [{self.name}] execution error: {e}")
            return Result.fail(str(e))

    def cancel(self) -> Result:
        logger.warning(f"Skill [{self.name}] cancelled.")
        return self.on_cancel()

    def is_finished(self) -> bool:
        return self.on_is_finished()

    # --- 子类需要实现的钩子方法 ---
    def on_initialize(self, params: SkillParams) -> Result:
        return Result.ok()

    def on_execute(self) -> Result:
        raise NotImplementedError

    def on_cancel(self) -> Result:
        return Result.ok()

    def on_is_finished(self) -> bool:
        return False


class SingleCallSkill(SkillBase):
    """每次成功初始化后执行一次，并缓存成功或失败的结果。"""

    def __init__(self, name: str) -> None:
        super().__init__(name)
        self._lock = Lock()
        self._ready = False
        self._result: Optional[Result] = None

    def initialize(self, params: SkillParams) -> Result:
        with self._lock:
            self._ready = False
            self._result = None
            if not isinstance(params, SkillParams):
                return Result.fail("参数必须为 SkillParams")
            timeout = self._nonnegative_timeout(params.timeout)
            if timeout is None:
                return Result.fail("timeout 必须为非负有限数")
            result = super().initialize(replace(params, timeout=timeout))
            self._ready = result.success
            return result

    def execute(self) -> Result:
        with self._lock:
            if not self._ready:
                return Result.fail(f"{self.name} 未成功初始化")
            if self._result is None:
                self._result = super().execute()
            return self._result

    def on_is_finished(self) -> bool:
        return self._result is not None

    @staticmethod
    def _nonnegative_timeout(value: float) -> Optional[float]:
        if isinstance(value, bool):
            return None
        try:
            timeout = float(value)
        except (TypeError, ValueError, OverflowError):
            return None
        return timeout if math.isfinite(timeout) and timeout >= 0 else None

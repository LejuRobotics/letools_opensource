import time
from dataclasses import dataclass

from core.common.logger import get_logger
from core.domain.enums import FrameType
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.interfaces.i_hardware import IHardware
from skills.skill_base import SkillBase

logger = get_logger("skills.atomic.motion.chassis_velocity.skill")


@dataclass
class ChassisVelocityParams(SkillParams):
    """底盘短动参数（锁定值见 PHASE1 §2.5）。"""

    skill_name: str = "chassis_velocity"
    vx: float = 0.3
    vy: float = 0.0
    vyaw: float = 0.0
    duration_sec: float = 3.0
    frame: FrameType = FrameType.LOCAL
    timeout: float = 30.0


class ChassisVelocitySkill(SkillBase):
    """底盘短动：send_base_velocity → 等待 duration → 零速。"""

    def __init__(self, hardware: IHardware):
        super().__init__(name="chassis_velocity")
        self.hardware = hardware
        self.params: ChassisVelocityParams = None
        self._phase = "idle"
        self._move_start = 0.0

    def on_initialize(self, params: ChassisVelocityParams) -> Result:
        if not isinstance(params, ChassisVelocityParams):
            return Result.fail("Invalid parameters for ChassisVelocitySkill")
        self.params = params
        self._phase = "moving"
        self._move_start = time.time()
        result = self.hardware.send_base_velocity(
            self.params.vx,
            self.params.vy,
            self.params.vyaw,
            self.params.frame,
        )
        if not result.success:
            self._phase = "failed"
            return result
        logger.info(
            "chassis_velocity: start vx=%.3f vy=%.3f vyaw=%.3f duration=%.1fs",
            self.params.vx,
            self.params.vy,
            self.params.vyaw,
            self.params.duration_sec,
        )
        return Result.ok()

    def on_execute(self) -> Result:
        if self._phase == "failed":
            return Result.fail("Chassis velocity start failed")

        if self._phase == "moving":
            elapsed = time.time() - self._move_start
            if elapsed < self.params.duration_sec:
                self.hardware.send_base_velocity(
                    self.params.vx,
                    self.params.vy,
                    self.params.vyaw,
                    self.params.frame,
                )
                return Result.ok()
            self._phase = "stopping"

        if self._phase == "stopping":
            result = self.hardware.send_base_velocity(
                0.0, 0.0, 0.0, self.params.frame
            )
            if not result.success:
                self._phase = "failed"
                return result
            logger.info("chassis_velocity: zero velocity sent")
            self._phase = "done"
            return Result.ok()

        return Result.ok()

    def on_cancel(self) -> Result:
        if self.params is not None:
            self.hardware.send_base_velocity(0.0, 0.0, 0.0, self.params.frame)
        self._phase = "done"
        return Result.ok("ChassisVelocitySkill cancelled")

    def on_is_finished(self) -> bool:
        return self._phase in ("done", "failed")

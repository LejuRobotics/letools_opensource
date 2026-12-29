"""在连续相机帧中定位指定的 AprilTag，将判稳结果写入黑板和通用日志。"""

import json
import time
from typing import Any, Optional

from py_trees.common import Access, Status

from core.common.logger import get_logger
from core.domain.perception import TagPoseDeg
from core.domain.result import Result
from orchestration.nodes.base_node import BaseAction
from orchestration.nodes.utils.blackboard import is_dry_run
from orchestration.shared_hardware import get_shared_hardware
from orchestration.utils.blackboard_path import read_blackboard_path
from orchestration.utils.manifest_decorators import define_manifest
from skills.perception.detect_tag import DEFAULT_CONFIG_PATH, DetectTagParams, DetectTagSkill


logger = get_logger(__name__)


def _format_pose(pose: Optional[TagPoseDeg]) -> str:
    if pose is None:
        return "N/A"
    return "[" + ", ".join(f"{value:.6f}" for value in pose) + "]"


# Studio 用 ast.literal_eval 读取清单，默认值须写成与 DetectTagParams 一致的字面量。
@define_manifest(
    label="检测并判稳 AprilTag",
    category=["perception", "apriltag"],
    tree_type="studio_smoke",
    description="按拍摄时间转换到目标坐标系，过滤越界位姿并判稳全部标签。仿真可显式启用超时注入。",
    params=[
        {"name": "camera_name", "type": "string", "required": True,
         "description": "camera_config.yaml 中相机的绝对命名空间，如 /cam_h。"},
        {"name": "tag_id", "type": "intArr", "required": True,
         "description": "目标 ID 非空列表，如 [1] 或 [2, 1]。每个 ID 须在 standalone_tags 中配置边长。"},
        {"name": "stable_frames", "type": "int", "default": 3,
         "description": "所有标签同时判稳所需的连续帧数。设为 1 时一帧内全部有效即可成功。"},
        {"name": "position_tolerance_m", "type": "float", "default": 0.005,
         "description": "窗口内任意两帧在目标系下允许的位置距离（米）。"},
        {"name": "target_frame", "type": "string", "required": True,
         "description": "输出位姿的 TF 坐标系，如 base_link。"},
        {"name": "xyz_min_m", "type": "floatArr", "default": None,
         "description": "可选。目标坐标系中标签中心的 [x, y, z] 下限（米），含边界。"},
        {"name": "xyz_max_m", "type": "floatArr", "default": None,
         "description": "可选。目标坐标系中标签中心的 [x, y, z] 上限（米），含边界。"},
        {"name": "orientation_tolerance_deg", "type": "float", "default": None,
         "description": "可选。窗口内任意两帧允许的旋转夹角（度）。"},
        {"name": "timeout", "type": "float", "default": 10.0,
         "description": "连续未收到所有目标同帧有效位姿的最长等待秒数。"},
        {"name": "max_frame_age_sec", "type": "float", "default": None,
         "description": "可选。RGB 采集时间距 ROS 当前时间的最大允许秒数，解码、判稳和写黑板前检查。"},
        {"name": "require_fresh_tag", "type": "bool", "default": False,
         "description": "只允许本轮启动后采集的帧参与判稳。"},
        {"name": "use_virtual_tag", "type": "bool", "default": False,
         "description": "仅用于仿真。跳过相机并直接使用虚拟目标，真机请保持关闭。"},
        {"name": "fallback_to_virtual", "type": "bool", "default": False,
         "description": "仅用于仿真和调试。超时后注入整组虚拟目标并返回成功，真机请保持关闭。"},
        {"name": "virtual_tag_poses", "type": "json", "default": None,
         "description": "按 ID 映射到 target_frame 下的 [x,y,z,yaw,pitch,roll]（m/deg）。单目标也可直接传六元素列表。"},
        {"name": "config_path", "type": "string", "default": "config/apriltag_config.yaml",
         "description": "提供标签家族、ID、实测边长和 TF 等待时间的 YAML 配置。"},
        {"name": "output_key", "type": "string", "default": "detect_tag",
         "description": "标签及其位姿（m/deg）写入的黑板键。"},
        {"name": "xyz_output_key", "type": "string", "default": "",
         "description": "单目标可额外写入目标系 [x,y,z]（m）。为空时不写入。"},
    ],
    inputs=[],
    outputs=[{"name": "detect_tag", "type": "list[TagDetection]",
              "description": "按 tag_id 顺序返回标签。位姿为 [x,y,z,yaw,pitch,roll]（m/deg）。is_virtual=True 时只有目标系位姿。"}],
)
class DetectTag(BaseAction):
    def __init__(self, name: str, label: str, namespace: str, params: dict) -> None:
        super().__init__(name, label, namespace, params)
        self._skill: Optional[DetectTagSkill] = None
        self._active_params: Optional[DetectTagParams] = None
        self._start_pending = False
        self._start_result = Result.fail("detect_tag 尚未初始化")
        self._output_key = "detect_tag"
        self._xyz_output_key = ""
        self._require_fresh = False
        self._report_at: Optional[float] = None

    def _param(self, name: str, default: Any = None, numeric_type: Optional[type] = None) -> Any:
        board_key = self.params.get(name + "__board_key")
        if board_key:
            try:
                value = read_blackboard_path(self.global_blackboard, board_key)
            except KeyError:
                return default
        else:
            value = self.params.get(name, default)
            if name == "virtual_tag_poses" and value is None:
                # ParamsWrapper 将 CUSTOM 的 ID 映射展开为 virtual_tag_poses.<id>。
                prefix = name + "."
                value = {key[len(prefix):]: pose for key, pose in self.params.items()
                         if key.startswith(prefix)} or None
        if isinstance(value, str):
            value = value.strip()
            if name in ("orientation_tolerance_deg", "xyz_min_m", "xyz_max_m",
                        "virtual_tag_poses", "max_frame_age_sec") and not value:
                return None
            if (name in ("fallback_to_virtual", "use_virtual_tag", "require_fresh_tag")
                    and value.lower() in ("true", "false")):
                return value.lower() == "true"
            if name in ("tag_id", "xyz_min_m", "xyz_max_m", "virtual_tag_poses"):
                try:
                    return json.loads(value)
                except json.JSONDecodeError as exc:
                    if name == "virtual_tag_poses":
                        raise ValueError("virtual_tag_poses 必须是按 ID 配置的 JSON 对象或单目标六元素列表") from exc
                    if name != "tag_id":
                        raise ValueError(f"{name} 必须是 [x, y, z] 数值列表") from exc
                    raise ValueError("tag_id 必须是非空整数列表，如 [1] 或 [2, 1]") from exc
            if numeric_type is not None:
                try:
                    return numeric_type(value)
                except ValueError as exc:
                    raise ValueError(f"{name} 的数值无效: {value!r}") from exc
        return value

    def initialise(self) -> None:
        self._active_params = None
        self._start_pending = False
        self._report_at = None
        if self._skill is not None:
            self._skill.cancel()
            if not self._skill.is_running():
                self._skill = None
        try:
            self._output_key = self._param("output_key", "detect_tag")
            if not isinstance(self._output_key, str) or not self._output_key:
                raise ValueError("output_key 必须为非空字符串")
            self.global_blackboard.register_key(key=self._output_key, access=Access.WRITE)
            self.global_blackboard.set(self._output_key, None)
            self._xyz_output_key = self._param("xyz_output_key", "")
            if (not isinstance(self._xyz_output_key, str)
                    or self._xyz_output_key.lstrip("/") == self._output_key.lstrip("/")):
                raise ValueError("xyz_output_key 必须为字符串且不能与 output_key 相同")
            if self._xyz_output_key:
                self.global_blackboard.register_key(key=self._xyz_output_key, access=Access.WRITE)
                self.global_blackboard.set(self._xyz_output_key, None)
            tag_ids = self._param("tag_id")
            self._require_fresh = self._param("require_fresh_tag", False)
            use_virtual = self._param("use_virtual_tag", False)
            if not isinstance(use_virtual, bool) or not isinstance(self._require_fresh, bool):
                raise ValueError("use_virtual_tag 和 require_fresh_tag 必须为布尔值")
            dry_run = is_dry_run()
            fallback = self._param("fallback_to_virtual", DetectTagParams.fallback_to_virtual)
            # 搬箱干跑时用场景预设的 XYZ 驱动下游计算，普通干跑仍可省略虚拟位姿。
            dry_run_xyz = dry_run and bool(self._xyz_output_key)
            poses = self._param("virtual_tag_poses") if use_virtual or dry_run_xyz or fallback is True else None
            inject = use_virtual or (dry_run_xyz and poses is not None)
            if isinstance(poses, list) and isinstance(tag_ids, list) and len(tag_ids) == 1:
                poses = {str(tag_ids[0]): poses}
            params = DetectTagParams(
                camera_name=self._param("camera_name"),
                tag_id=tag_ids,
                stable_frames=self._param("stable_frames", DetectTagParams.stable_frames, int),
                position_tolerance_m=self._param("position_tolerance_m", DetectTagParams.position_tolerance_m, float),
                orientation_tolerance_deg=self._param("orientation_tolerance_deg", numeric_type=float),
                target_frame=self._param("target_frame"),
                xyz_min_m=self._param("xyz_min_m"),
                xyz_max_m=self._param("xyz_max_m"),
                timeout=self._param("timeout", DetectTagParams.timeout, float),
                max_frame_age_sec=self._param("max_frame_age_sec", numeric_type=float),
                fallback_to_virtual=fallback,
                virtual_tag_poses=poses,
                config_path=self._param("config_path", DEFAULT_CONFIG_PATH),
            )
            self._start_result = params.validate(use_virtual_tag=inject)
            if not self._start_result.success:
                return
            if self._xyz_output_key and len(params.tag_id) != 1:
                raise ValueError("xyz_output_key 仅支持一个目标 ID")
            if inject:
                tags = params.virtual_detections(self._start_result.data)
                self._start_result = Result.ok("干跑使用虚拟目标" if dry_run else "直接使用虚拟目标", data=tags)
                self._active_params = params
                return
            if dry_run:
                self._start_result = Result.ok("dry-run 跳过相机检测")
                return
            self._active_params = params
            self._start_pending = True
        except Exception as exc:
            self._start_result = Result.fail(f"detect_tag 初始化失败: {exc}")

    def _start_detection(self, params: DetectTagParams) -> Result:
        try:
            hardware = get_shared_hardware()
            frame_clock = None
            if self._require_fresh:
                import rospy
                frame_clock = rospy.get_time
            self._report_at = time.monotonic() + 1.0
            self._skill = DetectTagSkill(hardware, fresh_frame_clock=frame_clock)
            result = self._skill.initialize(params)
            if not result.success:
                return result
            # ROS 停止服务可在硬件准备或读配置期间取消本轮。
            if self._active_params is not params:
                self._skill.cancel()
                return Result.fail("detect_tag 启动期间已取消")
            return self._skill.start_async()
        except Exception as exc:
            return Result.fail(f"detect_tag 启动失败: {exc}")

    def update(self) -> Status:
        params = self._active_params
        if self._start_pending and params is not None:
            # 上一轮取消时可能仍在等待 TF。跨 tick 等待退出，避免并行读帧或阻塞主线程。
            if self._skill is not None and self._skill.is_running():
                self.feedback_message = "等待上一轮 detect_tag 退出"
                return Status.RUNNING
            self._start_result = self._start_detection(params)
            self._start_pending = False
        self.feedback_message = self._start_result.message
        if not self._start_result.success:
            return Status.FAILURE
        if params is None:
            return Status.SUCCESS
        result = self._start_result if self._start_result.data is not None else self._skill.execute()
        self.feedback_message = result.message
        if not result.success:
            return Status.FAILURE
        # 仅依据本次快照判断，避免读取状态后后台线程恰好完成。
        if result.data is None:
            if self._report_at is not None and time.monotonic() >= self._report_at:
                self._report_at = time.monotonic() + 5.0
                logger.warning("detect_tag [%s] target=%s camera=%s 等待中，%s",
                               self.label, params.tag_id, params.camera_name, result.message)
            return Status.RUNNING
        # 暂停行为树只会停止 tick。后台完成后，结果可能长时间无人读取。
        first = result.data[0]
        if params.max_frame_age_sec is not None and not first.is_virtual:
            try:
                import rospy
                now = rospy.get_time()
            except Exception as exc:
                self.feedback_message = f"写入黑板前无法读取 ROS 时钟: {exc}"
                return Status.FAILURE
            limit = params.max_frame_age_sec
            if not (now > 0 and now <= first.timestamp + limit and first.timestamp <= now + limit):
                self.feedback_message = (f"写入黑板前检测结果已超出图像有效期，"
                                         f"帧龄 {now - first.timestamp:.6f} 秒，上限 {limit:g} 秒")
                return Status.FAILURE
        if self._active_params is not params:
            return Status.INVALID
        self.global_blackboard.set(self._output_key, result.data)
        if self._xyz_output_key:
            self.global_blackboard.set(self._xyz_output_key, list(first.pose_in_world[:3]))
        if first.is_virtual:
            logger.warning(
                "%s camera=%s target_frame=%s is_virtual=True [x,y,z (m), yaw,pitch,roll (deg)] %s",
                result.message, params.camera_name, first.frame_id,
                " | ".join(f"tag_id={tag.tag_id} target_pose={_format_pose(tag.pose_in_world)}"
                           for tag in result.data),
            )
            return Status.SUCCESS
        for tag in result.data:
            logger.info(
                "detect_tag 判稳成功 camera=%s tag_id=%d stamp=%.9f "
                "camera_frame=%s camera_pose=%s target_frame=%s target_pose=%s "
                "[x,y,z (m), yaw,pitch,roll (deg)]",
                params.camera_name, tag.tag_id, tag.timestamp,
                tag.camera_frame_id, _format_pose(tag.pose_in_camera),
                tag.frame_id, _format_pose(tag.pose_in_world),
            )
        return Status.SUCCESS

    def terminate(self, new_status: Status) -> None:
        self._start_pending = False
        if new_status == Status.FAILURE:
            logger.error("detect_tag 检测失败 [%s] target=%s，%s", self.label,
                         self._active_params.tag_id if self._active_params else None, self.feedback_message)
        self._active_params = None
        if new_status == Status.INVALID:
            self._start_result = Result.fail("detect_tag 已取消")
            if self._skill is not None:
                self._skill.cancel()


# BehaviorTreeFactory 按 JSON 里的 name 从模块获取同名对象。
detect_tag = DetectTag

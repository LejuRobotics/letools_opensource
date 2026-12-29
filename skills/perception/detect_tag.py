"""对连续 RGB 帧中的指定 AprilTag 在目标坐标系下判稳。"""

import math
import threading
import time
from copy import deepcopy
from dataclasses import dataclass, field
from functools import lru_cache
from numbers import Real
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Union

import yaml

from core.common.logger import get_logger
from core.domain.camera import ColorFrameBuffer
from core.domain.perception import TagDetection, TagPoseDeg, tag_sizes_for_ids, validate_tag_ids
from core.domain.result import Result
from core.domain.skill_params import SkillParams
from core.domain.transform import quat_angle_deg
from core.interfaces.i_hardware import IHardware
from core.interfaces.i_skill import ISkill


DEFAULT_CONFIG_PATH = str(Path(__file__).resolve().parents[2] / "config" / "apriltag_config.yaml")
_BOUNDS_WARNING_INTERVAL_S = 5.0
_POLL_INTERVAL_S = 0.005  # 缓存无更新时让出 CPU，取消可唤醒等待。
_WAIT_FOR_FRAME = ("NO_NEW_FRAME", "NO_FRAME", "NO_TAG", "TF_UNAVAILABLE", "STALE_FRAME")
logger = get_logger(__name__)


@lru_cache(maxsize=4)
def _parse_config(text: str) -> Dict[str, Any]:
    """按文件内容复用解析结果。调用方须复制后再写入本轮参数。"""
    config = yaml.safe_load(text)
    if not isinstance(config, dict):
        raise ValueError("顶层必须是 YAML 映射")
    return config


@dataclass
class DetectTagParams(SkillParams):
    skill_name: str = "detect_tag"
    timeout: float = 10.0
    camera_name: str = ""
    tag_id: List[int] = field(default_factory=list)
    stable_frames: int = 3
    position_tolerance_m: float = 0.005
    target_frame: str = ""
    orientation_tolerance_deg: Optional[float] = None
    xyz_min_m: Optional[List[float]] = None
    xyz_max_m: Optional[List[float]] = None
    config_path: str = DEFAULT_CONFIG_PATH
    fallback_to_virtual: bool = False
    virtual_tag_poses: Optional[Dict[Union[str, int], List[float]]] = None
    max_frame_age_sec: Optional[float] = None

    def outside_axes(self, xyz: List[float]) -> List[str]:
        """真实和虚拟目标共用 target_frame 下的闭区间限幅。"""
        return [
            axis for i, (axis, value) in enumerate(zip("xyz", xyz))
            if not math.isfinite(value)
            or (self.xyz_min_m is not None and value < self.xyz_min_m[i])
            or (self.xyz_max_m is not None and value > self.xyz_max_m[i])
        ]

    def validate(self, *, use_virtual_tag: bool = False) -> Result:
        """直接使用或超时注入虚拟目标时，校验目标系位姿快照。"""
        if (not isinstance(self.camera_name, str) or not self.camera_name.startswith("/")
                or self.camera_name.endswith("/")):
            return Result.fail("camera_name 必须是配置中的绝对相机命名空间，如 /cam_h")
        if not isinstance(self.target_frame, str) or not self.target_frame.strip().lstrip("/"):
            return Result.fail("target_frame 必须是非空的 TF 坐标系")
        try:
            validate_tag_ids(self.tag_id)
        except ValueError as exc:
            return Result.fail(str(exc))
        if type(self.stable_frames) is not int or self.stable_frames < 1:
            return Result.fail("stable_frames 必须是正整数")
        for name, value in (("position_tolerance_m", self.position_tolerance_m),
                            ("orientation_tolerance_deg", self.orientation_tolerance_deg),
                            ("timeout", self.timeout)):
            if name == "orientation_tolerance_deg" and value is None:
                continue
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                return Result.fail(f"{name} 必须是非负有限数")
        if self.timeout == 0:
            return Result.fail("timeout 必须大于 0 秒")
        age = self.max_frame_age_sec
        if age is not None and (type(age) not in (int, float) or not math.isfinite(age) or age <= 0):
            return Result.fail("max_frame_age_sec 必须为有限正数或 null")
        for name, bounds in (("xyz_min_m", self.xyz_min_m), ("xyz_max_m", self.xyz_max_m)):
            if bounds is None:
                continue
            if (not isinstance(bounds, list) or len(bounds) != 3
                    or any(isinstance(v, bool) or not isinstance(v, Real) or not math.isfinite(v)
                           for v in bounds)):
                return Result.fail(f"{name} 必须是三个有限数值组成的 [x, y, z] 列表（米）")
        if self.xyz_min_m is not None and self.xyz_max_m is not None:
            for axis, low, high in zip("xyz", self.xyz_min_m, self.xyz_max_m):
                if low > high:
                    return Result.fail(f"{axis} 轴的 xyz_min_m 下限不能大于 xyz_max_m 上限")
        if not isinstance(self.fallback_to_virtual, bool):
            return Result.fail("fallback_to_virtual 必须是布尔值")
        if not self.fallback_to_virtual and not use_virtual_tag:
            return Result.ok()
        return self._validate_virtual_poses()

    def _validate_virtual_poses(self) -> Result:
        if not isinstance(self.virtual_tag_poses, dict):
            return Result.fail("使用虚拟目标时须提供按 ID 配置的 virtual_tag_poses")
        # JSON 对象的键是字符串，Python 调用方也可以传整数键。
        by_id = {}
        for key, values in self.virtual_tag_poses.items():
            if type(key) not in (str, int) or not str(key).isascii() or not str(key).isdigit():
                return Result.fail(f"virtual_tag_poses 的 ID 无效: {key!r}")
            if str(key) in by_id:
                return Result.fail(f"virtual_tag_poses 的 ID 重复: {key}")
            by_id[str(key)] = values
        poses = {}
        for tag_id in self.tag_id:
            values = by_id.get(str(tag_id))
            if (not isinstance(values, list) or len(values) != 6
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
                return Result.fail(f"virtual_tag_poses[{tag_id}] 须为 [x,y,z,yaw,pitch,roll] 六个有限数值（m/deg）")
            outside = self.outside_axes(values[:3])
            if outside:
                return Result.fail(f"virtual_tag_poses[{tag_id}] 在 {self.target_frame} 中越界，"
                                   f"xyz_m={values[:3]} axes={','.join(outside)}")
            poses[tag_id] = TagPoseDeg(*values)
        return Result.ok(data=poses)

    def virtual_detections(self, poses: Dict[int, TagPoseDeg],
                           sizes: Optional[Dict[int, float]] = None) -> List[TagDetection[TagPoseDeg]]:
        """按请求顺序构造虚拟结果。纯仿真直接注入无需相机或标定文件。"""
        frame = self.target_frame.strip().lstrip("/")
        return [
            TagDetection(tag_id=tag_id, frame_id=frame, size=sizes[tag_id] if sizes else 0.0,
                         pose_in_world=poses[tag_id], is_virtual=True, confidence=0.0)
            for tag_id in self.tag_id
        ]


class DetectTagSkill(ISkill):
    """在目标系过滤并判稳，整组达标后输出相机系、目标系的 m/deg 位姿。"""

    def __init__(self, hardware: IHardware, *, fresh_frame_clock: Optional[Callable[[], float]] = None) -> None:
        self._hardware = hardware
        self._fresh_frame_clock = fresh_frame_clock
        self._start_stamp = 0.0
        self._config: Dict[str, Any] = {}
        self._params = DetectTagParams()
        self._virtual_tags: List[TagDetection[TagPoseDeg]] = []
        self._window: List[List[TagDetection[TagPoseDeg]]] = []
        self._frame_buffer: Optional[ColorFrameBuffer] = None
        self._last_timestamp: Optional[float] = None
        self._next_bounds_warning: Dict[int, float] = {}
        self._complete_frame_deadline = 0.0
        self._feedback = ""
        self._result: Optional[Result] = Result.fail("detect_tag 尚未初始化")
        self._worker: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._state_lock = threading.Lock()

    @property
    def name(self) -> str:
        return "detect_tag"

    def initialize(self, params: SkillParams) -> Result:
        if self.is_running():
            return Result.fail("detect_tag 上一轮检测线程尚未退出")
        self._worker = None
        self._stop.clear()
        self._frame_buffer = None
        self._window.clear()
        self._last_timestamp = None
        self._next_bounds_warning.clear()
        self._virtual_tags = []
        if not isinstance(params, DetectTagParams):
            self._result = Result.fail("需要 DetectTagParams 参数")
            return self._result
        validation = params.validate()
        if not validation.success:
            self._result = validation
            return self._result
        target_frame = params.target_frame.strip().lstrip("/")
        if self._fresh_frame_clock is not None:
            self._start_stamp = self._fresh_frame_clock()
        try:
            text = Path(params.config_path).read_text(encoding="utf-8")
            config = deepcopy(_parse_config(text))
            if params.fallback_to_virtual:
                sizes = tag_sizes_for_ids(config.get("standalone_tags"), params.tag_id)
                self._virtual_tags = params.virtual_detections(validation.data, sizes)
        except (OSError, TypeError, ValueError, OverflowError, yaml.YAMLError) as exc:
            self._result = Result.fail(f"读取 AprilTag 配置 {params.config_path} 失败: {exc}")
            return self._result

        self._params = params
        config.update(camera_name=params.camera_name, tag_id=list(params.tag_id),
                      target_frame=target_frame, max_frame_age_sec=params.max_frame_age_sec)
        self._config = config
        self._complete_frame_deadline = time.monotonic() + params.timeout
        self._feedback = f"等待全部标签 {params.tag_id}"
        self._result = None
        return Result.ok(self._feedback)

    def _poses_agree(self, a: TagPoseDeg, b: TagPoseDeg) -> bool:
        if math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) > self._params.position_tolerance_m:
            return False
        tolerance = self._params.orientation_tolerance_deg
        if tolerance is None:
            return True
        qa, qb = a.to_quaternion(), b.to_quaternion()
        if qa == qb:
            return True
        angle = quat_angle_deg(qa, qb)
        return angle <= tolerance or math.isclose(angle, tolerance, abs_tol=1e-12)

    def _out_of_bounds_ids(self, tags: List[TagDetection[TagPoseDeg]], received_at: float) -> List[int]:
        """逐帧过滤。每个 ID 独立限频，同一帧的告警合并输出。"""
        low, high = self._params.xyz_min_m, self._params.xyz_max_m
        rejected = []
        warnings = []
        for tag in tags:
            pose = tag.pose_in_world
            xyz = [pose.x, pose.y, pose.z]
            outside = self._params.outside_axes(xyz)
            if not outside:
                continue
            rejected.append(tag.tag_id)
            if received_at < self._next_bounds_warning.get(tag.tag_id, -math.inf):
                continue
            self._next_bounds_warning[tag.tag_id] = received_at + _BOUNDS_WARNING_INTERVAL_S
            warnings.append(f"tag_id={tag.tag_id} xyz_m={xyz} axes={','.join(outside)}")
        if warnings:
            logger.warning(
                "detect_tag 过滤越界标签 camera=%s stamp=%.9f target_frame=%s "
                "xyz_min_m=%s xyz_max_m=%s %s",
                self._params.camera_name, tags[0].timestamp, tags[0].frame_id,
                low, high, " | ".join(warnings),
            )
        return rejected

    def _update_window(self, tags: List[TagDetection[TagPoseDeg]]) -> int:
        if self._window:
            current, previous = tags[0], self._window[-1][0]
            if (current.timestamp < previous.timestamp or current.camera_frame_id != previous.camera_frame_id
                    or (current.frame_sequence and previous.frame_sequence
                        and current.frame_sequence != previous.frame_sequence + 1)):
                self._window.clear()

        # 每组都按请求 ID 排序。保留全部标签都满足两两容差的最长连续后缀。
        for index in range(len(self._window) - 1, -1, -1):
            if any(not self._poses_agree(tag.pose_in_world, earlier.pose_in_world)
                   for tag, earlier in zip(tags, self._window[index])):
                del self._window[:index + 1]
                break
        self._window.append(tags)
        return len(self._window)

    def _timeout(self, last_status: str) -> Result:
        message = (f"detect_tag 超时，连续 {self._params.timeout:g} 秒未收到完整有效的标签组 "
                   f"{self._config['tag_id']}。最后状态为 {last_status}")
        if self._virtual_tags:
            return Result.ok(f"{message}。注入整组虚拟目标", data=self._virtual_tags)
        return Result.fail(message, error_code="TIMEOUT")

    def _poll(self) -> Result:
        if time.monotonic() >= self._complete_frame_deadline:
            return self._timeout(self._feedback)
        # 首帧和丢失目标后先完整搜索，已有有效判稳窗口时才允许快速复检。
        config = self._config
        if not self._window and config.get("fast_detection") is True:
            config = dict(config, fast_detection=False)
        # 先登记后续帧再解码首帧。单帧调用仍直接读最新帧。
        options = {}
        if (self._params.stable_frames > 1
                and getattr(self._hardware, "supports_tag_frame_buffer", False) is True):
            if self._frame_buffer is None:
                self._frame_buffer = ColorFrameBuffer(self._params.stable_frames - 1)
            options["frame_buffer"] = self._frame_buffer
        sample = self._hardware.detect_tag(
            config, after_timestamp=self._last_timestamp, deadline=self._complete_frame_deadline,
            **options,
        )
        received_at = time.monotonic()
        # 配置、标定或算法错误即使发生在截止时刻也要直接上报。
        if not sample.success and sample.error_code not in _WAIT_FOR_FRAME:
            if sample.error_code != "CAMERA_UNAVAILABLE" or not self._virtual_tags:
                return sample
        if received_at >= self._complete_frame_deadline:
            return self._timeout(sample.message)
        if not sample.success:
            if sample.error_code == "NO_NEW_FRAME":
                return Result.ok(self._feedback)
            self._window.clear()
            if sample.data is not None:
                self._last_timestamp = sample.data["timestamp"]
            return Result.ok(sample.message)

        tags = sample.data
        if not isinstance(tags, list) or not tags or not all(isinstance(tag, TagDetection) for tag in tags):
            return Result.fail("detect_tag 未返回有效的标签列表")
        tags = [tag.as_degrees() for tag in tags]
        by_id = {tag.tag_id: tag for tag in tags}
        if len(by_id) != len(tags) or not set(self._config["tag_id"]).issuperset(by_id):
            return Result.fail("detect_tag 返回的标签列表与请求不一致")
        # 一组目标共用采集时间、相机帧号和 TF，不能跨帧拼接结果。
        first = tags[0]
        if any(tag.frame_id != self._config["target_frame"]
               or tag.camera_frame_id != first.camera_frame_id
               or tag.timestamp != first.timestamp or tag.frame_sequence != first.frame_sequence
               for tag in tags):
            return Result.fail("detect_tag 返回的图像帧或坐标系不一致")
        if first.timestamp == self._last_timestamp:
            return Result.ok(self._feedback)
        self._last_timestamp = first.timestamp
        # 每个抓放阶段独立计时。上一阶段缓存的图像和未来帧均不能参与判稳或续时。
        if self._fresh_frame_clock is not None:
            now = self._fresh_frame_clock()
            if not (first.timestamp > 0 and self._start_stamp <= first.timestamp <= now):
                self._window.clear()
                return Result.ok(f"等待本阶段新帧，采集时间 {first.timestamp:.6f}，"
                                 f"有效区间 [{self._start_stamp:.6f}, {now:.6f}]")
        requested = self._config["tag_id"]
        missing = [tag_id for tag_id in requested if tag_id not in by_id]
        rejected = self._out_of_bounds_ids(tags, received_at)
        if missing or rejected:
            self._window.clear()
            return Result.ok(f"等待全部标签 {requested}，未检出 {missing}，越界 {rejected}")

        self._complete_frame_deadline = received_at + self._params.timeout
        ordered = [by_id[tag_id] for tag_id in requested]
        previous = self._window[-1][0].frame_sequence if self._window else None
        count = self._update_window(ordered)
        required = self._params.stable_frames
        output = ordered if count >= required else None
        message = f"标签 {requested} 判稳 {count}/{required} 帧"
        if first.frame_sequence:
            message += f"，RGB 帧序号 {first.frame_sequence}"
            if previous and first.frame_sequence != previous + 1:
                message += f"（上一帧 {previous}，序号不连续）"
        return Result.ok(message, data=output)

    def start_async(self) -> Result:
        """每次初始化后可启动一次。后台从最新帧开始，按采集顺序处理判稳所需的后续帧。"""
        with self._state_lock:
            if self._worker is not None or self._result is not None:
                return Result.fail("detect_tag 需要先初始化，且每轮只能启动一次")
            self._worker = threading.Thread(target=self._run, name="detect_tag", daemon=True)
            try:
                self._worker.start()
            except RuntimeError as exc:
                self._result = Result.fail(f"无法启动 detect_tag 检测线程: {exc}")
                return self._result
        return Result.ok()

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                start = time.monotonic()
                result = self._step()
                if not result.success or result.data is not None:
                    break
                # 已超过轮询间隔时直接检查下一帧，不再额外等待。
                wake_at = min(start + _POLL_INTERVAL_S, self._complete_frame_deadline)
                self._stop.wait(max(0.0, wake_at - time.monotonic()))
        finally:
            self._frame_buffer = None
            self._window.clear()

    def _step(self) -> Result:
        # 不持锁执行 OpenCV 与 TF 查询，避免阻塞主线程读取状态或取消。
        try:
            result = self._poll()
        except Exception as exc:
            result = Result.fail(f"detect_tag 读取失败: {exc}")
        with self._state_lock:
            # 失败、取消、完成或判稳中断都释放本组，下一次从最新帧重新开始。
            if not self._window or self._result is not None or not result.success or result.data is not None:
                self._frame_buffer = None
            if self._result is not None:
                return self._result  # 取消时丢弃在途检测的结果。
            self._feedback = result.message
            if not result.success or result.data is not None:
                self._result = result
            return result

    def execute(self) -> Result:
        """直接调用时同步处理一帧。启动后台检测后只读取一次状态快照。"""
        with self._state_lock:
            if self._result is not None:
                return self._result
            if self._worker is not None:
                return Result.ok(self._feedback)
        return self._step()

    def cancel(self) -> Result:
        with self._state_lock:
            self._stop.set()
            if self._result is None:
                self._result = Result.fail("detect_tag 已取消")
            if not self.is_running():
                self._frame_buffer = None
                self._window.clear()
        return Result.ok()

    def is_running(self) -> bool:
        """取消后，在途的 OpenCV 或 TF 调用返回前线程仍存活。"""
        return self._worker is not None and self._worker.is_alive()

    def is_finished(self) -> bool:
        with self._state_lock:
            return self._result is not None

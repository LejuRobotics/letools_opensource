# kuavo_application_framework/core/domain/perception.py
import math
from dataclasses import dataclass, replace
from typing import Dict, Generic, List, NamedTuple, Optional, Tuple, TypeVar
from .pose import Pose6D


def validate_tag_ids(tag_ids: object) -> List[int]:
    """校验 detect_tag 的目标 ID 列表，保留请求顺序。"""
    if not isinstance(tag_ids, list) or not tag_ids:
        raise ValueError("tag_id 必须是非空列表，例如 [1] 或 [2, 1]")
    if any(type(tag_id) is not int or tag_id < 0 for tag_id in tag_ids):
        raise ValueError("tag_id 列表中的每项必须是非负整数")
    if len(set(tag_ids)) != len(tag_ids):
        raise ValueError("tag_id 列表中存在重复 ID")
    return list(tag_ids)


def tag_sizes_for_ids(entries: object, tag_ids: List[int]) -> Dict[int, float]:
    """校验 standalone_tags，按请求顺序返回标签边长（米）。"""
    if not isinstance(entries, list) or not entries:
        raise ValueError("standalone_tags 必须列出标签的 id 和黑框外沿边长 size (m)")
    sizes = {}
    for entry in entries:
        if not isinstance(entry, dict):
            raise ValueError("standalone_tags 中每一项必须是含 id 和 size 的字典")
        tag_id = entry.get("id")
        size = entry.get("size")
        if type(tag_id) is not int or tag_id < 0 or tag_id in sizes:
            raise ValueError(f"standalone_tags 中的 id 必须为不重复的非负整数: {tag_id!r}")
        if type(size) not in (float, int) or not math.isfinite(size) or size <= 0:
            raise ValueError(f"标签 {tag_id} 的 size 必须为有限正数 (m)")
        sizes[tag_id] = float(size)
    undefined = [tag_id for tag_id in tag_ids if tag_id not in sizes]
    if undefined:
        raise ValueError(f"标签 {undefined} 未在 standalone_tags 中配置边长")
    return {tag_id: sizes[tag_id] for tag_id in tag_ids}


@dataclass
class ObjectDetection:
    """通用物体检测结果 (参考 YOLO 等检测算法输出)"""
    label: str
    confidence: float
    bbox: Optional[List[float]] = None  # [x_min, y_min, x_max, y_max]
    pose_in_camera: Optional[Pose6D] = None  # 在相机坐标系下的位姿

class TagPoseDeg(NamedTuple):
    """detect_tag 的输出位姿，位置为 m，ZYX 欧拉角为 deg。"""
    x: float
    y: float
    z: float
    yaw: float
    pitch: float
    roll: float

    @classmethod
    def from_pose6d(cls, pose: Pose6D) -> "TagPoseDeg":
        return cls(pose.x, pose.y, pose.z,
                   math.degrees(pose.yaw), math.degrees(pose.pitch), math.degrees(pose.roll))

    def to_list(self) -> List[float]:
        return list(self)

    def to_pose6d(self) -> Pose6D:
        """转回项目内部使用的 m/rad 位姿。"""
        return Pose6D.from_euler(*self, degrees=True)

    def to_quaternion(self) -> Tuple[float, float, float, float]:
        """按 ZYX 顺序将角度转换为四元数 (x, y, z, w)。"""
        return self.to_pose6d().to_quaternion()


_TagPose = TypeVar("_TagPose", Pose6D, TagPoseDeg)


@dataclass
class TagDetection(Generic[_TagPose]):
    """标签检测结果。detect_tag 各层均用 TagPoseDeg（m/deg），旧感知接口使用 Pose6D。"""
    tag_id: int
    pose_in_world: _TagPose          # 经过 TF 转换后的位姿 (通常是 base_link)
    pose_in_camera: Optional[_TagPose] = None  # 相机坐标系下的原始位姿
    size: float = 0.0              # 标签物理尺寸 (米)
    confidence: float = 1.0        # 置信度或检测质量评分
    timestamp: float = 0.0         # 检测时刻的时间戳
    corner_points: Optional[List[List[float]]] = None  # 图像像素坐标 [[u1,v1], [u2,v2], ...]
    frame_id: str = "base_link"    # 世界坐标系的参考帧
    camera_frame_id: str = ""      # pose_in_camera 对应的 RGB 光学帧
    frame_sequence: int = 0        # CameraAdapter 彩色帧缓存序号；0 表示无序号
    is_virtual: bool = False       # True 表示按配置注入，无相机测量和采集时间

    def as_degrees(self: "TagDetection") -> "TagDetection[TagPoseDeg]":
        """兼容旧版适配器的 Pose6D 结果，已用度的位姿直接复用。"""
        world, camera = self.pose_in_world, self.pose_in_camera
        if isinstance(world, TagPoseDeg) and (camera is None or isinstance(camera, TagPoseDeg)):
            return self
        return replace(
            self,
            pose_in_world=TagPoseDeg.from_pose6d(world) if isinstance(world, Pose6D) else world,
            pose_in_camera=TagPoseDeg.from_pose6d(camera) if isinstance(camera, Pose6D) else camera,
        )


@dataclass
class PerceptionResult:
    """感知模块的统一返回结果"""
    success: bool
    objects: List[ObjectDetection] = None
    tags: List[TagDetection] = None
    message: str = ""

    def __post_init__(self):
        if self.objects is None:
            self.objects = []
        if self.tags is None:
            self.tags = []

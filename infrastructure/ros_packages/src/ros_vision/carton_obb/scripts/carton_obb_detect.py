#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 节点：`/box/detection` —— 箱子顶面四角的实时检测结果（OBB 版）。

**分层**（架构硬约束，与托盘那条链同构）：

    skills/perception/carton_detect/obb_decoder.py
                              纯函数、零状态、**不 import ROS / ultralytics** ← 算法核心
    carton_obb_detect.py      本文件：只做搬运（订阅 / 推理 / 出队 / 填消息 / 发布）

    skills/perception/carton_detect/held_stability.py
                              可选的手持箱关联和跳变检查，先检查再进入四角滑窗。
    skills/perception/carton_detect/top_refinement.py
                              V2 手持箱用配准深度拟合顶面和透视四边，失败保留原框。
    时间窗保留最近 `window` 个处理槽，每 `process_every` 帧处理一次。

订阅（两路都要时间戳接近，用 `ApproximateTimeSynchronizer` 对齐）：
  * `~image_color`  sensor_msgs/Image          彩色图（默认 `/camera/color/image_raw`）
  * `~image_depth`  sensor_msgs/Image          配准深度图，16UC1 单位 mm；用于选箱、下沿修正和可选的顶面精修
  * `~camera_info`  sensor_msgs/CameraInfo     彩色相机内参，供顶面反投影使用。

发布：
  * `/box/detection`   box_detection_msgs/BoxDetection   ← 伺服那条链吃这个
  * `<detection_out>/top_debug`  std_msgs/String  可选，仅供 V2 同戳叠图和诊断

⚠️ **从前还发一路 `/box/yolo_box`（`PolygonStamped`），2026-10-15 删了。**
它只被 `node_pallet_servo` 的 `box_uv_in` 拿去除叠加图上画个灰框，不参与任何计算；
而它发的内容就是 `/box/detection` 那四个角的**轴对齐包围盒** —— 同一个
`out['corners_uv']` 取 min/max。伺服节点手里的 `BoxObservation.u1/v1/u2/v2`
（`node_box_obs.py` 用 min/max 填的）**本来就是同一个数**，所以删掉零信息损失，
而且那条订阅也不用加。三个话题简化成两个。

参数（`rosparam`，都有默认值）：
  | 名字 | 默认 | 说明 |
  |---|---|---|
  | `image_color` | `/camera/color/image_raw` | 彩色话题 |
  | `image_depth` | `/camera/depth/image_raw` | 已配准到彩色的深度话题 |
  | `camera_info` | `/camera/color/camera_info` | 内参话题 |
  | `detection_out` | `/box/detection` | 四角输出 |
  | `model_path` | `<算法包>/models/carton_obb.onnx` | ONNX 权重（留空 = 用默认值） |
  | `imgsz` | `640` | 输入边长，**必须与导出时一致** |
  | `conf` | `0.25` | 置信度阈值（只用于过滤与 NMS，**不参与选箱打分**） |
  | `nms_iou` | `0.45` | 旋转框 NMS 阈值：两个框**互相错着盖**。导出图没有 NMS，**必须自己去重** |
  | `nms_iomin` | `0.85` | 旋转框 NMS 的另一条：**小框整个套在大框里**（`交/较小面积`）。见 §3 ② |
  | `window` | `3` | 滑动窗长（处理槽数） |
  | `process_every` | `1` | 每几帧进一个处理槽（相机 30Hz → 30Hz）。**它直接决定 `/box/detection` 的上限，而 `/pallet/dis` 被 min(托盘率, 纸箱率) 封顶** —— 2026-10-19 实测默认 3 时纸箱只有 7.8Hz，把 `/pallet/dis` 拖到 7~8Hz；单帧 27~40ms，30Hz 撑得住，故默认改 1。 |
  | `agg` | `mean` | 多帧聚合：`mean` / `median` |
  | `d_near_px` / `d_far_px` | `100.0` / `450.0` | **选箱主判据**：到画面下方中心的距离刻度 |
  | `score_w_dcenter` | `0.5` | 距离项权重 |
  | `score_w_area` | `0.2` | 面积项权重（同帧相对归一） |
  | `score_w_depth` | `0.3` | 中心深度项权重 |
  | `z_near_mm` / `z_far_mm` | `500.0` / `1500.0` | 深度项刻度 |
  | `depth_patch_px` | `15` | 中心深度采样方块的半边长 |
  | `depth_refine_bottom` | `false` | 用**深度下沿**把手持箱被拉长的下边收回去；只在框内箱体与下方背景有明确深度跳变时生效，没有跳变保持模型框 |
  | `depth_refine_step` | `2` | 深度剖面的行/列采样步长（越大越快、y 的量化越粗） |
  | `depth_refine_band_px` | `45` | 沿框中心左右各取多少像素做深度剖面 |
  | `depth_refine_jump_mm` | `150.0` | 箱体到下方背景的最小持续深度跳变 |
  | `depth_refine_min_shrink_px` | `3.0` | 至少收缩这么多像素才改框（只收缩，不放大） |
  | `depth_scale_mm` | `1.0` | 深度图单位换算到 mm 的系数 |
  | `sync_slop_s` | `0.05` | 两路时间戳允许的最大差 |
  | `queue_warn_ms` | `200.0` | 处理慢于这个就告警一次（节流） |
  | `max_rate_hz` | `0.0` | >0 时降频（相机 30Hz、OBB 10Hz 就够） |
  | `publish_empty` | `false` | 没检到时要不要发一帧 `valid=false` |
  | `heartbeat_s` | `5.0` | 心跳周期（秒）。**成功、没检到、没数据都打**，见 §心跳。`0` = 关掉 |
  | `infer_mode` | `auto` | 推理后端：`auto`（启动时探测公共服务，在就用、不在就本地 ONNX）/ `shared` / `local` |
  | `infer_service` | `/carton_obb/infer` | 公共服务名（`box_detection_msgs/InferCartonObb`） |
  | `infer_probe_s` | `2.0` | 启动时等服务的秒数 |
  | `shared_fail_limit` | `3` | 共享服务连续失败几次后切回本地 ONNX（不自动切回） |
  | `select_mode` | `score` | `held` 仅在手持类内打分，`score` 对全量候选打分 |
  | `held_class` | `0` | `select_mode=held` 时要选的类别（两类模型 0=held，1=neighbor） |
  | `held_stability` | `false` | 仅 held 模式。按采集时间关联，漏检或拒绝时发 valid=false |
  | `depth_refine_top` | `false` | 仅启用 held_stability 时生效。使用同光学系、相差不超过 20ms 的深度，托盘档可辅以推理同帧的彩色图 |
  | `top_size_mm` | `[]` | 固定箱型可传 [长, 宽] 毫米，优先于托盘档动态尺寸。留空时按阶段接收 `<detection_out>/top_size_mm` |
  | `top_debug` | `false` | 启用顶面精修时，额外发布原框、精修候选及质量信息 |
  | `top_failure_limit` | `0` | 每进程最多保存多少个失败 RGB-D 样本，0 关闭 |
  | `top_failure_interval_s` | `1.0` | 失败采样的最短间隔（秒） |

**选箱判据**（2026-10-13 改，见 `obb_decoder.candidate_score`）：
**到画面下方中心的距离**（权重 0.5）+ 面积（0.2）+ 中心深度（0.3）。
**置信度不再参与打分** —— 现场实测反例：一帧里手箱 conf 0.9773、邻箱 0.9642
（分不开），而邻箱面积还更大；「离下方中心最近」挑对了。

**`orientation` 字段恒为空串**：旧链路的朝向先验（`/infer_carton_pose` 的
`tape_orientation_deg`）是为「矩形搜索里整框转 90°」那个歧义服务的，OBB 直接给出
角度，没有这个歧义。参数与那个 ServiceProxy 一并去掉。

跑法（`OMP_NUM_THREADS=1` 是必须的，实测差 1.6x，见 WORKLOG §15.1）：
    export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
    export LD_LIBRARY_PATH=<conda-env>/lib/python3.*/site-packages/nvidia/cudnn/lib:...:$LD_LIBRARY_PATH
    python carton_obb_detect.py
"""
from __future__ import annotations

import json
import os
import queue
import sys
import threading
import time
from collections import Counter, OrderedDict, deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))


def _repo_root() -> Path:
    """仓库根 = **第一个同时含 `skills/` 与 `infrastructure/` 的祖先目录**。

    ⚠️ 故意**不数 `parents[N]`**：本节点的目录深度是会变的（2026-10-15 从
    `detection_industrial_yolo/carton_obb/` 挪到 `ros_vision/carton_obb/`，与
    `pallet_detection` 并排），数层数的写法**挪一次断一次**，而且断在
    `import` 上、只有在真机起节点时才炸。按特征找则与位置无关。

    找不到时返回最外层祖先（不抛）—— 调用方本来就允许"拿不到仓库根就退回
    `rospy.log*`"，不该因为路径布局不认识就直接起不来。
    """
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'skills').is_dir() and (parent / 'infrastructure').is_dir():
            return parent
    return here.parents[-1]


_REPO_ROOT = _repo_root()
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

try:
    import rospy
    from geometry_msgs.msg import Point32
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header
    from message_filters import ApproximateTimeSynchronizer, Subscriber
except ImportError as exc:                       # pragma: no cover
    raise SystemExit(
        f'缺少 ROS1 依赖（{exc}）。本节点要在 ROS Noetic 环境里跑：\n'
        '    export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages:$PYTHONPATH')

try:
    from box_detection_msgs.msg import BoxDetection
except ImportError as exc:                       # pragma: no cover
    raise SystemExit(
        f'没找到消息包 box_detection_msgs（{exc}）。把本仓库的 '
        'infrastructure/ros_packages/src/ros_vision/box_detection_msgs 放进 catkin '
        '工作区的 src/ 下 catkin_make，再 source devel/setup.bash：\n'
        '    cp -r <LeTools>/infrastructure/ros_packages/src/ros_vision/'
        'box_detection_msgs <工作区>/src/ && cd <工作区> && catkin_make')

# 公共服务不是硬依赖：旧部署机上 srv 可能还没编译，那种情况只告警、退回本地 ONNX。
try:
    from box_detection_msgs.srv import InferCartonObb
except ImportError:                              # pragma: no cover
    InferCartonObb = None

from skills.atomic.perception.carton_detect import (        # noqa: E402
    DEFAULT_D_FAR_PX, DEFAULT_D_NEAR_PX, DEFAULT_DEPTH_PATCH_PX,
    DEFAULT_MODEL_PATH, DEFAULT_NMS_IOMIN, DEFAULT_NMS_IOU,
    DEFAULT_REFINE_BOTTOM_BAND_PX, DEFAULT_REFINE_BOTTOM_JUMP_MM,
    DEFAULT_REFINE_BOTTOM_MIN_SHRINK_PX, DEFAULT_REFINE_BOTTOM_STEP,
    DEFAULT_SCORE_W_AREA, DEFAULT_SCORE_W_DCENTER, DEFAULT_SCORE_W_DEPTH,
    DEFAULT_Z_FAR_MM, DEFAULT_Z_NEAR_MM,
    angle_deg_from_corners, decode_obb, dets_from_rotated_rects,
    nms_rotated, score_candidates,
    refine_bottom_by_depth, sample_depth_mm, to_input_tensor,
)
from skills.perception.carton_detect.held_stability import HeldBoxTracker, plausible_refinement
from skills.perception.carton_detect.top_capture import TopFailureCapture
from skills.perception.carton_detect.top_refinement import refine_top_by_depth


# ⚠️ 默认权重路径**由算法包给出**（`carton_detect.DEFAULT_MODEL_PATH` →
# `<算法包>/models/carton_obb.onnx`），与托盘那条链同构（那边是
# `pallet_detect.detect.DEFAULT_MODEL_PATH`）。本节点只**取用**，不自己算路径 ——
# 从前这里用 `Path(__file__).parent.parent/'models'` 指向 ROS 包，于是算法搬去
# `skills/` 之后权重还留在 `infrastructure/`，纯算法包反而依赖 ROS 包的目录结构。


# --------------------------------------------------------------------------- #
# 统一日志（`core/common/logger.py`）—— **带回退**
# --------------------------------------------------------------------------- #
# 与托盘节点同一套：每行带 `[TRACE:xxxxxxxx] [file.py:行号]`，日志写进
# `log/` 下带时间戳的文件，支持"写满另开一个 + 按天清理"。
#
# ⚠️ **必须带回退**：单独 `roslaunch carton_obb …` 时仓库根不一定在 `sys.path` 上
# （一键脚本会 export PYTHONPATH，别的跑法不会）。import 不到就退回 `rospy.log*`。
try:
    from core.common.logger import init_logging as _init_logging
except Exception:                                    # noqa: BLE001
    _init_logging = None


def _console_output() -> bool:
    """统一 logger 还要不要往终端打一份。

    一键启动脚本会把它关掉（`LETOOLS_LOG_CONSOLE=0`）：那个脚本已经把本进程的
    stdout 重定向进**共用的日志文件**，而 logger 的控制台 handler 也写 stdout ——
    两份叠在一起，就是**每条日志在同一个文件里出现两次**。关掉之后每次只写一遍。

    手工 `roslaunch carton_obb …` 时不设这个变量，终端照常有输出。
    """
    return os.environ.get('LETOOLS_LOG_CONSOLE', '1').strip().lower() not in (
        '0', 'false', 'no', 'off')


def _init_unified_logging(tag: str) -> None:
    """**必须在 `rospy.init_node()` 之后调** —— init_node 会往 root logger 上
    重装它自己的 handler，顺序反了就白配（既有写法见
    `orchestration/nodes/boxcarry.py`）。"""
    if _init_logging is None:
        rospy.logwarn('[carton_obb] 没找到 core.common.logger —— 日志只走 rospy，'
                      '不落盘、不轮转。注意仓库根**本节点自己会插进 sys.path**，'
                      '所以这多半不是路径问题，而是缺依赖（requirements.txt 里的 '
                      'colorlog）或部署的是旧代码')
        return
    try:
        _init_logging(force=True, log_tag=tag, console_output=_console_output())
    except Exception as exc:                         # noqa: BLE001
        rospy.logwarn('[carton_obb] 统一日志初始化失败，退回 rospy：%s', exc)


def _as_bool(value) -> bool:
    """`bool("false") is True` —— rosparam / 场景 JSON 真会传字符串。"""
    if isinstance(value, str):
        return value.strip().lower() in ('1', 'true', 'yes', 'on', 'y', 't')
    return bool(value)


def _image_to_array(msg, dtype, channels: int = 1):
    """sensor_msgs/Image -> np.ndarray (H, W*channels)，**按 msg.step 处理行填充**。

    ⚠️ 列要按 `width * channels` 切，**不是 `width`** —— 一个像素三字节的 bgr8 图，
    按 `width` 切会只剩三分之一的缓冲。**不依赖 cv_bridge**（它拖 boost_python）。
    """
    itemsize = np.dtype(dtype).itemsize
    if msg.step % itemsize != 0:
        raise ValueError(f'step={msg.step} 与 dtype {dtype} 对不齐')
    row = msg.step // itemsize
    a = np.frombuffer(msg.data, dtype).reshape(msg.height, row)
    n = msg.width * channels
    if n > row:
        raise ValueError(f'一行只有 {row} 个元素，装不下 {msg.width} 像素 × '
                         f'{channels} 通道；检查 encoding={msg.encoding!r}')
    return a[:, :n]


def _arr_to_bgr(msg):
    """-> (H,W,3) BGR。**认不出的编码直接报错，不猜** —— 猜错了通道顺序反了
    框会偏，而且看不出来。"""
    import cv2
    if msg.encoding in ('bgr8', '8UC3'):
        return _image_to_array(msg, np.uint8, 3).reshape(msg.height, msg.width, 3).copy()
    if msg.encoding == 'rgb8':
        a = _image_to_array(msg, np.uint8, 3).reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if msg.encoding in ('mono8', '8UC1'):
        return cv2.cvtColor(_image_to_array(msg, np.uint8), cv2.COLOR_GRAY2BGR)
    raise ValueError(f'不支持的彩色编码 {msg.encoding!r}（要 bgr8 / rgb8 / mono8）')


def _arr_to_depth_mm(msg, scale: float):
    """-> (H,W) uint16，**单位 mm**（选箱打分用）。

    Orbbec 头部相机发 16UC1 且**已经是毫米**；有些驱动发 32FC1 的**米**。
    """
    if msg.encoding in ('16UC1', 'mono16'):
        a = _image_to_array(msg, np.uint16)
        return a if scale == 1.0 else np.rint(a * scale).astype(np.uint16)
    if msg.encoding == '32FC1':
        a = _image_to_array(msg, np.float32)
        return np.rint(a * 1000.0 * scale).astype(np.uint16)
    raise ValueError(f'不支持的深度编码 {msg.encoding!r}（要 16UC1 或 32FC1）')


class CornerWindow:
    """最近 `window` 个**处理槽**的四角，逐点平均（或取中位）。

    ⚠️ `push()` 在非处理槽返回 `None`；窗没满也出结果（有几帧算几帧）。
    空窗返回 `None`（**不退回任何东西** —— 把原始外接框当四角发出来是
    「看着规矩、其实角度是错的」的静默错，这里没有那个兜底）。
    """

    def __init__(self, window: int = 3, process_every: int = 1, agg: str = 'mean'):
        if window < 1:
            raise ValueError('window 至少 1')
        if process_every < 1:
            raise ValueError('process_every 至少 1')
        if agg not in ('mean', 'median'):
            raise ValueError("agg 只能是 'mean' 或 'median'")
        self.window = int(window)
        self.process_every = int(process_every)
        self.agg = agg
        self._slots: deque = deque(maxlen=int(window))
        self._n_seen = 0

    @property
    def n_slots(self) -> int:
        return len(self._slots)

    def reset(self) -> None:
        self._slots.clear()
        self._n_seen = 0

    def push(self, corners_uv, confidence=None):
        """喂一帧的四角。**非处理槽返回 None**。返回 payload 或 None。"""
        self._n_seen += 1
        if (self._n_seen - 1) % self.process_every != 0:
            return None
        self._slots.append({'corners': np.asarray(corners_uv, np.float64),
                            'confidence': confidence})
        stack = np.stack([s['corners'] for s in self._slots])
        corners = (np.median(stack, axis=0) if self.agg == 'median'
                   else stack.mean(axis=0))
        spread = float(np.abs(stack - corners[None]).max())
        return {'corners_uv': corners,
                'source': 'single' if len(self._slots) == 1 else 'window',
                'n_used': len(self._slots),
                'n_slots': self.n_slots,
                'spread_px': spread}


class CartonObbNode:
    def __init__(self):
        self.image_color = rospy.get_param('~image_color', '/camera/color/image_raw')
        self.image_depth = rospy.get_param('~image_depth', '/camera/depth/image_raw')
        self.info_topic = rospy.get_param('~camera_info', '/camera/color/camera_info')
        self.out_topic = rospy.get_param('~detection_out', '/box/detection')
        self.model_path = str(rospy.get_param('~model_path', '') or DEFAULT_MODEL_PATH)
        self.imgsz = int(rospy.get_param('~imgsz', 640))
        self.conf = float(rospy.get_param('~conf', 0.25))
        self.nms_iou = float(rospy.get_param('~nms_iou', DEFAULT_NMS_IOU))
        self.nms_iomin = float(rospy.get_param('~nms_iomin', DEFAULT_NMS_IOMIN))
        self.depth_scale = float(rospy.get_param('~depth_scale_mm', 1.0))
        self.sync_slop = float(rospy.get_param('~sync_slop_s', 0.05))
        self.queue_warn_ms = float(rospy.get_param('~queue_warn_ms', 200.0))
        self.publish_empty = _as_bool(rospy.get_param('~publish_empty', False))
        self.max_rate = float(rospy.get_param('~max_rate_hz', 0.0))

        # held 先过滤类别再打分，score 对所有候选打分。只有 V2 码垛启用时序关联。
        self.select_mode = str(
            rospy.get_param('~select_mode', 'score')).strip().lower()
        if self.select_mode not in ('held', 'score'):
            rospy.logwarn('[carton_obb] ~select_mode=%r 不认识（只认 held/score），'
                          '按 score 处理', self.select_mode)
            self.select_mode = 'score'
        self.held_class = int(rospy.get_param('~held_class', 0))
        track = self.select_mode == 'held' and _as_bool(rospy.get_param('~held_stability', False))
        self._tracker = HeldBoxTracker() if track else None
        self._held_counts = Counter()
        self.refine_top = track and _as_bool(rospy.get_param('~depth_refine_top', False))
        self.top_size_mm = rospy.get_param('~top_size_mm', []) or None
        self._top_last = {}
        self._top_colors = deque(maxlen=12)
        self._pending_size = None
        self._stage_size = None
        self._size_floor = 0.
        self._window_top = False
        self._gate_lock = threading.Lock()
        self._generation = 0
        self._gate_stamp = 0.0

        # 选箱参数（见 obb_decoder.candidate_score）
        self.d_near = float(rospy.get_param('~d_near_px', DEFAULT_D_NEAR_PX))
        self.d_far = float(rospy.get_param('~d_far_px', DEFAULT_D_FAR_PX))
        self.w_dcenter = float(rospy.get_param('~score_w_dcenter', DEFAULT_SCORE_W_DCENTER))
        self.w_area = float(rospy.get_param('~score_w_area', DEFAULT_SCORE_W_AREA))
        self.w_depth = float(rospy.get_param('~score_w_depth', DEFAULT_SCORE_W_DEPTH))
        self.z_near = float(rospy.get_param('~z_near_mm', DEFAULT_Z_NEAR_MM))
        self.z_far = float(rospy.get_param('~z_far_mm', DEFAULT_Z_FAR_MM))
        self.depth_patch = int(rospy.get_param('~depth_patch_px', DEFAULT_DEPTH_PATCH_PX))
        # 深度下沿修正（默认关；见 obb_decoder.refine_bottom_by_depth）。
        # 只在「框内箱体 → 下方远背景」有持续跳变时收缩下边，没有跳变保持模型框。
        self.refine_bottom = _as_bool(rospy.get_param('~depth_refine_bottom', False))
        self.refine_step = max(1, int(rospy.get_param('~depth_refine_step',
                                                     DEFAULT_REFINE_BOTTOM_STEP)))
        self.refine_band = max(5, int(rospy.get_param('~depth_refine_band_px',
                                                     DEFAULT_REFINE_BOTTOM_BAND_PX)))
        self.refine_jump = float(rospy.get_param('~depth_refine_jump_mm',
                                                 DEFAULT_REFINE_BOTTOM_JUMP_MM))
        self.refine_min_shrink = float(rospy.get_param(
            '~depth_refine_min_shrink_px', DEFAULT_REFINE_BOTTOM_MIN_SHRINK_PX))
        if self.z_far <= self.z_near:
            rospy.logwarn('[carton_obb] ~z_far_mm(%.1f) <= ~z_near_mm(%.1f)，'
                          '深度项退化成阶跃', self.z_far, self.z_near)
        if self.w_dcenter <= 0.0 and self.w_area <= 0.0 and self.w_depth <= 0.0:
            rospy.logwarn('[carton_obb] 三个 ~score_w_* 全 <= 0，所有候选同分，'
                          '选箱退化成「取第一个」')

        self.win = CornerWindow(window=int(rospy.get_param('~window', 3)),
                                process_every=int(rospy.get_param('~process_every', 1)),
                                agg=str(rospy.get_param('~agg', 'mean')))

        # ---- 推理后端（2026-10-20）------------------------------------------
        # `auto`   ：启动时探测公共服务 `/carton_obb/infer`；在就用服务的输出，
        #            不在就自己加载本地 ONNX。**探测只在启动时做一次。**
        # `shared` ：强制用公共服务（不在就报错并退回本地）。
        # `local`  ：强制本地 ONNX，连探测都不做。
        #
        # ⚠️ **两条路必须逐位同口径**，否则"用公共输出"与"自己推理"会出现肉眼
        #    看不出的差异。服务端只做前处理 + 推理 + NMS，这里请求 `nms_iou=1.0`
        #    让它**不要 NMS**，把去重留给本节点的 `nms_rotated`（IoU + IoMin）——
        #    服务端只有 IoU 一条判据，且栅格化口径不同。转换与过滤由
        #    `dets_from_rotated_rects` 按 `decode_obb` 的口径做。
        self.infer_service = str(rospy.get_param(
            '~infer_service', '/carton_obb/infer')).strip()
        self.infer_mode = str(rospy.get_param('~infer_mode', 'auto')).strip().lower()
        if self.infer_mode not in ('auto', 'shared', 'local'):
            rospy.logwarn('[carton_obb] ~infer_mode=%r 不认识（只认 auto/shared/local），'
                          '按 auto 处理', self.infer_mode)
            self.infer_mode = 'auto'
        self.infer_probe_s = float(rospy.get_param('~infer_probe_s', 2.0))
        self.shared_fail_limit = max(1, int(rospy.get_param('~shared_fail_limit', 3)))

        self._mode = 'local'
        self._sess = None
        self._in_name = None
        self._service = None
        self._shared_fail = 0
        self._last_shared_warn = 0.0
        self._last_src_stamp = None
        self._n_dup_frames = 0
        self._select_backend()

        # 深度单独订阅，参与打分与下沿修正。按 stamp 留一小段历史：
        # 用公共服务时推理帧是**服务端**那一帧，可能比本节点队列里的晚几十毫秒，
        # 精确配对靠这张表（见 `_depth_for`）。本地后端两路同组同步，stamp 恒等。
        self._depth = None
        self._depth_lock = threading.Lock()
        self._depth_by_stamp = OrderedDict()
        self._depth_hist = 8
        self._depth_exact_hits = 0
        self._depth_fallbacks = 0
        rospy.Subscriber(self.image_depth, Image, self._on_depth, queue_size=1)
        self.k = None
        # ⚠️ **必须接住返回值**：`_on_camera_info` 里要靠它 `unregister()` 把订阅摘掉。
        # 从前这里是裸调用、且 `_on_camera_info` 里那句 `self.__dict__['_info_sub']`
        # 取的是**从来没赋过的键**，必抛 KeyError 又被 `except: pass` 吞掉 ——
        # 于是内参那行 loginfo **以相机频率反复打印**（30Hz 刷屏），
        # 把日志里真正有用的东西全埋了。托盘节点同一处是对的（有守卫 + 真的注销）。
        self._info_sub = rospy.Subscriber(self.info_topic, CameraInfo,
                                          self._on_camera_info, queue_size=1)

        self.pub = rospy.Publisher(self.out_topic, BoxDetection, queue_size=5)
        self._top_debug_pub = None
        self._top_capture = None
        if self.refine_top:
            self._init_top_diagnostics()

        # **队列长度 1**：宁可丢旧帧也不要排队 —— 排队的后果是输出的是几百毫秒前
        # 那一帧的结果，伺服拿去会晚。
        self.q: queue.Queue = queue.Queue(maxsize=1)
        self._n_dropped = 0
        self._n_empty = 0
        self._n_pub = 0
        self._last_warn = 0.0
        self._last_pub = 0.0
        self._n_processed = 0
        self._last_good_ms = None
        self._last_reject = None
        self._last_heartbeat = 0.0
        try:
            self.heartbeat_s = float(rospy.get_param('~heartbeat_s', 5.0))
        except (TypeError, ValueError):
            self.heartbeat_s = 5.0

        # ---- 检测门控（2026-10-18）------------------------------------------
        # 现场流程是"先抓箱、到位后才 call slot"，码放之前不一定看得见箱子。
        # `~gated=true` 时：**空闲不出数**，只在服务器的门控话题说"有档位激活"
        # 之后才算；但启动时**先跑一帧预热**（首次推理要几十秒，必须挪到启动时，
        # 不能等 call 了服务才付这笔钱）。
        # 默认 **false** = 一直算，旧的独立 roslaunch 跑法行为不变。
        self.gated = bool(rospy.get_param('~gated', False))
        self.detect_mode_topic = str(rospy.get_param(
            '~detect_mode_topic', '/pallet_servo/detect_mode')).strip()
        self._gated_active = not self.gated
        self._warmed = False
        self._detect_mode = 0 if self.gated else 2
        if self.gated:
            from std_msgs.msg import Int32
            if self.refine_top and self.top_size_mm is None:
                from geometry_msgs.msg import Vector3Stamped
                self._size_sub = rospy.Subscriber(
                    self.out_topic.rstrip('/') + '/top_size_mm', Vector3Stamped,
                    self._on_top_size, queue_size=1)
            self._mode_sub = rospy.Subscriber(
                self.detect_mode_topic, Int32, self._on_detect_mode,
                queue_size=1)

        color_input = Subscriber(self.image_color, Image)
        if self.refine_top and self._mode == 'shared':
            # 推理源图可能尚未在本地配到深度，直接复用同步器的彩色订阅。
            color_input.registerCallback(self._on_top_color)
        self.sync = ApproximateTimeSynchronizer(
            [color_input, Subscriber(self.image_depth, Image)],
            queue_size=5, slop=self.sync_slop)
        self.sync.registerCallback(self._on_synced)

        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()
        # 日志落在哪个文件必须打出来：现场"日志里没东西"第一件要排除的，
        # 就是**根本没写进你翻的那个文件**（回退路径 / 别的目录 / 别的 tag）。
        try:
            from core.common.logger import get_active_log_file
            rospy.loginfo('[carton_obb] 日志文件：%s', get_active_log_file())
        except Exception:                            # noqa: BLE001
            pass                                     # 回退路径下没有它，不是错误
        rospy.loginfo('[carton_obb] 订阅 %s + %s -> 发布 %s',
                      self.image_color, self.image_depth, self.out_topic)
        rospy.loginfo('[carton_obb] 选箱=%s held_stability=%s 下方中心（w=%g，刻度 %g~%gpx）'
                      '+ 面积(w=%g) + 深度(w=%g)', self.select_mode, track, self.w_dcenter, self.d_near,
                      self.d_far, self.w_area, self.w_depth)
        # 一行打全**会改变输出节奏**的几个量：时间窗与降频决定"10Hz 是怎么来的"，
        # imgsz/conf/nms_iou/nms_iomin 决定"为什么这个框没被选上"。现场对
        # "输出怎么是这样"的第一手依据就在这一行。
        rospy.loginfo('[carton_obb] 参数：imgsz=%d conf=%g nms_iou=%g nms_iomin=%g '
                      'window=%d process_every=%d max_rate=%gHz 心跳 %gs 空帧发布=%s '
                      '后端=%s',
                      self.imgsz, self.conf, self.nms_iou, self.nms_iomin,
                      self.win.window,
                      self.win.process_every, self.max_rate, self.heartbeat_s,
                      self.publish_empty, self._mode)
        if self.refine_bottom:
            rospy.loginfo('[carton_obb] 深度下沿修正：step=%d band=±%dpx '
                          'jump=%gmm min_shrink=%gpx',
                          self.refine_step, self.refine_band,
                          self.refine_jump, self.refine_min_shrink)
        if self.refine_top:
            rospy.loginfo('[carton_obb] 手持箱顶面精修已启用 top_size_mm=%s '
                          'partial=pallet top_debug=%s failure_capture=%s rgb=pallet_exact '
                          'recovery=plane_size',
                          self.top_size_mm, self._top_debug_pub is not None,
                          self._top_capture is not None)

    def _init_top_diagnostics(self) -> None:
        """可选的诊断不改变 BoxDetection，也不依赖诊断订阅方的处理速度。"""
        if _as_bool(rospy.get_param('~top_debug', False)):
            try:
                from std_msgs.msg import String
                topic = self.out_topic.rstrip('/') + '/top_debug'
                self._top_debug_pub = rospy.Publisher(topic, String, queue_size=2)
            except Exception as exc:
                rospy.logwarn('[carton_obb] 顶面诊断话题不可用 %s', exc)
        try:
            limit = int(rospy.get_param('~top_failure_limit', 0))
            if limit <= 0:
                return
            interval = float(rospy.get_param('~top_failure_interval_s', 1.))
            folder = _REPO_ROOT / 'log' / 'carton_top_failures' / time.strftime('%Y%m%d_%H%M%S')
            self._top_capture = TopFailureCapture(folder, _arr_to_bgr, limit=limit,
                                                   interval_s=interval)
            rospy.on_shutdown(self._top_capture.close)
            rospy.loginfo('[carton_obb] 顶面失败采样 %s 上限 %d 间隔 %gs', folder, limit, interval)
        except Exception as exc:
            rospy.logwarn('[carton_obb] 无法开启顶面失败采样 %s', exc)

    # ------------------------------------------------------------ 推理后端
    def _select_backend(self) -> None:
        """启动时选一次后端：**公共服务在就用它，不在就自己加载 ONNX**。

        ⚠️ 探测只做一次（`infer_mode=auto`）。公共服务的生命周期长于本节点时，
        中途起/停不会切换 —— 中途杀服务由 `_shared_fail_limit` 兜到本地后端。
        """
        if self.infer_mode == 'local':
            self._load_local()
            return
        if InferCartonObb is None:
            rospy.logwarn('[carton_obb] box_detection_msgs/InferCartonObb 没有编译进'
                          '当前工作空间 —— 无法使用公共服务，改用本地 ONNX。'
                          '（重编：catkin_make box_detection_msgs）')
            self._load_local()
            return

        try:
            rospy.wait_for_service(self.infer_service, timeout=self.infer_probe_s)
            self._service = rospy.ServiceProxy(self.infer_service, InferCartonObb)
            self._mode = 'shared'
            rospy.loginfo('[carton_obb] 使用公共 OBB 推理服务 %s（不再本地加载 ONNX）',
                          self.infer_service)
            return
        except rospy.ROSException:
            if self.infer_mode == 'shared':
                rospy.logerr('[carton_obb] ~infer_mode=shared 但 %s 在 %.1fs 内没有'
                             '出现 —— 退回本地 ONNX', self.infer_service,
                             self.infer_probe_s)
            else:
                rospy.loginfo('[carton_obb] 没发现公共推理服务 %s（等了 %.1fs）'
                              '—— 本地加载 ONNX', self.infer_service,
                              self.infer_probe_s)
        self._load_local()

    def _load_local(self) -> None:
        """加载本地 ONNX 会话。失败直接抛 —— 两条路都不可用时节点不该起来。"""
        if self._sess is not None:
            return
        try:
            import onnxruntime as ort
            providers = [p for p in ('CUDAExecutionProvider', 'CPUExecutionProvider')
                         if p in ort.get_available_providers()]
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 1          # 与 OMP_NUM_THREADS=1 同口径
            self._sess = ort.InferenceSession(self.model_path, sess_options=opts,
                                              providers=providers)
        except Exception as exc:                   # noqa: BLE001
            rospy.logerr('[carton_obb] 加载 %s 失败：%s', self.model_path, exc)
            raise
        self._in_name = self._sess.get_inputs()[0].name
        self._lock = threading.Lock()
        self._mode = 'local'
        rospy.loginfo('[carton_obb] onnxruntime %s，provider=%s，模型 %s',
                      ort.__version__, self._sess.get_providers()[0], self.model_path)

    def _infer_shared(self):
        """调公共服务 → `(dets, ms, source_header, (h, w))`。失败抛异常，由调用方处置。

        ⚠️ `nms_iou=1.0` 是**故意的**：让服务端不要 NMS。服务端只有 IoU 一条
        判据，而本地 `nms_rotated` 还有 IoMin（管小框套大框），且栅格化口径不同。
        这里要的是**与本地推理逐位一样**，所以去重只在本地做一次。
        """
        t0 = time.perf_counter()
        resp = self._service.call(confidence=self.conf, nms_iou=1.0)
        ms = (time.perf_counter() - t0) * 1000.0
        if not resp.success:
            raise RuntimeError(resp.message or 'service returned success=false')
        h, w = int(resp.image_height), int(resp.image_width)
        if h <= 0 or w <= 0:
            raise RuntimeError(f'service returned bad image size {w}x{h}')
        dets = dets_from_rotated_rects(
            resp.center_x, resp.center_y, resp.width, resp.height,
            resp.angle_deg, resp.scores, classes=resp.classes,
            orig_shape=(h, w), conf_thr=self.conf)
        return dets, ms, resp.source_header, (h, w)

    # ------------------------------------------------------------ 深度配对
    def _depth_for(self, stamp):
        """返回 (深度图, 光学系, 采集时间)。手持箱仅用本阶段且在同步容差内的帧。"""
        ts = float(stamp.to_sec()) if hasattr(stamp, 'to_sec') else stamp
        with self._depth_lock:
            exact = self._depth_by_stamp.get(ts)
            latest = self._depth
            if self._tracker is not None and exact is None:
                nearest = min((t for t in self._depth_by_stamp if t >= self._gate_stamp),
                              key=lambda t: abs(t - ts), default=None)
                if nearest is None or abs(nearest - ts) > self.sync_slop:
                    self._held_counts['no_sync_depth'] += 1
                    return None, '', 0.
                latest = self._depth_by_stamp[nearest]
        if exact is not None:
            self._depth_exact_hits += 1
            return exact
        if latest is not None:
            self._depth_fallbacks += 1
        return latest if latest is not None else (None, '', 0.)

    def _shared_failed(self) -> None:
        """共享服务失败：连续 `~shared_fail_limit` 次就切回本地 ONNX。

        ⚠️ 切换**单向**（服务挂了不会自动切回去）：中途起服务的场景由重启节点解决，
        自动切回会在两路之间来回跳，而两条路的数值口径虽然对齐，切换瞬间的时间窗
        里混着两帧来源不同的四角 —— 那正是要避免的。
        """
        if self._mode != 'shared':
            return
        self._shared_fail += 1
        if self._shared_fail < self.shared_fail_limit:
            return
        now = time.time()
        if now - self._last_shared_warn > 30.0:
            self._last_shared_warn = now
            rospy.logerr('[carton_obb] 公共推理服务 %s 连续失败 %d 次 —— 切回本地 ONNX'
                         '（本节点不再恢复共享模式，要恢复请重启）',
                         self.infer_service, self._shared_fail)
        self._service = None
        with self._gate_lock:
            self._mode = 'local'                   # 不再尝试服务（返回 early 的判据）
            self._top_colors.clear()
        try:
            self._load_local()
        except Exception as exc:                   # noqa: BLE001
            # 工作线程里抛出去会**静默杀死线程**（心跳随之停摆），所以这里必须接住。
            # `_load_local` 每帧会再试一次（模型文件可能刚补齐），不会卡死。
            rospy.logerr('[carton_obb] 共享服务失败后本地 ONNX 也加载不了（%s）——'
                         '本节点暂时没有可用后端，请检查 %s',
                         exc, self.model_path)
        self._shared_fail = 0

    # ------------------------------------------------------------------ 输入
    def _on_camera_info(self, msg):
        """记录顶面反投影所需的彩色相机内参。只记一次。

        ⚠️ 守卫不能省。没有 `if self.k is not None: return` 的话，这行会**以相机
        频率反复打印**（内参不变，等于纯噪声），把日志里真正要看的拒绝原因、
        耗时、心跳全淹掉。托盘节点同一处有这个守卫。
        """
        if self.k is not None:                     # 已经记过，不再打印
            return
        K = list(msg.K)
        self._camera_shape = (msg.height, msg.width)
        self._camera_frame = msg.header.frame_id
        self._distortion = list(msg.D)
        self._distortion_model = msg.distortion_model
        self.k = K
        rospy.loginfo('[carton_obb] 内参 fx=%.2f fy=%.2f cx=%.2f cy=%.2f frame=%s',
                      K[0], K[4], K[2], K[5], self._camera_frame)
        try:
            self._info_sub.unregister()            # 内参不变，收一帧就够
        except Exception:                          # noqa: BLE001
            pass

    def _on_depth(self, msg):
        try:
            d = _arr_to_depth_mm(msg, self.depth_scale)
        except Exception as exc:                   # noqa: BLE001
            rospy.logwarn_throttle(5.0, '[carton_obb] 深度解不了：%s', exc)
            return
        stamp = msg.header.stamp.to_sec()
        with self._depth_lock:
            self._depth = (d, msg.header.frame_id, stamp)
            if stamp > 0.0:
                self._depth_by_stamp[stamp] = self._depth
                while len(self._depth_by_stamp) > self._depth_hist:
                    self._depth_by_stamp.popitem(last=False)

    def _on_top_color(self, msg: Image) -> None:
        """只留托盘档的消息引用，解码放到工作线程。"""
        with self._gate_lock:
            if self._mode == 'shared' and self._detect_mode == 2 and msg.header.stamp:
                self._top_colors.append(msg)

    def _top_bgr_for(self, header: Header, shape: tuple) -> np.ndarray | None:
        """按共享服务的源帧精确匹配 ROS 时间戳，不借用相邻帧。"""
        with self._gate_lock:
            color = next((msg for msg in reversed(self._top_colors)
                          if msg.header.stamp == header.stamp
                          and msg.header.frame_id == header.frame_id
                          and (msg.height, msg.width) == shape), None)
        if color is None:
            return None
        try:
            return _arr_to_bgr(color)
        except Exception as exc:
            rospy.logwarn_throttle(5., '[carton_obb] 顶面彩色图解码失败，仅用深度：%s', exc)
            return None

    def _on_top_size(self, msg) -> None:
        """尺寸与门控分属两路，容许到达顺序相反。只接收本次开门附近的尺寸。"""
        stamp = msg.header.stamp.to_sec()
        size = (float(msg.vector.x), float(msg.vector.y))
        clear = size == (0., 0.)
        if not np.isfinite(stamp) or not (clear or all(np.isfinite(v) and v > 0 for v in size)):
            return
        with self._gate_lock:
            if stamp <= self._size_floor or abs(rospy.Time.now().to_sec() - stamp) > 1.:
                return
            self._size_floor = stamp
            if clear:
                self._stage_size = self._pending_size = None
            elif self._detect_mode == 0:
                self._pending_size = (stamp, size)
            elif self._detect_mode == 2:
                # 关闭和重开若在 ROS 队列中合并，不能跨箱混用上一阶段的滑窗。
                if self._stage_size is not None or stamp > self._gate_stamp + 1.:
                    self._generation += 1
                    self._gate_stamp = stamp
                    self._top_colors.clear()
                self._stage_size = size

    def _on_detect_mode(self, msg):
        """伺服节点广播的检测门控（2026-10-18）。

        `0` = 停；`>=1` = 有档位激活、要出数。⚠️ **纸箱在两种档位下都要**，
        所以判据是 `>=1` 而不是 `==2`（托盘检测器才认 `==2`）。
        """
        try:
            mode = int(msg.data)
        except (TypeError, ValueError):
            return
        active = mode >= 1
        with self._gate_lock:
            if mode == self._detect_mode:
                return  # 同档每秒重发的心跳不应打断跟踪
            self._detect_mode = mode
            self._top_colors.clear()
            self._gated_active = active
            if self._tracker is not None:
                self._gate_stamp = rospy.Time.now().to_sec()
                self._generation += 1
                self._stage_size = None
                if mode != 2:
                    self._size_floor = max(self._size_floor, self._gate_stamp)
                elif self._pending_size and abs(self._gate_stamp - self._pending_size[0]) <= 1.:
                    self._stage_size = self._pending_size[1]
                self._pending_size = None
        rospy.loginfo('[carton_obb] 检测门控：%s（mode=%d）',
                      '开 —— 开始出数' if active else '关 —— 待命，不出数', mode)

    def _on_synced(self, color_msg, depth_msg):
        if self._top_capture is not None and self._gated_active:
            header = color_msg.header
            self._top_capture.remember_color(header.stamp.to_sec(), header.frame_id, color_msg)
        try:
            item = (color_msg, depth_msg, self._generation)
            self.q.put_nowait(item)
        except queue.Full:
            self._n_dropped += 1
            try:
                self.q.get_nowait()
                self.q.put_nowait(item)
            except queue.Empty:
                pass

    # ------------------------------------------------------------------ 工作线程
    def _run(self):
        while not rospy.is_shutdown():
            try:
                color_msg, _depth_msg, generation = self.q.get(timeout=0.2)
            except queue.Empty:
                # ⚠️ 「相机停了 / 上游一个包都没来」走的就是这条路。**这里也要打
                # 心跳** —— 否则"什么都没收到"在日志上是一片空白，与"工作线程死了"
                # 长得一模一样，而这两件事的处理方式完全不同。
                self._heartbeat()
                continue
            now = time.monotonic()
            # ---- 门控 / 预热（2026-10-18）----------------------------------
            # 空闲时**不算**（省 GPU、不刷拒绝日志）；但启动后的第一帧要跑一次
            # 推理做预热 —— 首次推理实测 27.8s（CUDA 内核/显存初始化），
            # 这笔钱必须在启动时付掉，不能等到操作员 call 了服务才付。
            warm = False
            if not self._gated_active:
                if self._warmed:
                    self._heartbeat()
                    continue
                warm = True
            if self.max_rate > 0.0 and (now - self._last_pub) < 1.0 / self.max_rate:
                self._heartbeat()
                continue
            t0 = time.perf_counter()
            self._n_processed += 1
            src_header = color_msg.header
            img = None
            try:
                if self._mode == 'shared':
                    # 服务端用的是**它自己**缓存的最新帧，不是我们这一帧 ——
                    # 所以发布时必须用响应里的 `source_header`（与真实推理帧一致），
                    # 深度也按它的 stamp 去历史里找。
                    dets, infer_ms, src_header, (h, w) = self._infer_shared()
                    # 服务端帧率可能低于本节点的处理节奏：同一帧不重复进时间窗
                    # （重复帧会把平均值往同一帧上加权，等于缩小窗口）。
                    stamp_s = float(src_header.stamp.to_sec())
                    if self._tracker is None and stamp_s > 0.0 and stamp_s == self._last_src_stamp:
                        self._n_dup_frames += 1
                        self._heartbeat()
                        continue
                    self._last_src_stamp = stamp_s
                    self._shared_fail = 0
                else:
                    self._load_local()      # 上一步加载失败过的话在这里再试一次
                    img = _arr_to_bgr(color_msg)
                    x, r, pad = to_input_tensor(img, self.imgsz)
                    with self._lock:
                        raw = self._sess.run(None, {self._in_name: x})[0]
                    h, w = img.shape[:2]
                    dets = decode_obb(raw[0].T, r, pad, conf_thr=self.conf,
                                      orig_shape=(h, w))
            except Exception as exc:               # noqa: BLE001
                rospy.logwarn_throttle(5.0, '[carton_obb] 推理失败（%s）：%s',
                                       self._mode, exc)
                self._last_reject = f'infer_failed:{exc}'
                backend = self._mode
                self._shared_failed()
                if self._tracker is not None:
                    # 服务失败时没有可信的源时间戳，不能拿触发帧冒充空检测。
                    self.win.reset()
                    self._tracker.clear_pending()
                    if self._mode != backend:
                        self._tracker = HeldBoxTracker()
                self._heartbeat()
                continue
            if warm:
                self._warmed = True
                self._last_good_ms = (time.perf_counter() - t0) * 1000.0
                rospy.loginfo('[carton_obb] 预热完成（首次推理 %.0fms，后端=%s）—— '
                              '待命，call /pallet_servo/slot 之后才开始出数',
                              self._last_good_ms, self._mode)
                self._heartbeat()
                continue

            # 入队、推理、发包之间均可能切档。只有工作线程写跟踪历史和滑窗。
            if self._tracker is not None:
                stamp_s = src_header.stamp.to_sec()
                if generation != self._generation or stamp_s < self._gate_stamp:
                    self._held_counts['old_gate'] += 1
                    self._heartbeat()
                    continue
                state = self._tracker.begin(stamp_s, (h, w), generation)
                if state == 'skip':
                    self._n_dup_frames += 1
                    self._heartbeat()
                    continue
                if state == 'reset':
                    self.win.reset()
                    self._held_counts['reset'] += 1

            # 两类模型：held 与 neighbor 必须分别保留，不能被对方压掉。
            dets = nms_rotated(dets, self.nms_iou, (h, w), iomin_thr=self.nms_iomin,
                               class_aware=True)

            depth, depth_frame, depth_stamp = self._depth_for(src_header.stamp)
            if self._tracker is not None and depth is not None and depth.shape != (h, w):
                self._held_counts['depth_shape'] += 1
                depth = None
            best = None
            best_score = None
            best_parts = None
            # 候选池：held 模式只给 held 打分，neighbor 不参与；score 模式全量。
            pool = dets
            if self.select_mode == 'held':
                pool = [d for d in dets if int(d.get('class_id', 0)) == int(self.held_class)]
            if pool:
                ref_uv = (w / 2.0, float(h))
                zs = [sample_depth_mm(depth, d['box_uv'], half=self.depth_patch,
                                    z_near=self.z_near, z_far=self.z_far)
                    for d in pool]
                cand = score_candidates(pool, ref_uv, zs, w_dcenter=self.w_dcenter,
                                        w_area=self.w_area, w_depth=self.w_depth,
                                        d_near=self.d_near, d_far=self.d_far,
                                        z_near=self.z_near, z_far=self.z_far)
                best, best_score, best_parts = max(cand, key=lambda t: t[1])
                if self._tracker is not None:
                    selected = self._tracker.select(cand)
                    if selected is not None and selected is not best:
                        self._held_counts['associated'] += 1
                    best, best_parts = selected, None

            if best is None:
                self._n_empty += 1
                # ⚠️ **候选数必须进日志**：只写"没检到箱子"排查不了 ——
                # `n_after_nms=0` 是网络一个框都没出（模型/输入的问题），
                # `>0` 则是出了框但没有 held 类 / 被选箱或深度过滤掉了，
                # 两条完全不同的排查路线，而这个数本来就在手上。
                if self._tracker is not None:
                    self._tracker.clear_pending()
                    self._reject_held(src_header, generation,
                                      'held_degenerate' if pool else 'no_held_class')
                elif self.select_mode == 'held':
                    self._last_reject = (
                        f'no_held_class,n_after_nms={len(dets)}')
                    rospy.loginfo_throttle(
                        5.0, '[carton_obb] 本帧没有 held 类（累计 %d 帧，'
                             'NMS 后候选 %d 个，held_class=%d）',
                        self._n_empty, len(dets), self.held_class)
                else:
                    self._last_reject = f'no_detection,n_after_nms={len(dets)}'
                    rospy.loginfo_throttle(
                        5.0, '[carton_obb] 本帧没检到箱子（累计 %d 帧，'
                             'NMS 后候选 %d 个）', self._n_empty, len(dets))
                if self._tracker is None and self.publish_empty:
                    self._publish_empty(src_header)
                self._heartbeat()
                continue

            # ---- 深度下沿修正（默认关，需要时开）---------------------------
            # 现场问题：手持箱相对相机静止，但模型下边会跳到下方背景上。
            # 用框内箱体与下方背景的深度跳变把下边收回去；找不到跳变就不动。
            # 必须在时间窗 push 之前改，窗口才会用修正后的四角。
            model_quad = best['corners_uv']
            if self.refine_bottom:
                nc, rinfo = refine_bottom_by_depth(
                    depth, best['corners_uv'], step=self.refine_step,
                    band_px=self.refine_band, jump_mm=self.refine_jump,
                    min_shrink_px=self.refine_min_shrink,
                    z_near=self.z_near, z_far=self.z_far)
                if (nc is not None and self._tracker is not None
                        and not plausible_refinement(model_quad, nc)):
                    self._held_counts['depth_guard'] += 1
                    rospy.loginfo_throttle(
                        2.0, '[carton_obb] 放弃异常深度修正 stamp=%.6f 下沿 %.1f -> %.1fpx',
                        stamp_s, float(model_quad[:2, 1].mean()), float(nc[:2, 1].mean()))
                    nc = None  # 放弃异常修正，原始模型框仍须通过帧间检查
                if nc is not None:
                    best['corners_uv'] = nc
                    best['box_uv'] = [float(nc[:, 0].min()), float(nc[:, 1].min()),
                                      float(nc[:, 0].max()), float(nc[:, 1].max())]
                    rospy.logdebug_throttle(
                        5.0, '[carton_obb] 深度下沿修正 %.1f -> %.1fpx'
                             '（y_new=%.1f，%s）',
                        rinfo['h_before'], rinfo['h_after'],
                        rinfo['y_new'], rinfo['reason'])

            use_top = False
            inspect_top = self.refine_top and self._detect_mode in (1, 2)
            if self._tracker is not None:
                baseline = best['corners_uv']
                top = None
                if inspect_top:
                    top = self._refine_held_top(baseline, depth, depth_frame, depth_stamp,
                                                src_header, bgr=img)
                use_top, reason = self._tracker.check_with_top(
                    model_quad, baseline, top, guard_switch=inspect_top and self._detect_mode == 2)
                # 两种来源的右边中点可能相差十余像素。断开滑窗并通知伺服清除连续
                # 收敛计数。若已因拒绝帧清窗，则直接从本帧新来源重新开始。
                if (not reason and inspect_top and self._detect_mode == 2
                        and self.win.n_slots and self._window_top != use_top):
                    reason = 'held_source_changed'
                if inspect_top and generation == self._generation:
                    self._top_last['tracking'] = reason or (
                        'accepted' if use_top else 'pending' if top is not None else 'fallback')
                    self._report_top(model_quad, baseline, top, depth, depth_frame, depth_stamp,
                                     src_header, generation)
                if reason:
                    self._reject_held(src_header, generation, reason)
                    self._heartbeat()
                    continue
                if use_top:
                    best['corners_uv'] = top
                    best['box_uv'] = [*top.min(axis=0), *top.max(axis=0)]
                elif top is not None:
                    self._held_counts['top_pending'] += 1
                self._window_top = use_top
            out = self.win.push(best['corners_uv'], best['confidence'])
            if out is None:
                self._heartbeat()
                continue                           # 不是处理槽
            ms = (time.perf_counter() - t0) * 1000.0
            # `best` 仍是 NMS 候选中的同一对象，关联时不删除或重排邻箱。
            #    一起发出去，下游的邻居伺服要靠它找上/侧邻居的框（见
            #    `box_detection_msgs/BoxDetection.msg` 的 `candidates_uv` 段）。
            with self._gate_lock:
                current = generation == self._generation
                if current:
                    if use_top:
                        self._held_counts['top_accepted'] += 1
                        self._held_counts['top_accepted_' + self._top_last['mode']] += 1
                    elif inspect_top:
                        self._held_counts['top_published_baseline'] += 1
                    self._last_good_ms = ms
                    self._last_reject = None
                    self._publish(out, best, dets, ms, src_header)
            if not current:
                self._held_counts['old_gate'] += 1
                self._heartbeat()
                continue
            if ms > self.queue_warn_ms and time.time() - self._last_warn > 5.0:
                self._last_warn = time.time()
                rospy.logwarn('[carton_obb] 本帧 %.0fms，超过 %.0fms（丢帧 %d）',
                              ms, self.queue_warn_ms, self._n_dropped)
            # 逐帧成功摘要降到 DEBUG：默认 INFO 下每 2s 一条长行是现场主要噪声源；
            # 存活/频率由下面的 `_heartbeat()` 负责，异常仍有 WARNING。
            if best_parts is None:
                rospy.logdebug_throttle(
                    2.0, '[carton_obb] %.1fms held cls=%d conf=%.3f '
                         '本帧 %d 个候选，发布 %d 次',
                    ms, int(best.get('class_id', 0)), best['confidence'],
                    len(dets), self._n_pub)
            else:
                rospy.logdebug_throttle(
                    2.0, '[carton_obb] %.1fms score=%.3f（距下中 %.2f（%.0fpx）面积归一 %.2f '
                         '深度 %.2f）本帧 %d 个候选，发布 %d 次',
                    ms, best_score, best_parts['d_center'], best_parts['d_px'],
                    best_parts['area_norm'],
                    -1.0 if best_parts['depth'] is None else best_parts['depth'],
                    len(dets), self._n_pub)
            self._heartbeat()

    def _refine_held_top(self, baseline: np.ndarray, depth, frame: str, stamp: float,
                         header: Header, bgr: np.ndarray | None = None):
        """生成精修候选，原框保留给关联和跳变检查。"""
        t0 = time.perf_counter()
        dt = stamp - header.stamp.to_sec()
        quad = None
        rgb_matched = False
        with self._gate_lock:
            allow_partial = self._detect_mode == 2
            size = self.top_size_mm or (self._stage_size if allow_partial else None)
        if depth is None:
            info = {'reason': 'no_depth'}
        elif not np.isfinite(dt) or abs(dt) > .020:
            info = {'reason': 'depth_skew'}
        elif self.k is None or self._camera_shape != depth.shape:
            info = {'reason': 'no_intrinsics'}
        elif not frame or frame != header.frame_id or frame != self._camera_frame:
            info = {'reason': 'unaligned'}
        elif self._distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
            info = {'reason': 'bad_distortion'}
        else:
            if allow_partial:
                if bgr is None:
                    bgr = self._top_bgr_for(header, depth.shape)
                rgb_matched = bgr is not None and bgr.shape == depth.shape + (3,)
                self._held_counts['top_rgb_hit' if rgb_matched else 'top_rgb_miss'] += 1
            try:
                quad, info = refine_top_by_depth(
                    depth, baseline, self.k, distortion=self._distortion,
                    z_near=self.z_near, z_far=self.z_far, expected_size_mm=size,
                    allow_partial=allow_partial, bgr=bgr if rgb_matched else None)
            except Exception as exc:
                rospy.logwarn_throttle(5., '[carton_obb] 顶面精修异常，保留原框：%s', exc)
                info = {'reason': 'error'}
        if quad is not None and info.get('bottom_anchored'):
            self._held_counts['top_anchored'] += 1
        if info.get('rgb_applied'):
            self._held_counts['top_rgb_applied'] += 1
        for edge in info.get('missing_edges', ()):
            self._held_counts['top_missing_' + edge] += 1
        self._held_counts['top_' + info['reason']] += 1
        info.setdefault('mode', 'fallback')
        self._top_last = dict(info, stamp=header.stamp.to_sec(), rgb_matched=rgb_matched,
                              expected_size_mm=size,
                              depth_dt_ms=round(dt * 1000, 2) if depth is not None else None,
                              ms=round((time.perf_counter() - t0) * 1000, 2))
        return quad

    def _report_top(self, raw, baseline, top, depth, depth_frame, depth_stamp,
                    header: Header, generation: int) -> None:
        """诊断按推理源图像的时间戳关联。只传小型元数据，图像解码和写盘在后台。"""
        try:
            capture = (self._top_capture is not None and depth is not None and self.k is not None
                       and self._top_last['tracking'] not in ('accepted', 'pending')
                       and self._camera_shape == depth.shape and self._camera_frame == depth_frame)
            publish = self._top_debug_pub is not None and self._top_debug_pub.get_num_connections()
            if not capture and not publish:
                return
            data = dict(self._top_last, generation=generation, frame_id=header.frame_id,
                        raw_uv=raw.tolist(), baseline_uv=baseline.tolist(),
                        refined_uv=None if top is None else top.tolist())
            if capture:
                sample = dict(data, K=self.k, D=self._distortion, distortion_model=self._distortion_model,
                              depth_stamp=depth_stamp, depth_frame=depth_frame,
                              z_near=self.z_near, z_far=self.z_far,
                              allow_partial=self._detect_mode == 2)
                if self._top_capture.submit(depth, sample):
                    self._held_counts['top_capture_queued'] += 1
            if publish:
                self._top_debug_pub.publish(json.dumps(data, allow_nan=False, separators=(',', ':')))
        except Exception as exc:
            rospy.logwarn_throttle(5., '[carton_obb] 顶面诊断失败 %s', exc)

    def _reject_held(self, header: Header, generation: int, reason: str) -> None:
        """不跨拒绝帧平均，显式通知事件伺服中断连续收敛计数。"""
        self.win.reset()
        self._last_reject = reason
        self._held_counts[reason] += 1
        with self._gate_lock:
            # mode=3 只做托盘标定，通常手上没有箱子，沿用标定时的空帧发布设置。
            if generation == self._generation and (self._detect_mode != 3 or self.publish_empty):
                self._publish_empty(header, reason)

    def _heartbeat(self):
        """**周期心跳** —— 每 `~heartbeat_s` 秒一行，**无论成功、没检到、还是没数据**。

        ⚠️ **为什么必须有**：本节点原来的日志点全是一次性的（启动那几行）或只在
        异常/节流时才打 —— 于是「**一切正常**」与「**工作线程死了 / 相机停了**」
        在日志上**长得一模一样**：都是什么都不打。托盘那条链 2026-09-29 就是这么
        被卡过一次（首帧之后一片安静，分不清在跑还是挂了），它补了心跳，**这条没有**。

            proc=123 pub=120 empty=3 drop=456  最近一帧 21ms  最近一次发布 0.9s 前
              最近一次拒绝：no_detection,n_after_nms=0

        `pub` 在涨 = 在发布；`proc` 涨而 `pub` 不涨 = 在拒（第二行给原因）；
        **`proc` 都不涨 = 线程死了或相机停了**；`drop` 一直涨是正常的
        （30Hz 相机配 10Hz 输出），只要 `pub` 也在涨就不用管。

        `~heartbeat_s <= 0` = 关掉。
        """
        if self.heartbeat_s <= 0.0:
            return
        now = time.time()
        if now - self._last_heartbeat < self.heartbeat_s:
            return
        self._last_heartbeat = now
        # `_last_pub` 是 monotonic 的，别和 time.time() 混用（两个时基不可比）
        stale = (f'{time.monotonic() - self._last_pub:.1f}s' if self._last_pub
                 else '从未')
        last_ms = self._last_good_ms if self._last_good_ms is not None else 0.0
        # 门控状态必须进心跳：空闲时 `proc` 不涨、`pub` 不涨，与"线程死了"
        # 在日志上长得一模一样 —— 这一格把它们分开（2026-10-18）。
        gate = ''
        if self.gated:
            gate = (' 门控=' + ('开' if self._gated_active
                                else ('关（已预热，待命）' if self._warmed
                                      else '关（预热中）')))
        # 后端（local / shared）也进心跳：两路的耗时口径不同（shared 含 ROS 往返），
        # 现场对比"为什么这帧慢了"第一件事就是确认走的是哪条路。
        rospy.loginfo(
            '[carton_obb] proc=%d pub=%d empty=%d drop=%d  最近一帧 %.0fms  '
            '最近一次发布 %s 前%s 后端=%s%s',
            self._n_processed, self._n_pub, self._n_empty, self._n_dropped,
            last_ms, stale, gate, self._mode,
            (f' held={dict(self._held_counts)}' if self._tracker is not None else '')
            + (f' top_last={self._top_last}' if self._top_last else ''))
        if self._last_reject:
            rospy.loginfo('[carton_obb]   最近一次拒绝：%s', self._last_reject)

    # ------------------------------------------------------------------ 发布
    def _publish(self, out: dict, best: dict, dets, ms: float, header) -> None:
        corners = np.asarray(out['corners_uv'], np.float64)
        us = corners[:, 0]
        vs = corners[:, 1]
        u0, v0, u1, v1 = float(us.min()), float(vs.min()), float(us.max()), float(vs.max())

        m = BoxDetection()
        # **沿用图像的时间戳与 frame_id** —— 下游靠它跟托盘位姿配对，不做时间换算
        m.header = Header(stamp=header.stamp, frame_id=header.frame_id)
        m.corners_uv = [Point32(float(u), float(v), 0.0) for u, v in corners]
        m.valid = True
        m.source = out['source']                    # 'single' / 'window'（OBB 没有兜底档）
        m.n_used = int(out['n_used'])
        m.n_slots = int(out['n_slots'])
        m.n_failed = int(out['n_slots'] - out['n_used'])
        m.spread_px = float(out['spread_px'])
        m.angle_deg = angle_deg_from_corners(corners)
        m.box_uv = [Point32(u0, v0, 0.0), Point32(u1, v1, 0.0)]   # [0]=左上 [1]=右下
        m.latency_ms = float(ms)
        # OBB 没有「整框转 90°」那个歧义，旧的朝向先验一并去掉 —— 恒为空串。
        m.orientation = ''
        m.rejects = ''
        # 候选框（老字段之后**追加**，老消费方不读）。**扁平存放**：每个候选
        # 4 个点一组，组内顺序与 `corners_uv` 相同（右下 → 左下 → 左上 → 右上）。
        # `dets` 里**含** `best` 那一个（`best` 就是 `dets` 中的同一对象），
        # 所以这里遍历 `dets` 即可，既不重复也不遗漏。
        m.candidates_uv = [
            Point32(float(u), float(v), 0.0)
            for d in dets for u, v in np.asarray(d['corners_uv'], np.float64)
        ]
        m.candidates_conf = [float(d['confidence']) for d in dets]
        self.pub.publish(m)
        self._last_pub = time.monotonic()
        self._n_pub += 1

    def _publish_empty(self, header, reason: str = 'no_detection') -> None:
        """发一帧 `valid=false`。`header` 是**实际参与推理那一帧**的 header。"""
        m = BoxDetection()
        m.header = Header(stamp=header.stamp, frame_id=header.frame_id)
        m.corners_uv = [Point32(0.0, 0.0, 0.0)] * 4
        m.valid = False
        m.source = ''
        m.spread_px = -1.0
        m.box_uv = [Point32(0.0, 0.0, 0.0)] * 2
        m.rejects = reason
        # 空帧没有候选：**空数组**（不是 `None`）。下游按 `len(candidates_uv) / 4`
        # 判候选数，空数组与"生产者没填这个字段"在老消费方那边是同一件事。
        m.candidates_uv = []
        m.candidates_conf = []
        self.pub.publish(m)


def main():
    rospy.init_node('carton_obb_detect')
    _init_unified_logging('_carton')
    CartonObbNode()
    rospy.spin()


if __name__ == '__main__':
    main()

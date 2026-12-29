"""用配准深度精修手持箱顶面。输入输出顺序均为右下、左下、左上、右上。

只在当前帧的 OBB 附近找边。空洞、吸盘（前景）和图像边界均不能充当箱外背景。
四边独立找证据。已知箱型且有同帧 RGB 时，可由顶面、上边和一条侧边恢复两个上角。
下沿缺测时不移动下角，不能用遮挡轮廓推测下边或旋转角。
失败返回 None 和原因，调用方保留原来的 OBB / 深度下沿修正结果。
"""
from __future__ import annotations

from typing import NamedTuple, Optional, Sequence, Tuple

import cv2
import numpy as np


_PLANE_TOL_MM = 12.0
_BACKGROUND_MM = 35.0
# 固定采样和假设使重放同一帧时结果一致，工作量不随框面积增长。
_GRID_X, _GRID_Y = np.meshgrid(np.linspace(.10, .90, 24), np.linspace(.08, .92, 18))
_TRIPLES = np.random.default_rng(0).integers(0, _GRID_X.size, (96, 3))
_PROFILES = np.linspace(.10, .90, 32)
_HALF_STEP = (_PROFILES[1] - _PROFILES[0]) / 2
_EDGES = ('bottom', 'left', 'top', 'right')


class _EdgeFit(NamedTuple):
    line: Optional[np.ndarray]
    count: int
    start: float
    end: float
    residual_px: Optional[float]
    gap_px: Optional[float] = None
    rgb_support: int = 0
    rgb_shift_px: Optional[float] = None


def _rays(uv, k, distortion):
    """去畸变的相机射线，第三维为 1，乘以轴向深度得到毫米坐标。"""
    xy = cv2.undistortPoints(uv.reshape(-1, 1, 2), k, distortion).reshape(-1, 2)
    return np.column_stack((xy, np.ones(len(xy))))


def _sample(depth, uv):
    # 半像素统一向右下取整，避免 rint 偶数舍入在水平/垂直剖面上隔点漏采。
    xy = np.floor(uv + .5).astype(np.int32)
    x, y = xy[..., 0], xy[..., 1]
    valid = (x >= 0) & (x < depth.shape[1]) & (y >= 0) & (y < depth.shape[0])
    z = np.zeros(x.shape, dtype=np.float64)
    z[valid] = depth[y[valid], x[valid]]
    z[~np.isfinite(z) | (z >= 65535)] = 0
    return z


def _fit_plane(depth, q, k, distortion, near, far, info):
    uv = (q[2] + _GRID_X[..., None] * (q[3] - q[2])
          + _GRID_Y[..., None] * (q[1] - q[2]))
    z = _sample(depth, uv).ravel()
    valid = (z >= near) & (z <= far) & (z > 0)
    if valid.sum() < .35 * z.size:
        return None

    # RANSAC 找主平面，随后用全部内点拟合。避免吸盘和手臂主导最小二乘解。
    points = _rays(uv, k, distortion) * z[:, None]
    a, b, c = points[_TRIPLES].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    usable = valid[_TRIPLES].all(axis=1) & (lengths > 1.)
    if not usable.any():
        return None
    normals = normals[usable] / lengths[usable, None]
    distances = np.sum(normals * a[usable], axis=1)
    support = (np.abs(normals @ points.T - distances[:, None]) <= _PLANE_TOL_MM) & valid
    mask = support[support.sum(axis=1).argmax()]
    info['plane_ratio'] = round(float(mask.mean()), 3)
    if mask.mean() < .35 or mask.sum() < .5 * valid.sum():
        return None
    # 平面必须跨越箱体。窄条、单个角或一只吸盘都不能独立定平面。
    if min(np.ptp(_GRID_X.ravel()[mask]), np.ptp(_GRID_Y.ravel()[mask])) < .55:
        return None
    pts = points[mask]
    center = pts.mean(axis=0)
    normal = np.linalg.svd(pts - center, full_matrices=False)[2][-1]
    if normal[2] < 0:
        normal = -normal
    offset = float(center @ normal)
    if offset < .35 * np.linalg.norm(center):
        return None
    return normal, offset


def _rgb_offset(bgr, line, points, fractions, scale, *, radius_px=7, min_span=.25,
                min_contrast=25):
    """只沿深度直线的法向微调，正值朝箱内。局部纹理或单个强梯度不能决定偏移。"""
    normal = line[:2]
    centers = points - (points @ line[:2] + line[2])[:, None] * line[:2]
    radius = round(radius_px * scale)
    offsets = np.arange(-radius - 1, radius + 2)
    xy = centers[:, None] + offsets[:, None] * normal
    valid = ((xy >= 0) & (xy < np.array(bgr.shape[1::-1]) - 1)).all(axis=(1, 2))
    colors = cv2.remap(bgr, xy.astype(np.float32), None, cv2.INTER_LINEAR).astype(np.float32)
    contrast = np.linalg.norm(colors[:, 2:] - colors[:, :-2], axis=2)
    peak = contrast.max(axis=1)
    strong = valid & (peak >= min_contrast)
    required = max(8, .5 * len(points))
    if strong.sum() < required:
        return 0, None
    # 按剖面归一化，避免高对比度胶带、邻箱压过多数较弱的箱边。
    votes = contrast / np.maximum(peak[:, None], min_contrast)
    best = votes[strong].mean(axis=0).argmax()
    if best == 0 or best == 2 * radius:
        return 0, None
    within = abs(np.arange(2 * radius + 1) - best) <= 2 * scale
    consistent = strong & (votes[:, within].max(axis=1) >= .7)
    count = int(consistent.sum())
    if count < required or np.ptp(fractions[consistent]) < min_span:
        return count, None
    weights = votes[consistent][:, within].mean(axis=0)
    shift = np.average(offsets[1:-1][within], weights=weights)
    return count, round(float(shift), 2)


def _color_boundary(a, b, depth, plane, k, distortion, bgr, scale, *, side):
    """沿预测边寻找同帧轮廓。只让内侧有实测箱面的剖面投票，排除吸盘和近景。"""
    edge = b - a
    length = np.linalg.norm(edge)
    if length < 24 * scale:
        return None
    inward = np.array([-edge[1], edge[0]]) / length
    line = np.r_[inward, -inward @ a]
    fractions = np.linspace(.04, .96, 64)
    pts = a + fractions[:, None] * edge
    radius = 12 if side else 7
    probes = pts[:, None] + np.arange(-radius, radius + 9, 2)[:, None] * scale * inward
    z = _sample(depth, probes)
    normal, offset = plane
    # 短剖面端点间插值，避免对每个深度像素去畸变。
    ends = (_rays(probes[:, [0, -1]], k, distortion) @ normal).reshape(-1, 2)
    distance = np.linspace(ends[:, 0], ends[:, 1], z.shape[1], axis=1) * z - offset
    inside = (np.abs(distance[:, -4:]) <= _PLANE_TOL_MM).sum(axis=1) >= 2
    foreground = ((z > 0) & (distance < -_PLANE_TOL_MM)).any(axis=1)
    usable = inside & ~foreground
    if usable.sum() < 8:
        return None
    # 等高邻箱间的接缝较弱，须跨越更大的范围，并受到箱型尺寸和侧边约束。
    _, shift = _rgb_offset(bgr, line, pts[usable], fractions[usable], scale,
                           radius_px=radius, min_span=.12 if side else .35,
                           min_contrast=25 if side else 10)
    if shift is None:
        return None
    line[2] -= shift
    return line


def _project_side(vertex, down, height, left, k, distortion):
    """按四角的绕行方向投影一条侧边，保证图像法向指向箱内。"""
    points = np.array([vertex, vertex + height * down])
    if not np.isfinite(points).all() or np.min(points[:, 2]) <= 0:
        return None
    zero = np.zeros(3)
    uv = cv2.projectPoints(points, zero, zero, k, distortion)[0].reshape(2, 2)
    return uv[::-1] if left else uv


def _recover_upper(fits, q, depth, plane, k, distortion, bgr, scale, expected_size_mm, info):
    """单侧遮挡时以可靠侧边、上边和顶面法向约束两个上角，始终保留原下沿。"""
    def reliable(i):
        fit = fits[i]
        # _edge_line 已检查 10 个内点、60% 内点率和 40% 覆盖。这里再要求
        # 实测从靠近上角的一段延伸到中部，不用底部短距离观测外推上角。
        return (fit.line is not None and fit.residual_px <= 1.9 * scale and
                ((fit.start <= .44 and fit.end >= .65) if i == 1
                 else (fit.start <= .35 and fit.end >= .56)))

    def measured(fit):
        return fit.line - [0., 0., fit.rgb_shift_px or 0.]

    sides = [i for i in (1, 3) if reliable(i)]
    if not sides or np.max(q[:2, 1]) > depth.shape[0] + .25 * np.linalg.norm(q[1] - q[2]):
        return None
    anchor = max(sides, key=lambda i: fits[i].count)
    side = measured(fits[anchor])
    left = anchor == 1
    lower_index = 1 if left else 0
    if abs(side[:2] @ q[lower_index] + side[2]) > 18 * scale:
        return None
    top = fits[2]
    top_rgb = top.line is None or top.start > .35 or top.end < .65
    if top_rgb:
        upper = _color_boundary(q[2], q[3], depth, plane, k, distortion, bgr, scale, side=False)
        if upper is None:
            return None
    else:
        upper = measured(top)
    # 在相机三维坐标中恢复矩形方向，不能在图像上直接平移斜边。
    normal, offset = plane
    corner = np.cross(side, upper)
    if abs(corner[2]) < .6:
        return None
    upper_uv = q[2:] - (q[2:] @ upper[:2] + upper[2])[:, None] * upper[:2]
    rays = _rays(np.vstack((q[:2], upper_uv, corner[:2] / corner[2])), k, distortion)
    denom = rays @ normal
    if np.any(denom <= .1):
        return None
    xyz = rays * (offset / denom)[:, None]
    across = xyz[3] - xyz[2]
    length = np.linalg.norm(across)
    if length < 1.:
        return None
    across /= length
    down = np.cross(normal, across)
    width = (xyz[0] - xyz[1]) @ across
    height = (xyz[:2].mean(axis=0) - xyz[4]) @ down
    if min(width, height) < 1.:
        return None
    size = np.asarray(expected_size_mm, dtype=float)
    if size.shape != (2,) or not np.isfinite(size).all() or np.any(size <= 0):
        return None
    if (width > height) != (size[0] > size[1]):
        size = size[::-1]
    if np.any(abs(np.array([width, height]) / size - 1) > .10):
        return None
    width, height = size

    # 从同侧下角向上投影出窄带，只在上部 40% 再定位一次，减少下部地面、
    # 手臂和深度空洞对侧边斜率的影响。没有可靠颜色证据时沿用深度交点。
    vertex = xyz[4]
    seed = vertex + across * ((xyz[lower_index] - vertex) @ across)
    upper_span = .40 * height
    uv = _project_side(seed, down, upper_span, left, k, distortion)
    if uv is None:
        return None
    local = _color_boundary(*uv, depth, plane, k, distortion, bgr, scale, side=True)
    # 当实测侧边已贴合下角投影时，远离该投影的强色边更可能来自邻箱。
    origin = uv[1 if left else 0]
    if (local is not None and abs(local[:2] @ origin + local[2]) > 7 * scale
            and abs(side[:2] @ origin + side[2]) < 4 * scale):
        local = None
    if local is not None:
        cross = np.cross(local, upper)
        if abs(cross[2]) < .6:
            return None
        point = cross[:2] / cross[2]
        ray = _rays(point, k, distortion)[0]
        if ray @ normal <= .1:
            return None
        vertex = ray * (offset / (ray @ normal))
        side = local

    # 只沿已知物理宽度恢复对侧。RGB 可以小幅移动它，不能改变下角。
    opposite = vertex + (width if left else -width) * across
    uv = _project_side(opposite, down, upper_span, not left, k, distortion)
    if uv is None:
        return None
    other = _color_boundary(*uv, depth, plane, k, distortion, bgr, scale, side=True)
    if other is None:
        other = np.cross(np.r_[uv[0], 1.], np.r_[uv[1], 1.])
        norm = np.linalg.norm(other[:2])
        if norm < 1.:
            return None
        other /= norm
        method = 'size'
    else:
        # 对侧没有可靠的深度锚点。用 Cauchy 权重抑制错配，640×480 时
        # 即使邻箱边缘进入搜索带，也最多移动几何预测 2 px。
        shift = other[:2] @ uv[0] + other[2]
        other[2] -= shift * (1 - 1 / (1 + (shift / (4 * scale)) ** 2))
        method = 'rgb'
    info.update(anchor_edge=_EDGES[anchor], recovered_edge=_EDGES[4 - anchor],
                recovery=method, top_from_rgb=top_rgb, anchor_from_rgb=local is not None,
                rgb_applied=bool(top_rgb or local is not None or method == 'rgb'
                                 or fits[anchor].rgb_shift_px or top.rgb_shift_px))
    return [None, side, upper, other] if anchor == 1 else [None, other, upper, side]


def _edge_line(uv, depth, plane, k, distortion, scale, allow_partial, bgr):
    """沿 32 条从外向内的剖面找远背景到顶面的跃迁，保留弱边的诊断信息。"""
    normal, offset = plane
    z = _sample(depth, uv)
    # 短剖面内插值射线与法向的点积。无畸变时严格线性，有畸变时每半段各取两端。
    mid = uv.shape[1] // 2
    anchors = (_rays(uv[:, [0, mid, -1]], k, distortion) @ normal).reshape(-1, 3)
    left = np.linspace(anchors[:, 0], anchors[:, 1], mid, endpoint=False, axis=1)
    right = np.linspace(anchors[:, 1], anchors[:, 2], uv.shape[1] - mid, axis=1)
    distance = np.hstack((left, right)) * z - offset
    on = (z > 0) & (np.abs(distance) <= _PLANE_TOL_MM)
    far = distance > _BACKGROUND_MM
    # j 内侧 4 点中至少 3 点在平面。码垛档额外允许跨越配准造成的单侧空洞，
    # 仍须见到两个真实背景点，且不能穿过前景。保留短窗，避免误伤近邻遮挡。
    def counts(mask, length):
        sums = np.cumsum(mask, axis=1, dtype=np.int32)
        sums[:, length:] -= sums[:, :-length]
        return sums

    def background(length, blocked):
        return (counts(far, length) >= 2) & (counts(blocked, length) == 0)

    outside_ok = background(10, (z > 0) & (distance < -_PLANE_TOL_MM))
    if allow_partial:
        # 长窗内只允许远背景和无效深度，避免跨过另一层物体表面。
        outside_ok |= background(round(24 * scale), (z > 0) & ~far)
    jumps = on[:, 1:-3] & (counts(on, 4)[:, 4:] >= 3) & outside_ok[:, :-4]
    rows = np.flatnonzero(jumps.any(axis=1))
    if len(rows) < 10:
        return _EdgeFit(None, len(rows), float(_PROFILES[rows[0]]) if len(rows) else 0.,
                        float(_PROFILES[rows[-1]]) if len(rows) else 0., None)
    cols = jumps[rows].argmax(axis=1) + 1
    outside = np.where(far[rows] & (np.arange(far.shape[1]) < cols[:, None]),
                       np.arange(far.shape[1]), -1).max(axis=1)
    gaps = cols - outside - 1
    # 码垛时空洞多在箱外，取中点会把边外推半个空洞。统一用首个稳定箱面像素边界。
    outer = cols - 1 if allow_partial else outside
    edge = (uv[rows, cols] + uv[rows, outer]) / 2
    vx, vy, x, y = cv2.fitLine(edge, cv2.DIST_HUBER, 0, .01, .01).ravel()
    good = np.abs((edge - (x, y)) @ np.array([-vy, vx])) <= 2.5 * scale
    inliers = _PROFILES[rows[good]]
    count = len(inliers)
    if count < 2:
        return _EdgeFit(None, count, 0., 0., None)
    start, end = float(inliers[0]), float(inliers[-1])
    vx, vy, x, y = cv2.fitLine(edge[good], cv2.DIST_L2, 0, .01, .01).ravel()
    line = np.array([-vy, vx, vy * x - vx * y], dtype=float)
    residual = edge[good] @ line[:2] + line[2]
    rms = float(np.sqrt(np.mean(residual ** 2)))
    rgb_support, shift = 0, None
    if count < max(10, .6 * len(rows)) or end - start < .40:
        line = None
    elif bgr is not None:
        if line[:2] @ (uv[0, 1] - uv[0, 0]) < 0:
            line = -line
        rgb_support, shift = _rgb_offset(bgr, line, edge[good], inliers, scale)
    return _EdgeFit(line, count, start, end, round(rms, 3), float(np.median(gaps[good])),
                    rgb_support, shift)


def _can_anchor_bottom(origins, inward, depth, plane, k, distortion, scale, info):
    """触底还须验证箱面延伸至可见下沿，避免把遮挡或丢深度当成出画。"""
    if inward[1] >= -.5:
        return False
    start = np.maximum(0, (depth.shape[0] - 1 - origins[:, 1]) / inward[1])
    offsets = start[:, None] + np.array([3., 6., 9.]) * scale
    uv = origins[:, None, :] + offsets[..., None] * inward
    z = _sample(depth, uv)
    normal, offset = plane
    residual = (_rays(uv, k, distortion) @ normal).reshape(z.shape) * z - offset
    supported = (np.abs(residual) <= _PLANE_TOL_MM).sum(axis=1) >= 2
    count = int(supported.sum())
    coverage = float(np.ptp(_PROFILES[supported])) if count else 0.
    info.update(anchor_support=count, anchor_coverage=round(coverage, 3))
    return count >= 8 and coverage >= .35


def _can_keep_lower_corners(fits, scale, info):
    """保留下角前，左右边须延伸到下部。左边采样方向由下向上。"""
    _, left, top, right = fits
    # 同样的覆盖率可能全部集中在上半边，拒绝时记录实际覆盖区间便于回放。
    # 右下常被手臂遮住。只有对侧覆盖到下部，且右边自身有足够连续跨度和精度，
    # 才接受约 60% 高度处的截断。覆盖终点按采样单元的外缘计。
    if (left.start > .30 or right.end + _HALF_STEP < .60
            or (right.end < .70 and (left.start > .20 or right.end - right.start < .44))
            or left.end < .65 or right.start > .35
            or top.start > .35 or top.end < .65):
        info['partial_guard'] = 'short_span'
        info['profile_ranges'] = [[round(fit.start, 3), round(fit.end, 3)] for fit in fits]
        return False
    if right.end < .70:
        info['partial_right_occluded'] = True
        if right.count < 15 or right.residual_px > 1.5 * scale:
            info['partial_guard'] = 'weak_right'
            return False
    return True


def _lower_consistent(lines, q, scale, info, *, recovered=False):
    # 下角到实测侧边的垂距，限制只靠上半边推测下半边造成的方向偏差。
    distances = [abs(line[:2] @ point + line[2])
                 for line, point in ((lines[3], q[0]), (lines[1], q[1]))]
    info['lower_gap_px'] = np.round(distances, 2).tolist()
    if recovered:
        # 已知物理宽度时，遮挡侧的 OBB 下角可能内缩，但不能两侧一起偏离。
        return (min(distances) <= 12 * scale and
                max(distances) <= min(24 * scale, .08 * np.linalg.norm(q[0] - q[1])))
    return max(distances) <= min(12. * scale, .08 * np.linalg.norm(q[1] - q[2]))


def _check_rectangle(quad, k, distortion, plane, expected_size_mm, info):
    """在三维顶面上检查矩形约束，允许图像中对边不平行。"""
    normal, offset = plane
    rays = _rays(quad, k, distortion)
    cosines = rays @ normal
    if not np.isfinite(cosines).all() or np.any(cosines <= .1):
        return False
    xyz = rays * (offset / cosines)[:, None]
    edges = np.roll(xyz, -1, axis=0) - xyz
    lengths = np.linalg.norm(edges, axis=1)
    if lengths.min() < 1.0:
        return False
    directions = edges / lengths[:, None]
    dot = np.sum(directions * np.roll(directions, -1, axis=0), axis=1)
    size = (lengths[:2] + lengths[2:]) / 2
    info['size_mm'] = size.round(1).tolist()
    if np.max(np.abs(dot)) > .20 or np.any(abs(lengths[:2] - lengths[2:]) > .15 * size):
        return False
    if expected_size_mm is not None:
        expected = np.asarray(expected_size_mm, dtype=float)
        if expected.shape != (2,) or not np.isfinite(expected).all() or np.any(expected <= 0):
            return False
        if np.any(abs(np.sort(size) / np.sort(expected) - 1) > .15):
            return False
    return True


def refine_top_by_depth(
    depth_mm: Optional[np.ndarray], corners_uv: np.ndarray, K: Optional[np.ndarray], *,
    distortion: Optional[Sequence[float]] = None, z_near: float = 500., z_far: float = 1500.,
    expected_size_mm: Optional[Sequence[float]] = None, allow_partial: bool = True,
    bgr: Optional[np.ndarray] = None,
) -> Tuple[Optional[np.ndarray], dict]:
    """从当前手持 OBB 恢复透视四角。可选同帧配准 BGR 仅在码垛档辅助定位。"""
    info = {}
    mode = None

    def reject(reason):
        if mode is not None:
            info['attempted_mode'] = mode
        return None, dict(info, mode='fallback', reason=reason)

    if depth_mm is None or depth_mm.ndim != 2 or not depth_mm.size:
        return reject('no_depth')
    k = np.asarray(K, dtype=float)
    if k.size != 9 or not np.isfinite(k).all():
        return reject('no_intrinsics')
    k = k.reshape(3, 3)
    if k[0, 0] <= 0 or k[1, 1] <= 0:
        return reject('no_intrinsics')
    d = None if distortion is None else np.asarray(distortion, dtype=float).ravel()
    if d is not None and (d.size not in (0, 4, 5, 8, 12, 14) or not np.isfinite(d).all()):
        return reject('bad_distortion')
    q = np.asarray(corners_uv, dtype=float)
    if q.shape != (4, 2) or not np.isfinite(q).all():
        return reject('bad_obb')
    edges = np.roll(q, -1, axis=0) - q
    lengths = np.linalg.norm(edges, axis=1)
    height, width = depth_mm.shape
    if (not allow_partial or not isinstance(bgr, np.ndarray)
            or bgr.shape != (height, width, 3) or bgr.dtype != np.uint8):
        bgr = None
    scale = max(.75, min(width / 640., height / 480.))
    if (lengths.min() < 48 * scale or lengths.max() > 2 * max(width, height)
            or q[0, 0] <= q[1, 0] or q[1, 1] <= q[2, 1]
            or not cv2.isContourConvex(q.astype(np.float32))):
        return reject('bad_obb')
    plane = _fit_plane(depth_mm, q, k, d, z_near, z_far, info)
    if plane is None:
        return reject('no_plane')

    # 顺序固定为下、左、上、右。法向指向框内，搜索带同时覆盖扩框和欠框。
    fits = []
    for i, edge in enumerate(edges):
        inward = np.array([-edge[1], edge[0]]) / lengths[i]
        span = lengths[(i + 1) % 4]
        offsets = np.arange(-min(32 * scale, .12 * span), min(64 * scale, .23 * span) + 4)
        origins = q[i] + _PROFILES[:, None] * edge
        uv = origins[:, None, :] + offsets[:, None] * inward
        fits.append(_edge_line(uv, depth_mm, plane, k, d, scale, allow_partial,
                               bgr if i != 0 else None))
        if i == 0:
            bottom_origins, bottom_inward = origins, inward

    # 不能在下沿失败时提前返回。诊断数组按下、左、上、右排列，未拟合的残差为 null。
    lines = [fit.line for fit in fits]
    info.update(support=[fit.count for fit in fits],
                coverage=[round(fit.end - fit.start, 3) for fit in fits],
                residual_px=[fit.residual_px for fit in fits],
                gap_px=[fit.gap_px for fit in fits],
                rgb_support=[fit.rgb_support for fit in fits],
                rgb_shift_px=[fit.rgb_shift_px for fit in fits], rgb_applied=False,
                missing_edges=[name for name, line in zip(_EDGES, lines) if line is None])
    missing = next((i for i in (1, 2, 3) if lines[i] is None), None)
    if missing is not None:
        failure = _EDGES[missing] + '_unsupported'
    elif lines[0] is not None:
        mode = 'full'
    else:
        lower_y = max(q[:2, 1])
        if lower_y > height + .25 * lengths[1]:
            info['partial_guard'] = 'outside_view'
            return reject('bottom_unsupported')
        touches = lower_y >= height - 7 * scale
        if touches and _can_anchor_bottom(bottom_origins, bottom_inward, depth_mm,
                                          plane, k, d, scale, info):
            # 箱面确实延伸到画外，仅沿基准下边与实测侧边求交，不用画幅边界替代下沿。
            mode = 'anchored'
            info['bottom_anchored'] = True
            lines[0] = np.r_[bottom_inward, -bottom_inward @ q[0]]
        elif allow_partial and _can_keep_lower_corners(fits, scale, info):
            if not _lower_consistent(lines, q, scale, info):
                info['partial_guard'] = 'side_mismatch'
                failure = 'bottom_unsupported'
            else:
                mode = 'partial'
        else:
            failure = 'bottom_unsupported'

    def solve(boundaries, details, *, keep_lower):
        # 部分精修只求两个上角，保留下沿修正后的下角和底边角度。
        first = 2 if keep_lower else 0
        intersections = np.cross([boundaries[i - 1] for i in range(first, 4)], boundaries[first:])
        if np.min(np.abs(intersections[:, 2])) < .6:
            return None, 'parallel_edges'
        result = q.copy()
        result[first:] = intersections[:, :2] / intersections[:, 2:]
        shift = np.linalg.norm(result - q, axis=1)
        details['shift_px'] = round(float(shift.max()), 2)
        if (shift.max() > min(64 * scale, .23 * max(lengths))
                or not cv2.isContourConvex(result.astype(np.float32))
                or np.linalg.norm(result.mean(axis=0) - q.mean(axis=0)) > .10 * min(lengths)):
            return None, 'large_correction'
        if not _check_rectangle(result, k, d, plane, expected_size_mm, details):
            return None, 'geometry'
        return result, 'ok'

    # 下角保持不变时，优先使用实测侧边和已知箱型。候选失败不覆盖原深度解。
    if mode in (None, 'partial') and allow_partial and bgr is not None and expected_size_mm is not None:
        details = {}
        recovered = _recover_upper(fits, q, depth_mm, plane, k, d, bgr, scale, expected_size_mm, details)
        if recovered is None:
            info['recovery_reject'] = 'insufficient_evidence'
        elif not _lower_consistent(recovered, q, scale, details, recovered=True):
            info['recovery_reject'] = 'side_mismatch'
        else:
            candidate, reason = solve(recovered, details, keep_lower=True)
            if candidate is not None:
                if 'partial_guard' in info:
                    info['depth_guard'] = info.pop('partial_guard')
                info.update(details, mode='recovered', reason='ok')
                return candidate, info
            info['recovery_reject'] = reason
    if mode is None:
        return reject(failure)

    # 深度必须独立成立。RGB 微调仍须过同一套几何检查，未通过就用本帧深度解。
    quad, reason = solve(lines, info, keep_lower=mode == 'partial')
    if quad is None:
        return reject(reason)
    if any(info['rgb_shift_px']):
        adjusted = [line if shift is None else line - [0., 0., shift]
                    for line, shift in zip(lines, info['rgb_shift_px'])]
        details = {}
        if mode == 'partial' and not _lower_consistent(adjusted, q, scale, details):
            info['rgb_reject'] = 'side_mismatch'
        else:
            candidate, reason = solve(adjusted, details, keep_lower=mode == 'partial')
            if candidate is None:
                info['rgb_reject'] = reason
            else:
                quad = candidate
                info.update(details, rgb_applied=True)
    return quad, dict(info, mode=mode, reason='ok')

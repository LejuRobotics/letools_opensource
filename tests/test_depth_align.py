# -*- coding: utf-8 -*-
"""Unit tests for software Depth-to-Color (D2C) alignment in vision_collect / vision_inference."""

from __future__ import annotations

import numpy as np

try:
    import pytest
except ImportError:
    pytest = None  # type: ignore[assignment]

try:
    from module_internal.vision_collect.depth_align import (
        SoftwareD2CAligner,
        align_depth_to_color,
    )

    _HAS_INTERNAL_VISION = True
except ModuleNotFoundError:  # stripped in opensource artifact (*_internal/ excluded)
    _HAS_INTERNAL_VISION = False

if pytest is not None:
    pytestmark = pytest.mark.skipif(
        not _HAS_INTERNAL_VISION,
        reason="module_internal/vision_collect stripped in opensource artifact",
    )


# Real Gemini 335L /cam_h intrinsics and extrinsics (depth_optical -> color_optical)
DEPTH_K = np.array(
    [[416.847, 0.0, 424.132], [0.0, 416.847, 237.419], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)
COLOR_K = np.array(
    [[454.996, 0.0, 427.717], [0.0, 454.763, 244.415], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)
T_COLOR_DEPTH = np.array(
    [
        [1.0, 0.0, 0.0, -0.0238],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def test_align_depth_to_color_reprojects_exact_3d_point_and_zbuffer():
    """Verify baseline shift, intrinsic scaling, and nearest-depth Z-buffering."""
    h, w = 480, 848
    depth_mm = np.zeros((h, w), dtype=np.uint16)

    # A 3D point in depth optical frame at (X_d=-0.15, Y_d=-0.05, Z_d=0.90 m)
    pt_d = np.array([-0.15, -0.05, 0.90], dtype=np.float64)
    u_d = int(round(DEPTH_K[0, 0] * pt_d[0] / pt_d[2] + DEPTH_K[0, 2]))
    v_d = int(round(DEPTH_K[1, 1] * pt_d[1] / pt_d[2] + DEPTH_K[1, 2]))
    depth_mm[v_d, u_d] = 900  # 0.900 m

    # Expected pixel in color optical frame after T_color_depth
    pt_c = T_COLOR_DEPTH[:3, :3] @ pt_d + T_COLOR_DEPTH[:3, 3]
    u_c_exp = int(round(COLOR_K[0, 0] * pt_c[0] / pt_c[2] + COLOR_K[0, 2]))
    v_c_exp = int(round(COLOR_K[1, 1] * pt_c[1] / pt_c[2] + COLOR_K[1, 2]))

    # Note raw unaligned pixel is >10 px away from true color projection
    assert abs(u_c_exp - u_d) >= 10

    aligned = align_depth_to_color(
        depth_mm,
        depth_k=DEPTH_K,
        color_k=COLOR_K,
        t_color_depth=T_COLOR_DEPTH,
        color_hw=(h, w),
        fill_holes_2x2=False,
    )
    assert aligned.dtype == np.uint16
    assert aligned.shape == (h, w)
    assert aligned[v_c_exp, u_c_exp] == 900
    assert aligned[v_d, u_d] == 0

    # Test Z-buffering: place a closer point along the same color ray
    # Same color ray (u_c_exp, v_c_exp) at Z=0.50 m -> project back to depth frame
    pt_c_near = np.array(
        [
            (u_c_exp - COLOR_K[0, 2]) * 0.50 / COLOR_K[0, 0],
            (v_c_exp - COLOR_K[1, 2]) * 0.50 / COLOR_K[1, 1],
            0.50,
        ],
        dtype=np.float64,
    )
    pt_d_near = np.linalg.inv(T_COLOR_DEPTH)[:3, :3] @ pt_c_near + np.linalg.inv(T_COLOR_DEPTH)[:3, 3]
    u_d2 = int(round(DEPTH_K[0, 0] * pt_d_near[0] / pt_d_near[2] + DEPTH_K[0, 2]))
    v_d2 = int(round(DEPTH_K[1, 1] * pt_d_near[1] / pt_d_near[2] + DEPTH_K[1, 2]))
    depth_mm[v_d2, u_d2] = 500

    aligned2 = align_depth_to_color(
        depth_mm,
        depth_k=DEPTH_K,
        color_k=COLOR_K,
        t_color_depth=T_COLOR_DEPTH,
        color_hw=(h, w),
        fill_holes_2x2=False,
    )
    # Closer foreground 500 mm must win over background 1000 mm
    assert aligned2[v_c_exp, u_c_exp] == 500


def test_align_depth_to_color_float32_and_distortion():
    """Float32 meters input and non-zero color distortion produce valid aligned depth."""
    h, w = 240, 320
    depth_m = np.full((h, w), 1.25, dtype=np.float32)
    k_d = np.array([[200.0, 0.0, 160.0], [0.0, 200.0, 120.0], [0.0, 0.0, 1.0]])
    k_c = np.array([[220.0, 0.0, 160.0], [0.0, 220.0, 120.0], [0.0, 0.0, 1.0]])
    dist_c = [-0.08, 0.05, 0.0, 0.0, 0.0]

    aligned = align_depth_to_color(
        depth_m,
        depth_k=k_d,
        color_k=k_c,
        t_color_depth=T_COLOR_DEPTH,
        color_hw=(h, w),
        color_dist=dist_c,
        fill_holes_2x2=True,
    )
    assert aligned.dtype == np.float32
    assert aligned.shape == (h, w)
    # Center patch should be densely filled at 1.25 m
    center = aligned[90:150, 130:190]
    valid_ratio = float(np.mean(center > 0.0))
    assert valid_ratio > 0.95
    assert np.allclose(center[center > 0.0], 1.25, atol=1e-4)


def test_software_d2c_aligner_caches_tf_and_skips_matching_frames():
    """SoftwareD2CAligner skips matching frames and caches TF lookups across frames."""
    calls = []

    def fake_tf(target, source, stamp):
        calls.append((target, source))
        return T_COLOR_DEPTH, 123.0

    aligner = SoftwareD2CAligner(tf_lookup_fn=fake_tf)
    depth = np.full((120, 160), 1000, dtype=np.uint16)

    # Matching frame -> zero-overhead pass-through, no TF lookup
    out_same, did_align = aligner.maybe_align(
        depth,
        depth_frame_id="cam_h_color_optical_frame",
        color_frame_id="cam_h_color_optical_frame",
        depth_k=DEPTH_K,
        color_k=COLOR_K,
        color_hw=(120, 160),
    )
    assert not did_align
    assert out_same is depth
    assert len(calls) == 0

    # Different frames -> aligns and caches TF lookup (only 1 lookup for 2 calls)
    for _ in range(2):
        out_diff, did_align = aligner.maybe_align(
            depth,
            depth_frame_id="cam_h_depth_optical_frame",
            color_frame_id="cam_h_color_optical_frame",
            depth_k=DEPTH_K,
            color_k=COLOR_K,
            color_hw=(120, 160),
        )
        assert did_align
        assert out_diff.shape == (120, 160)
    assert len(calls) == 1

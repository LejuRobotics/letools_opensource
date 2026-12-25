# -*- coding: utf-8 -*-
"""Unit tests for CAD-aware dual-arm 6D grasp planning (VisionPose6dToGrasp)."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

try:
    import pytest
except ImportError:
    pytest = None  # type: ignore[assignment]

try:
    from orchestration.nodes.vision_grasp_internal.set_arm_ruckig_limits import (
        build_arm_ruckig_plan,
    )
    from orchestration.nodes.vision_grasp_internal.vision_pose6d_to_grasp import (
        DEFAULT_WORKSPACE_BOUNDS,
        compute_box_geometry_in_base,
        evaluate_frozen_arm_reach,
        make_matrix44,
        plan_dual_side_clamp,
        plan_dual_top_pick,
        quat_xyzw_to_rotmat,
        resolve_cad_box_bounds_m,
        ypr_rad_to_rotmat,
    )

    _HAS_INTERNAL_GRASP = True
except ModuleNotFoundError:  # stripped in opensource artifact (*_internal/ excluded)
    _HAS_INTERNAL_GRASP = False

if pytest is not None:
    pytestmark = pytest.mark.skipif(
        not _HAS_INTERNAL_GRASP,
        reason="orchestration/nodes/vision_grasp_internal stripped in opensource artifact",
    )

REPO_ROOT = Path(__file__).resolve().parents[1]


CARTON04_SIZE_M = [0.2389553985595703, 0.541593994140625, 0.37034893798828125]
CARTON04_MIN_M = [-0.11947769165039062, -0.269203125, -0.18517446899414062]


def test_compute_box_geometry_real_agx_gimbal_lock_pose():
    """Real AGX carton_04 pose has CAD +X vertical (pitch ~ +90deg); yaw must stay gimbal-lock-free."""
    quat = [-0.057276, 0.704921, 0.053689, 0.704928]
    t = [0.9182, 0.2733, 0.9502]
    mat = make_matrix44(quat_xyzw_to_rotmat(quat), t)

    geom = compute_box_geometry_in_base(mat, CARTON04_SIZE_M, CARTON04_MIN_M)

    # Height must be ~239 mm (CAD X), horizontal width ~542 mm (CAD Y), depth ~370 mm (CAD Z)
    assert math.isclose(geom["height_z_m"], 0.239, abs_tol=0.015)
    assert math.isclose(geom["width_y_m"], 0.5416, abs_tol=0.005)
    assert math.isclose(geom["depth_x_m"], 0.3703, abs_tol=0.005)
    assert geom["placement"] == "horizontal"
    # Top surface is ~12 cm above 3D geometric center
    assert math.isclose(geom["z_top_m"], t[2] + 0.5 * 0.239, abs_tol=0.01)
    # Horizontal yaw is small (~9 deg), not corrupted by pitch ~90 deg gimbal lock
    assert abs(geom["yaw_box_deg"]) < 20.0


def test_compute_box_geometry_horizontal_vs_vertical_and_yaw():
    """Rotating carton 90 deg swaps width_y/depth_x and flips horizontal -> vertical."""
    # CAD +X up -> pitch=+90deg: R_0 maps CAD X->-Z, Y->+Y, Z->+X
    r_horiz = ypr_rad_to_rotmat(0.0, math.pi / 2.0, 0.0)
    geom_h = compute_box_geometry_in_base(make_matrix44(r_horiz, [0.9, 0.0, 0.95]), CARTON04_SIZE_M)
    assert geom_h["placement"] == "horizontal"
    assert math.isclose(geom_h["width_y_m"], 0.5416, abs_tol=1e-3)
    assert math.isclose(geom_h["depth_x_m"], 0.3703, abs_tol=1e-3)
    assert math.isclose(geom_h["yaw_box_deg"], 0.0, abs_tol=1e-3)

    # Rotate +90 deg about base Z -> vertical (narrow 370 mm across Y, long 542 mm along X)
    r_vert = ypr_rad_to_rotmat(math.pi / 2.0, 0.0, 0.0) @ r_horiz
    geom_v = compute_box_geometry_in_base(make_matrix44(r_vert, [0.9, 0.0, 0.95]), CARTON04_SIZE_M)
    assert geom_v["placement"] == "vertical"
    assert math.isclose(geom_v["width_y_m"], 0.3703, abs_tol=1e-3)
    assert math.isclose(geom_v["depth_x_m"], 0.5416, abs_tol=1e-3)
    assert math.isclose(geom_v["yaw_box_deg"], 0.0, abs_tol=1e-3)

    # Rotate +20 deg about base Z -> yaw_box_deg == +20 deg
    r_rot20 = ypr_rad_to_rotmat(math.radians(20.0), 0.0, 0.0) @ r_horiz
    geom_20 = compute_box_geometry_in_base(make_matrix44(r_rot20, [0.9, 0.0, 0.95]), CARTON04_SIZE_M)
    assert math.isclose(geom_20["yaw_box_deg"], 20.0, abs_tol=1e-3)


def test_plan_dual_top_pick_adapts_span_height_and_torso():
    """Dual top-pick produces symmetric top-down stages with CAD span & torso sync."""
    r_horiz = ypr_rad_to_rotmat(0.0, math.pi / 2.0, 0.0)
    geom_h = compute_box_geometry_in_base(make_matrix44(r_horiz, [0.92, 0.10, 0.95]), CARTON04_SIZE_M)
    out_keys = {"pre": "p", "approach": "a", "reach": "r", "lift": "l"}

    stage_cmds, summary, meta = plan_dual_top_pick(
        box_geom=geom_h,
        tcp_offset=[0.0, 0.0, 0.0],
        selected_arm="both",
        align_yaw=True,
        enable_torso_follow=True,
        static_torso_pose=[0.25, 1.15, 0.0, 0.0],
        ee_contact_z_offset_m=0.20,
        forward_x_offset_m=0.0,
        dual_span_ratio=0.35,
        dual_min_half_span_m=0.07,
        dual_max_half_span_m=0.14,
        bounds=DEFAULT_WORKSPACE_BOUNDS,
        out_keys=out_keys,
    )

    # Horizontal 541.6 mm -> half_span = 0.5 * 0.5416 * 0.35 = 0.0948 m (total ~19 cm)
    assert math.isclose(meta["dual_half_span_m"], 0.0948, abs_tol=1e-3)
    # Every stage contains planner 2 (torso) + 6 (left) + 7 (right)
    for key in out_keys.values():
        planners = [c["planner_index"] for c in stage_cmds[key]]
        assert planners == [2, 6, 7]

    # Z monotonically descends pre -> approach -> reach, then rises on lift
    z_pre = summary["pre"]["left"][2]
    z_app = summary["approach"]["left"][2]
    z_reach = summary["reach"]["left"][2]
    z_lift = summary["lift"]["left"][2]
    assert z_pre > z_app > z_reach
    assert z_lift > z_reach
    # Reach Z is exactly box_top (0.95 + 0.239/2 = 1.0695) + 0.20 = 1.2695 m
    assert math.isclose(z_reach, 1.2695, abs_tol=1e-3)
    # Left & right roll are symmetric (0.0) and pitch pitches down steeper in pre (-120) -> reach (-95)
    assert summary["reach"]["left"][5] == 0.0
    assert summary["reach"]["right"][5] == 0.0
    assert summary["pre"]["left"][4] == -120.0
    assert summary["reach"]["left"][4] == -95.0
    # Torso advances +0.10m & pitches +10deg on reach, then straightens pitch=0 on lift
    assert math.isclose(summary["reach"]["torso"][0] - summary["pre"]["torso"][0], 0.10, abs_tol=1e-3)
    assert math.isclose(summary["reach"]["torso"][3] - summary["pre"]["torso"][3], 10.0, abs_tol=1e-2)
    assert summary["lift"]["torso"][3] == 0.0

    # Vertical orientation narrows span automatically to 0.070 m (14 cm, safe inside 37 cm narrow top)
    r_vert = ypr_rad_to_rotmat(math.pi / 2.0, 0.0, 0.0) @ r_horiz
    geom_v = compute_box_geometry_in_base(make_matrix44(r_vert, [0.92, 0.10, 0.95]), CARTON04_SIZE_M)
    _, _, meta_v = plan_dual_top_pick(
        box_geom=geom_v,
        tcp_offset=[0.0, 0.0, 0.0],
        selected_arm="both",
        align_yaw=True,
        enable_torso_follow=True,
        static_torso_pose=[0.25, 1.15, 0.0, 0.0],
        ee_contact_z_offset_m=0.20,
        forward_x_offset_m=0.0,
        dual_span_ratio=0.35,
        dual_min_half_span_m=0.07,
        dual_max_half_span_m=0.14,
        bounds=DEFAULT_WORKSPACE_BOUNDS,
        out_keys=out_keys,
    )
    assert math.isclose(meta_v["dual_half_span_m"], 0.07, abs_tol=1e-4)


def test_plan_dual_side_clamp_uses_cad_width():
    """dual_side_clamp spans the full CAD box width with outside approach and 1cm inward clamp."""
    r_horiz = ypr_rad_to_rotmat(0.0, math.pi / 2.0, 0.0)
    geom = compute_box_geometry_in_base(make_matrix44(r_horiz, [0.85, 0.0, 0.90]), CARTON04_SIZE_M)
    out_keys = {"pre": "p", "approach": "a", "reach": "r", "lift": "l"}

    _, summary, meta = plan_dual_side_clamp(
        box_geom=geom,
        tcp_offset=[0.0, 0.0, 0.0],
        selected_arm="both",
        align_yaw=True,
        enable_torso_follow=True,
        static_torso_pose=[0.25, 1.15, 0.0, 0.0],
        left_euler=[0.0, -90.0, 0.0],
        right_euler=[0.0, -90.0, 0.0],
        bounds=DEFAULT_WORKSPACE_BOUNDS,
        out_keys=out_keys,
        squeeze_m=0.01,
    )
    half_w = 0.5 * CARTON04_SIZE_M[1]
    assert math.isclose(summary["pre"]["left"][1], half_w + 0.08, abs_tol=1e-3)
    assert math.isclose(summary["reach"]["left"][1], half_w - 0.01, abs_tol=1e-3)
    assert math.isclose(summary["reach"]["right"][1], -(half_w - 0.01), abs_tol=1e-3)
    assert math.isclose(meta["dual_half_span_m"], half_w - 0.01, abs_tol=1e-3)


def test_resolve_cad_bounds_from_models_info(tmp_path: Path):
    """models_info.json mm entries are loaded accurately in meters."""
    info = {
        "4": {
            "diameter": 659.15,
            "min_x": -119.5,
            "min_y": -270.8,
            "min_z": -185.2,
            "size_x": 239.0,
            "size_y": 541.6,
            "size_z": 370.4,
        }
    }
    p = tmp_path / "models_info.json"
    p.write_text(json.dumps(info), encoding="utf-8")
    res = resolve_cad_box_bounds_m(obj_id=4, cad_models_info_path=str(p))
    assert res["source"].startswith("models_info:")
    assert [round(v, 4) for v in res["size_xyz_m"]] == [0.239, 0.5416, 0.3704]


def test_dry_run_demo_end_to_end():
    """run_vision_grasp_demo.py --dry-run succeeds and prints CAD + frozen-torso + joint-wp plan."""
    script = REPO_ROOT / "apps" / "test_vision_pose6d_grasp_internal" / "run_vision_grasp_demo.py"
    proc = subprocess.run(
        [sys.executable, str(script), "--dry-run"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"stderr={proc.stderr}\nstdout={proc.stdout}"
    assert "dual_top_pick" in proc.stdout
    assert "选定手臂     : both" in proc.stdout
    assert "CAD 箱体尺寸" in proc.stdout
    assert "冻结不动" in proc.stdout
    assert "到达抓取位(reach)即保持停止" in proc.stdout
    assert "关节过渡 wp1" in proc.stdout


def test_freeze_torso_omits_planner2_and_checks_reach():
    """freeze_torso=True removes torso planner 2 and flags out-of-reach targets cleanly."""
    r_horiz = ypr_rad_to_rotmat(0.0, math.pi / 2.0, 0.0)
    out_keys = {"pre": "p", "approach": "a", "reach": "r", "lift": "l"}

    # Close reachable box (x=0.68 m)
    geom_near = compute_box_geometry_in_base(make_matrix44(r_horiz, [0.68, 0.0, 0.95]), CARTON04_SIZE_M)
    cmds_near, summary_near, meta_near = plan_dual_top_pick(
        box_geom=geom_near,
        tcp_offset=[0.0, 0.0, 0.0],
        selected_arm="both",
        align_yaw=True,
        enable_torso_follow=False,
        static_torso_pose=[0.25, 1.15, 0.0, 0.0],
        ee_contact_z_offset_m=0.20,
        forward_x_offset_m=0.0,
        dual_span_ratio=0.35,
        dual_min_half_span_m=0.07,
        dual_max_half_span_m=0.14,
        bounds=DEFAULT_WORKSPACE_BOUNDS,
        out_keys=out_keys,
        freeze_torso=True,
    )
    assert meta_near["torso_cmd"] is None
    for key in out_keys.values():
        assert [c["planner_index"] for c in cmds_near[key]] == [6, 7]
    reach_near = evaluate_frozen_arm_reach(summary_near, selected_arm="both", freeze_torso=True)
    assert reach_near["within_reach"] is True
    assert not reach_near["cross_centerline"]
    assert reach_near["warnings"] == []

    # Far off-center box (x=0.95 m, y=+0.25 m) triggers both reach & centerline warnings
    geom_far = compute_box_geometry_in_base(make_matrix44(r_horiz, [0.95, 0.25, 0.95]), CARTON04_SIZE_M)
    _, summary_far, _ = plan_dual_top_pick(
        box_geom=geom_far,
        tcp_offset=[0.0, 0.0, 0.0],
        selected_arm="both",
        align_yaw=True,
        enable_torso_follow=False,
        static_torso_pose=[0.25, 1.15, 0.0, 0.0],
        ee_contact_z_offset_m=0.20,
        forward_x_offset_m=0.0,
        dual_span_ratio=0.35,
        dual_min_half_span_m=0.07,
        dual_max_half_span_m=0.14,
        bounds=DEFAULT_WORKSPACE_BOUNDS,
        out_keys=out_keys,
        freeze_torso=True,
    )
    reach_far = evaluate_frozen_arm_reach(summary_far, selected_arm="both", freeze_torso=True)
    assert reach_far["within_reach"] is False
    assert reach_far["cross_centerline"] is True
    assert len(reach_far["warnings"]) >= 2


def test_set_arm_ruckig_limits_plan_and_dry_run():
    """Ruckig plan uses 0-7 indices (4/5 EE, 6/7 joints) and scales by speed_scale."""
    reqs = build_arm_ruckig_plan(selected_arm="both", speed_scale=0.5)
    assert [r["planner_index"] for r in reqs] == [4, 6, 5, 7]
    assert reqs[0]["velocity_max"] == [0.1, 0.1, 0.1, 0.25, 0.25, 0.25]
    assert reqs[0]["velocity_min"] == [-0.1, -0.1, -0.1, -0.25, -0.25, -0.25]
    assert reqs[1]["velocity_max"] == [0.225] * 7
    assert len(build_arm_ruckig_plan(selected_arm="left", speed_scale=1.0)) == 2
    assert [r["planner_index"] for r in build_arm_ruckig_plan(selected_arm="right", speed_scale=1.0)] == [5, 7]


def test_execute_grasp_subtree_dry_run_full_path():
    """Dry-run tick of execute_grasp.json covers Ruckig limits, 3 joint wps, TimedArmPose, and mode-0 hold."""
    import os
    import tempfile
    from py_trees.blackboard import Blackboard, Client
    from py_trees.common import Status
    from apps.test_upper_init.run_behavior_tree_json import _load_board_into_blackboard
    from apps.test_vision_pose6d_grasp_internal.run_vision_grasp_demo import (
        SCENARIO_DIR,
        build_board_overrides,
        parse_args,
        patch_board_json,
    )
    from orchestration.engine.behavior_tree_controller import BehaviorTreeController
    from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory

    old_dry = os.environ.get("STUDIO_DRY_RUN")
    os.environ["STUDIO_DRY_RUN"] = "1"
    try:
        for arm_cli, expected_planners in (("dual", "[4, 6, 5, 7]"), ("left", "[4, 6]")):
            Blackboard.storage.clear()
            args = parse_args(["--execute", "--yes", "--arm", arm_cli, "--speed-scale", "0.5", "--mode", "raw"])
            with tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                summary_file = tmp / "summary.json"
                patched_board = tmp / "board.json"
                overrides = build_board_overrides(args, summary_json_path=str(summary_file))
                overrides["execute_arm_motion"] = True
                assert overrides["freeze_torso"] is True
                assert overrides["enable_arm_joint_waypoints"] is True
                assert overrides["enable_lift_after_reach"] is False
                assert overrides["hold_arm_after_reach"] is True
                assert math.isclose(overrides["pre_duration_sec"], 10.0, abs_tol=1e-4)
                assert math.isclose(overrides["wp1_duration_sec"], 7.0, abs_tol=1e-4)

                patch_board_json(SCENARIO_DIR / "board.json", overrides, patched_board)
                bb = Client(name="test_bb", namespace="/")
                _load_board_into_blackboard(bb, str(patched_board))
                factory = BehaviorTreeFactory(
                    bb,
                    enable_parallel_loading=False,
                    subtree_json_path=str(SCENARIO_DIR / "py_tree_child.json"),
                )
                factory.reload_subtree_config()
                controller = BehaviorTreeController(factory)
                tree = controller.load_tree_only(str(SCENARIO_DIR / "py_tree.json"), bb)
                tree.tick()
                root = tree.root
                assert root.status == Status.SUCCESS

                nodes_by_label = {getattr(n, "label", n.name): n for n in root.iterate()}
                assert nodes_by_label["cap_arm_ruckig_speed"].status == Status.SUCCESS
                assert f"planners={expected_planners}" in nodes_by_label["cap_arm_ruckig_speed"].feedback_message
                for wp_label in (
                    "arm_joint_transition_wp1",
                    "arm_joint_transition_wp2",
                    "arm_joint_transition_wp3",
                ):
                    assert nodes_by_label[wp_label].status == Status.SUCCESS
                    assert "dry-run timed_arm_joint" in nodes_by_label[wp_label].feedback_message
                for pose_label in (
                    "move_to_grasp_pre_arm_only",
                    "move_to_grasp_approach_arm_only",
                    "move_to_grasp_reach_arm_only",
                ):
                    assert nodes_by_label[pose_label].status == Status.SUCCESS
                    assert "dry-run timed_arm_pose" in nodes_by_label[pose_label].feedback_message
                # Fullbody TimedMultiCommand and lift must be skipped without ticking children
                assert nodes_by_label["move_to_grasp_pre"].status == Status.INVALID
                assert nodes_by_label["move_to_grasp_lift_arm_only"].status == Status.INVALID
                assert nodes_by_label["move_to_grasp_lift"].status == Status.INVALID
                # Mode-0 hold ran cleanly at the end
                assert nodes_by_label["hold_arm_mode_0"].status == Status.SUCCESS
                assert "dry-run set_arm_control_mode" in nodes_by_label["hold_arm_mode_0"].feedback_message
    finally:
        if old_dry is None:
            os.environ.pop("STUDIO_DRY_RUN", None)
        else:
            os.environ["STUDIO_DRY_RUN"] = old_dry

# -*- coding: utf-8 -*-
"""Offline unit tests for LeTools robot-side 6D vision workflows (vision_collect + vision_inference)."""

from __future__ import annotations

import json
import tarfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import py_trees
import pytest
from py_trees.common import Status

try:
    import cv2  # type: ignore[import]
except ImportError:
    cv2 = None  # type: ignore[assignment]

try:
    import torch  # type: ignore[import]
except ImportError:
    torch = None  # type: ignore[assignment]

from core.domain.pose import Pose6D
from orchestration.engine.behavior_tree_factory import BehaviorTreeFactory, ParamsWrapper

try:
    from module_internal.vision_collect.camera_config_utils import (
        load_letools_camera_config,
        load_vision_toolchain_config,
        resolve_rgbd_topics,
    )
    from module_internal.vision_inference.bundle import (
        canonicalize_pose_symmetry,
        load_model_bundle,
    )
    from orchestration.nodes.vision_grasp_internal import VisionPose6dDetect
    from skills.vision_internal.detect_pose6d import (
        DetectPose6dParams,
        DetectPose6dSkill,
    )

    _HAS_INTERNAL_VISION = True
except ModuleNotFoundError:  # stripped in opensource artifact (*_internal/ excluded)
    _HAS_INTERNAL_VISION = False

REPO_ROOT = Path(__file__).resolve().parents[1]


def _write_box_ply_mm(path: Path, size_xyz_mm: Tuple[float, float, float]) -> None:
    """Create a simple ASCII PLY point cloud with surface points + normals in mm."""
    sx, sy, sz = [float(v) * 0.5 for v in size_xyz_mm]
    pts: List[Tuple[float, float, float, float, float, float]] = []
    grid = np.linspace(-1.0, 1.0, 5)
    for u in grid:
        for v in grid:
            pts.append((u * sx, v * sy, -sz, 0.0, 0.0, -1.0))
            pts.append((u * sx, v * sy, sz, 0.0, 0.0, 1.0))
            pts.append((u * sx, -sy, v * sz, 0.0, -1.0, 0.0))
            pts.append((u * sx, sy, v * sz, 0.0, 1.0, 0.0))
            pts.append((-sx, u * sy, v * sz, -1.0, 0.0, 0.0))
            pts.append((sx, u * sy, v * sz, 1.0, 0.0, 0.0))

    header = [
        "ply",
        "format ascii 1.0",
        f"element vertex {len(pts)}",
        "property float x",
        "property float y",
        "property float z",
        "property float nx",
        "property float ny",
        "property float nz",
        "end_header",
    ]
    body = [f"{x:.3f} {y:.3f} {z:.3f} {nx:.3f} {ny:.3f} {nz:.3f}" for x, y, z, nx, ny, nz in pts]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(header + body) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# Robot Workflow 1: Shared camera_config.yaml & vision_collect
# ---------------------------------------------------------------------------


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_camera_config_utils_head_and_wrist_topics(tmp_path: Path):
    tpl = REPO_ROOT / "config" / "camera_config.yaml.template"
    cfg = load_letools_camera_config(tpl)
    head = resolve_rgbd_topics(cfg, camera="head")
    assert head["color_topic"] == "/camera/color/image_raw"
    assert head["depth_topic"] == "/camera/depth/image_raw"
    assert head["expected_frame_id"] == "camera_color_optical_frame"

    wrist_l = resolve_rgbd_topics(cfg, camera="left_wrist")
    assert wrist_l["color_topic"] == "/left_wrist_camera/color/image_raw"
    assert wrist_l["depth_topic"] == "/left_wrist_camera/aligned_depth_to_color/image_raw"
    assert wrist_l["expected_frame_id"] == "left_wrist_camera_color_optical_frame"

    custom_yaml = tmp_path / "cam.yaml"
    custom_yaml.write_text(
        "camera:\n"
        "  enable_head: true\n"
        "  head_camera_namespace: /cam_h\n"
        "  head_depth_registration: true\n"
        "  head_enable_frame_sync: true\n"
        "  enable_wrist_camera: true\n"
        "  has_left_wrist: true\n"
        "  left_wrist_camera_namespace: /cam_l\n"
        "  wrist_align_depth: true\n",
        encoding="utf-8",
    )
    custom_cfg = load_letools_camera_config(custom_yaml)
    assert resolve_rgbd_topics(custom_cfg, "head")["depth_topic"] == "/cam_h/depth/image_raw"
    assert (
        resolve_rgbd_topics(custom_cfg, "left_wrist")["depth_topic"]
        == "/cam_l/aligned_depth_to_color/image_raw"
    )

    with pytest.raises(ValueError):
        resolve_rgbd_topics({"head_depth_registration": False}, camera="head", strict_alignment=True)
    with pytest.raises(ValueError):
        resolve_rgbd_topics({"wrist_align_depth": False}, camera="left_wrist", strict_alignment=True)

    tc_cfg = load_vision_toolchain_config(REPO_ROOT / "config" / "vision_toolchain.yaml.template")
    assert tc_cfg["service_namespace"] == "/letools_vision"
    assert tc_cfg["target_frame"] == "base_link"
    expected_data_root = (REPO_ROOT / "module_internal" / "vision_data").resolve()
    assert tc_cfg["data_root"] == str(expected_data_root)
    assert (expected_data_root / "raw").is_dir()
    assert (expected_data_root / "models").is_dir()
    assert (expected_data_root / "debug").is_dir()


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION or cv2 is None,
    reason="requires internal vision_collect and cv2",
)
def test_collect_rgbd_writer_and_cli_dry_run(tmp_path: Path):
    from module_internal.vision_collect.collect_rgbd import (
        RgbdSceneWriter,
        compute_laplacian_sharpness,
        depth_to_uint16_mm,
        main as collect_cli_main,
    )

    d_m = np.array([[0.0, 0.5, 1.234, np.nan]], dtype=np.float32)
    d_mm = depth_to_uint16_mm(d_m)
    assert d_mm.dtype == np.uint16
    assert d_mm.tolist() == [[0, 500, 1234, 0]]

    blur_img = np.full((64, 64, 3), 120, dtype=np.uint8)
    sharp_img = np.zeros((64, 64, 3), dtype=np.uint8)
    cv2.rectangle(sharp_img, (10, 10), (50, 50), (255, 255, 255), -1)
    assert compute_laplacian_sharpness(sharp_img) > compute_laplacian_sharpness(blur_img)

    out_dir = tmp_path / "raw_scene01"
    writer = RgbdSceneWriter(out_dir=out_dir, sharpness_min=50.0, record_tf=True)
    writer.write_camera_info(
        cam_k=[600.0, 0.0, 32.0, 0.0, 600.0, 32.0, 0.0, 0.0, 1.0],
        width=64,
        height=64,
    )
    saved_blur, _ = writer.add_frame(blur_img, np.full((64, 64), 1000, dtype=np.uint16), 1.0, 1.001)
    assert not saved_blur
    saved_sharp, _ = writer.add_frame(
        sharp_img,
        np.full((64, 64), 0.85, dtype=np.float32),
        2.0,
        2.002,
        tf_pose_t_qxyzw=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0],
    )
    assert saved_sharp
    summary = writer.finalize()
    assert summary["saved_frames"] == 1
    assert summary["dropped_blur_frames"] == 1
    assert (out_dir / "color" / "000000.png").is_file()
    assert (out_dir / "depth" / "000000.png").is_file()
    assert (out_dir / "camera.json").is_file()
    assert (out_dir / "cam_K.txt").is_file()
    assert (out_dir / "timestamps.txt").is_file()
    assert (out_dir / "robot_tf_poses.txt").is_file()
    loaded_d = cv2.imread(str(out_dir / "depth" / "000000.png"), cv2.IMREAD_UNCHANGED)
    assert loaded_d.dtype == np.uint16 and int(loaded_d[32, 32]) == 850

    rc = collect_cli_main(
        [
            "--camera-config",
            str(REPO_ROOT / "config" / "camera_config.yaml.template"),
            "--out",
            str(tmp_path / "dry_out"),
            "--dry-run",
        ]
    )
    assert rc == 0


# ---------------------------------------------------------------------------
# Robot Workflow 2: Bundle Loader, Symmetry, Core, Silent Server & ICP
# ---------------------------------------------------------------------------


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_load_model_bundle_archive_and_symmetry(tmp_path: Path):
    stage = tmp_path / "stage_bundle"
    (stage / "models").mkdir(parents=True)
    _write_box_ply_mm(stage / "models" / "obj_000003.ply", (160.0, 120.0, 100.0))
    _write_box_ply_mm(stage / "models" / "obj_000005.ply", (140.0, 140.0, 80.0))
    (stage / "detector.pt").write_bytes(b"det")
    (stage / "gdrn_config.py").write_text("# cfg\n", encoding="utf-8")
    (stage / "gdrn_best.pth").write_bytes(b"gdrn")
    (stage / "bundle_manifest.json").write_text(
        json.dumps(
            {
                "bundle_name": "demo_parts",
                "schema_version": "1.0",
                "input_size_hw": [480, 640],
                "detector_weights": "detector.pt",
                "gdrn_config": "gdrn_config.py",
                "gdrn_weights": "gdrn_best.pth",
                "cad_dir": "models",
                "default_depth_mode": "completed",
                "default_refine_mode": "depth_refine",
                "objects": [
                    {
                        "det_cls_id": 0,
                        "bop_obj_id": 3,
                        "class_name": "part_a",
                        "cad_file": "models/obj_000003.ply",
                        "sym": "box180",
                    },
                    {
                        "det_cls_id": 1,
                        "bop_obj_id": 5,
                        "class_name": "part_b",
                        "cad_file": "models/obj_000005.ply",
                        "sym": "none",
                    },
                ],
            }
        ),
        encoding="utf-8",
    )

    tar_path = tmp_path / "model_bundle_demo_parts.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tar:
        for item in sorted(stage.rglob("*")):
            tar.add(item, arcname=str(item.relative_to(stage)))

    manifest = load_model_bundle(tar_path, verify_files=True)
    try:
        assert manifest.bundle_name == "demo_parts"
        assert manifest.by_det_cls[0].bop_obj_id == 3
        assert manifest.by_det_cls[0].sym == "box180"
        assert manifest.by_det_cls[1].class_name == "part_b"
        assert manifest.cad_path_for(manifest.by_det_cls[0]).is_file()
    finally:
        manifest.close()

    r_pos = np.eye(3)
    r_flip = np.diag([-1.0, -1.0, 1.0])
    r_c1, _ = canonicalize_pose_symmetry(r_pos, np.zeros(3), sym="box180")
    r_c2, _ = canonicalize_pose_symmetry(r_flip, np.zeros(3), sym="box180")
    assert np.allclose(r_c1, r_c2, atol=1e-6)


class _FakePosePredictor:
    def __init__(self) -> None:
        self.calls: List[Dict[str, Any]] = []

    def predict_instances(
        self,
        rgb: np.ndarray,
        detections: Sequence[Dict[str, Any]],
        cam_k: np.ndarray,
        *,
        depth_m: Optional[np.ndarray] = None,
        refine_mode: str = "depth_refine",
    ) -> Tuple[List[Dict[str, Any]], Dict[str, float]]:
        self.calls.append(
            {
                "n_det": len(detections),
                "has_depth": depth_m is not None,
                "refine_mode": refine_mode,
            }
        )
        out = []
        for det in detections:
            out.append(
                {
                    "det_cls_id": int(det["cls"]),
                    "bop_obj_id": 3 if int(det["cls"]) == 0 else 5,
                    "class_name": str(det["class_name"]),
                    "conf": float(det["conf"]),
                    "bbox_xyxy": list(det["bbox_xyxy"]),
                    "R": np.eye(3, dtype=np.float64),
                    "t": np.array([0.05, -0.02, 0.70], dtype=np.float64),
                    "refine_mode": "icp" if depth_m is not None else "gdrn_rgb_only",
                }
            )
        return out, {"gdrn_est_s": 0.005, "depth_refine_s": 0.002 if depth_m is not None else 0.0}


class _MockLazyCameraSource:
    def __init__(self, fail_once: bool = False) -> None:
        self.running = False
        self.sequence = 0
        self.start_count = 0
        self.stop_count = 0
        self.fail_once = fail_once

    def status_dict(self) -> Dict[str, Any]:
        return {"running": self.running, "sequence": self.sequence}

    def start(self, need_depth: bool = True) -> None:
        self.running = True
        self.start_count += 1

    def stop(self) -> None:
        self.running = False
        self.stop_count += 1

    def capture_fresh(self, *, need_depth: bool = True, timeout_s: float = 5.0) -> Any:
        from module_internal.vision_inference.core_6d import CameraCalibration
        from module_internal.vision_inference.server_ros import CapturedFrame

        self.start(need_depth=need_depth)
        try:
            if self.fail_once:
                self.fail_once = False
                raise TimeoutError("simulated timeout")
            self.sequence += 1
            rgb = np.full((120, 160, 3), 100, dtype=np.uint8)
            depth = np.full((120, 160), 700, dtype=np.uint16) if need_depth else None
            return CapturedFrame(
                rgb=rgb,
                depth_raw=depth,
                calibration=CameraCalibration.from_pinhole(160, 120, fx=200.0, fy=200.0),
                color_timestamp=1700000100.25,
                depth_timestamp=1700000100.255 if need_depth else None,
                source_frame="camera_color_optical_frame",
                sequence=self.sequence,
                wait_s=0.012,
            )
        finally:
            self.stop()


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION or torch is None or cv2 is None,
    reason="requires internal vision_inference, torch, and cv2",
)
def test_vision_inference_server_lifecycle_tf_and_debug(tmp_path: Path):
    from module_internal.vision_inference.core_6d import Vision6DCore
    from module_internal.vision_inference.server_ros import VisionInferenceServer

    bundle_dir = tmp_path / "bundle"
    (bundle_dir / "models").mkdir(parents=True)
    _write_box_ply_mm(bundle_dir / "models" / "obj_000003.ply", (100.0, 100.0, 80.0))
    (bundle_dir / "detector.pt").write_bytes(b"x")
    (bundle_dir / "gdrn_config.py").write_text("# cfg\n", encoding="utf-8")
    (bundle_dir / "gdrn_best.pth").write_bytes(b"x")
    (bundle_dir / "bundle_manifest.json").write_text(
        json.dumps(
            {
                "bundle_name": "unit_test_bundle",
                "schema_version": "1.0",
                "input_size_hw": [120, 160],
                "detector_weights": "detector.pt",
                "gdrn_config": "gdrn_config.py",
                "gdrn_weights": "gdrn_best.pth",
                "cad_dir": "models",
                "default_depth_mode": "completed",
                "default_refine_mode": "icp",
                "objects": [
                    {
                        "det_cls_id": 0,
                        "bop_obj_id": 3,
                        "class_name": "part_a",
                        "cad_file": "models/obj_000003.ply",
                        "sym": "box180",
                    }
                ],
            }
        ),
        encoding="utf-8",
    )
    manifest = load_model_bundle(bundle_dir, verify_files=True)

    det_calls = {"count": 0}
    lingbot_calls = {"count": 0}
    pose_backend = _FakePosePredictor()

    def _mock_det(_rgb_t: Any, _conf: float) -> List[Dict[str, Any]]:
        det_calls["count"] += 1
        if det_calls["count"] == 1:
            return []
        return [{"bbox_xyxy": [40.0, 30.0, 120.0, 90.0], "conf": 0.95, "cls": 0, "class_name": "part_a"}]

    def _mock_lingbot(_rgb_t: Any, depth_t: Any) -> Any:
        lingbot_calls["count"] += 1
        return torch.where(depth_t[0, 0] > 0, depth_t[0, 0], torch.full_like(depth_t[0, 0], 0.70))

    core = Vision6DCore(
        manifest=manifest,
        enable_lingbot_depth=True,
        device="cpu",
        detector_backend=_mock_det,
        depth_completer_backend=_mock_lingbot,
        pose_estimator_backend=pose_backend,
    )
    cam_src = _MockLazyCameraSource(fail_once=True)
    tf_queries: List[Tuple[str, str, float]] = []
    tf_broadcasts: List[Dict[str, Any]] = []

    def _mock_tf_lookup(target: str, source: str, ts: float) -> Tuple[np.ndarray, float]:
        tf_queries.append((target, source, ts))
        mat = np.eye(4, dtype=np.float64)
        mat[:3, 3] = [0.50, 0.10, 0.20]
        return mat, ts

    def _mock_tf_broadcast(**kwargs: Any) -> None:
        tf_broadcasts.append(kwargs)

    server = VisionInferenceServer(
        core=core,
        camera_source=cam_src,
        target_frame="base_link",
        publish_tf=True,
        debug_root=tmp_path / "debug_out",
        tf_lookup_fn=_mock_tf_lookup,
        tf_broadcast_fn=_mock_tf_broadcast,
    )

    try:
        ok_before, msg_before = server.handle_health()
        assert not ok_before
        assert json.loads(msg_before)["camera"]["running"] is False

        server.start_background_warmup().result(timeout=10.0)
        ok_after, msg_after = server.handle_health()
        health = json.loads(msg_after)
        assert ok_after
        assert health["worker"]["state"] == "ready"
        assert health["warmup"]["state"] == "ready"
        assert health["camera"]["running"] is False
        assert lingbot_calls["count"] == 1
        assert len(pose_backend.calls) == 1

        ok_fail, _ = server.handle_infer("completed")
        assert not ok_fail
        assert cam_src.running is False
        assert cam_src.start_count == 1 and cam_src.stop_count == 1

        assert server.handle_debug(True)[0] is True
        ok_comp, msg_comp = server.handle_infer("completed", measure_resources=True)
        assert ok_comp
        assert len(msg_comp.encode("utf-8")) < 4096
        assert cam_src.running is False

        resp = json.loads(msg_comp)
        assert resp["mode"] == "infer_completed"
        assert resp["depth_source"] == "completed"
        assert len(resp["instances"]) == 1
        inst = resp["instances"][0]
        assert inst["class_name"] == "part_a"
        assert inst["pose_target"]["t_m"] == pytest.approx([0.55, 0.08, 0.90], abs=1e-4)
        assert tf_queries[-1] == ("base_link", "camera_color_optical_frame", 1700000100.25)
        assert len(tf_broadcasts) == 1
        assert tf_broadcasts[0]["child_frame"] == "vision_obj_part_a_0"

        lingbot_before_raw = lingbot_calls["count"]
        ok_raw, msg_raw = server.handle_infer("raw")
        assert ok_raw
        assert lingbot_calls["count"] == lingbot_before_raw
        assert json.loads(msg_raw)["depth_source"] == "raw"

        ok_rgb, msg_rgb = server.handle_infer("rgb_only")
        assert ok_rgb
        assert json.loads(msg_rgb)["depth_source"] == "rgb_only"

        ok_save, msg_save = server.handle_save_debug()
        assert ok_save
        saved_dir = Path(json.loads(msg_save)["saved_dir"])
        assert (saved_dir / "overlay_6d.png").is_file()
        assert (saved_dir / "response.json").is_file()
    finally:
        server.shutdown()


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION or torch is None or cv2 is None,
    reason="requires internal vision_inference, torch, and cv2",
)
def test_point_to_plane_icp_refines_z_translation():
    from module_internal.vision_inference.gdrn_engine.generic_predictor import (
        refine_pose_point_to_plane_icp,
    )

    xs, ys = np.meshgrid(np.linspace(-0.05, 0.05, 11), np.linspace(-0.05, 0.05, 11))
    cad_pts = np.stack([xs.ravel(), ys.ravel(), np.zeros_like(xs.ravel())], axis=1).astype(np.float32)
    cad_nrm = np.tile(np.array([[0.0, 0.0, -1.0]], dtype=np.float32), (len(cad_pts), 1))

    cam_k = np.array([[400.0, 0.0, 80.0], [0.0, 400.0, 60.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    depth_m = np.full((120, 160), 0.80, dtype=np.float32)
    r_init = np.eye(3, dtype=np.float64)
    t_init = np.array([0.0, 0.0, 0.810], dtype=np.float64)

    _, t_ref, accepted = refine_pose_point_to_plane_icp(
        r_init=r_init,
        t_init=t_init,
        cad_pts_m=cad_pts,
        cad_normals=cad_nrm,
        depth_m=depth_m,
        cam_k=cam_k,
        bbox_xyxy=[50.0, 35.0, 110.0, 85.0],
    )
    assert accepted is True
    assert abs(t_ref[2] - 0.80) < abs(t_init[2] - 0.80)


# ---------------------------------------------------------------------------
# Skill & Behavior Tree Node
# ---------------------------------------------------------------------------


class _FakeVisionClient:
    def __init__(self, payload: Dict[str, Any]) -> None:
        self.payload = payload
        self.calls: List[Tuple[str, bool]] = []

    def infer(self, mode: str = "completed", measure_resources: bool = False) -> Dict[str, Any]:
        self.calls.append((mode, measure_resources))
        return self.payload


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_vision_pose6d_detect_disabled_and_dry_run(monkeypatch: pytest.MonkeyPatch):
    """Verify internal VisionPose6dDetect is discoverable, disableable, and dry-run safe."""
    bb = py_trees.blackboard.Client(name="test_factory_os")
    factory = BehaviorTreeFactory(blackboard_client=bb, enable_parallel_loading=False)
    created = factory._create_node_instance(
        "VisionPose6dDetect",
        label="通用6D视觉识别",
        namespace="",
        params=ParamsWrapper({"enable": True, "mode": "completed"}),
    )
    assert isinstance(created, VisionPose6dDetect)

    disabled_node = VisionPose6dDetect(
        name="vision_disabled",
        label="通用6D视觉识别",
        namespace="",
        params=ParamsWrapper({"enable": False, "mode": "completed"}),
    )
    disabled_node.initialise()
    assert disabled_node.update() == Status.SUCCESS

    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    dry_node = VisionPose6dDetect(
        name="vision_dry_os",
        label="通用6D视觉识别",
        namespace="",
        params=ParamsWrapper({"enable": True, "mode": "completed"}),
    )
    dry_node.initialise()
    assert dry_node.update() == Status.SUCCESS
    assert "dry-run" in dry_node.feedback_message


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_pose6d_infer_skill_and_bt_node(monkeypatch: pytest.MonkeyPatch):
    sample_payload = {
        "mode": "infer_completed",
        "target_frame": "base_link",
        "instances": [
            {
                "instance_idx": 0,
                "obj_id": 3,
                "class_name": "part_a",
                "conf": 0.72,
                "pose_cam": {"t_m": [0.0, 0.0, 0.8]},
                "pose_target": {
                    "t_m": [0.40, 0.10, 0.75],
                    "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                    "rpy_rad": [0.1, 0.2, 0.3],
                },
            },
            {
                "instance_idx": 1,
                "obj_id": 5,
                "class_name": "part_b",
                "conf": 0.96,
                "pose_cam": {"t_m": [0.0, 0.0, 0.6]},
                "pose_target": {
                    "t_m": [0.55, -0.12, 0.81],
                    "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                    "rpy_rad": [0.05, -0.15, 1.57],
                },
            },
        ],
    }

    fake_client = _FakeVisionClient(sample_payload)
    skill = DetectPose6dSkill(service_client=fake_client)
    # SingleCallSkill lifecycle: uninitialized execute fails cleanly
    assert not skill.execute().success
    assert not skill.is_finished()

    # Parameter validation guards
    assert skill.initialize(DetectPose6dParams(mode="bad")).error_code == "INVALID_MODE"
    assert skill.initialize(DetectPose6dParams(timeout=0.0)).error_code == "INVALID_TIMEOUT"
    assert skill.initialize(DetectPose6dParams(min_conf=1.5)).error_code == "INVALID_MIN_CONF"
    assert skill.initialize(DetectPose6dParams(obj_id_filter=-1)).error_code == "INVALID_OBJ_ID"

    # Cancellation semantics
    assert skill.initialize(DetectPose6dParams(mode="completed", min_conf=0.80)).success
    assert skill.cancel().success
    assert skill.is_finished()
    assert skill.execute().error_code == "CANCELLED"
    assert len(fake_client.calls) == 0

    # Normal execution + SingleCallSkill idempotency (second execute reuses cached Result)
    assert skill.initialize(DetectPose6dParams(mode="completed", min_conf=0.80, timeout=15.0)).success
    res = skill.execute()
    assert res.success
    assert skill.is_finished()
    assert len(fake_client.calls) == 1
    assert skill.execute() is res
    assert len(fake_client.calls) == 1
    assert len(res.data["instances"]) == 1
    best_pose: Pose6D = res.data["best_pose6d"]
    assert isinstance(best_pose, Pose6D)
    assert best_pose.to_list() == pytest.approx([0.55, -0.12, 0.81, 1.57, -0.15, 0.05])

    bb = py_trees.blackboard.Client(name="test_factory")
    factory = BehaviorTreeFactory(blackboard_client=bb, enable_parallel_loading=False)
    created = factory._create_node_instance(
        "VisionPose6dDetect",
        label="通用6D视觉识别",
        namespace="",
        params=ParamsWrapper({"enable": True, "mode": "completed"}),
    )
    assert isinstance(created, VisionPose6dDetect)

    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    dry_node = VisionPose6dDetect(
        name="vision_dry",
        label="通用6D视觉识别",
        namespace="",
        params=ParamsWrapper({"enable": True, "mode": "completed"}),
    )
    dry_node.initialise()
    assert dry_node.update() == Status.SUCCESS
    assert "dry-run" in dry_node.feedback_message

    monkeypatch.setenv("STUDIO_DRY_RUN", "0")
    live_skill = DetectPose6dSkill(service_client=_FakeVisionClient(sample_payload))
    live_node = VisionPose6dDetect(
        name="vision_live",
        label="通用6D视觉识别",
        namespace="",
        params=ParamsWrapper(
            {
                "enable": True,
                "mode": "completed",
                "class_filter": "part_b",
                "instances_board_key": "test_pose6d_instances",
                "best_pose_board_key": "test_pose6d_best",
                "raw_response_board_key": "test_pose6d_raw",
            }
        ),
        skill=live_skill,
    )
    live_node.initialise()
    assert live_node.update() == Status.SUCCESS
    bb.register_key("test_pose6d_best", access=py_trees.common.Access.READ)
    bb.register_key("test_pose6d_instances", access=py_trees.common.Access.READ)
    assert bb.get("test_pose6d_best") == pytest.approx([0.55, -0.12, 0.81, 1.57, -0.15, 0.05])
    assert len(bb.get("test_pose6d_instances")) == 1


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_vision_pose6d_to_grasp_tf_transform_and_bounds():
    import math

    py_trees.blackboard.Blackboard.clear()

    from orchestration.nodes.vision_grasp_internal import (
        VisionPose6dToGrasp,
        get_base_to_waist_level_matrix,
        make_matrix44,
        rotmat_to_ypr_deg,
        transform_pose_to_base,
    )
    from orchestration.nodes.vision_grasp_internal.vision_pose6d_to_grasp import ypr_rad_to_rotmat

    # 1. waist_level_link zeroes torso pitch/roll while preserving horizontal yaw and translation
    t_waist_tilted = make_matrix44(
        ypr_rad_to_rotmat(math.radians(30.0), math.radians(15.0), math.radians(-8.0)),
        [0.10, -0.05, 0.85],
    )
    t_waist_level = get_base_to_waist_level_matrix(t_waist_tilted)
    ypr_lvl = rotmat_to_ypr_deg(t_waist_level[:3, :3])
    assert ypr_lvl[1] == pytest.approx(0.0, abs=1e-6)
    assert ypr_lvl[2] == pytest.approx(0.0, abs=1e-6)
    assert t_waist_level[:3, 3] == pytest.approx([0.10, -0.05, 0.85], abs=1e-6)

    # 2. Optical frame (camera_color_optical_frame) -> base_link via TF lookup
    # Optical frame: +Z forward (base +X), +X right (base -Y), +Y down (base -Z)
    r_base_cam = np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        dtype=np.float64,
    )
    t_base_cam = make_matrix44(r_base_cam, [0.20, 0.0, 1.30])
    tf_calls: List[Tuple[str, str, float]] = []

    def _mock_tf(target: str, source: str, ts: float) -> Tuple[np.ndarray, float]:
        tf_calls.append((target, source, ts))
        if source == "camera_color_optical_frame":
            return t_base_cam, ts
        if source == "waist_yaw_link":
            return t_waist_tilted, ts
        raise KeyError(source)

    inst = {
        "class_name": "part_a",
        "obj_id": 3,
        "conf": 0.92,
        "pose_cam": {"t_m": [-0.15, 0.35, 0.50], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]},
        "pose_target": {"t_m": [0.70, 0.15, 0.95], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]},
    }
    mat_tf, meta_tf = transform_pose_to_base(
        inst,
        control_frame="base_link",
        raw_target_frame="base_link",
        source_frame="camera_color_optical_frame",
        tf_lookup_fn=_mock_tf,
        force_tf_lookup=True,
    )
    assert meta_tf["tf_path"] == "tf:base_link<-camera_color_optical_frame"
    assert mat_tf[:3, 3] == pytest.approx([0.70, 0.15, 0.95], abs=1e-6)
    assert tf_calls[-1][:2] == ("base_link", "camera_color_optical_frame")

    # 3. Virtual waist_level_link -> base_link path
    mat_wl, meta_wl = transform_pose_to_base(
        {"pose_target": {"t_m": [0.40, 0.0, 0.10], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}},
        control_frame="base_link",
        raw_target_frame="waist_level_link",
        tf_lookup_fn=_mock_tf,
    )
    assert "waist_level_link" in meta_wl["tf_path"]
    assert mat_wl[2, 3] == pytest.approx(0.95, abs=1e-6)

    # 4. Node execution: auto selects left for y>=0, right for y<0, dual outputs both 6 & 7
    bb = py_trees.blackboard.Client(name="test_grasp_node")
    bb.register_key("pose6d_instances", access=py_trees.common.Access.WRITE)
    bb.register_key("pose6d_raw_response", access=py_trees.common.Access.WRITE)
    bb.set("pose6d_instances", [inst])
    bb.set("pose6d_raw_response", {"target_frame": "base_link", "color_timestamp": 123.0})

    node_auto = VisionPose6dToGrasp(
        name="plan_auto",
        label="6D位姿TF变换与抓取规划",
        namespace="",
        params=ParamsWrapper(
            {
                "grasp_style": "legacy",
                "freeze_torso": False,
                "arm_mode": "auto",
                "force_tf_lookup": True,
                "cad_size_xyz_m": [0.24, 0.24, 0.24],
            }
        ),
        tf_lookup_fn=_mock_tf,
    )
    node_auto.initialise()
    assert node_auto.update() == Status.SUCCESS
    bb.register_key("grasp_selected_arm", access=py_trees.common.Access.READ)
    bb.register_key("grasp_reach_cmds", access=py_trees.common.Access.READ)
    bb.register_key("grasp_plan_summary", access=py_trees.common.Access.READ)
    assert bb.get("grasp_selected_arm") == "left"
    reach_cmds = bb.get("grasp_reach_cmds")
    assert [c["planner_index"] for c in reach_cmds] == [2, 6]
    assert reach_cmds[1]["cmd_vec"][:3] == pytest.approx([0.70, 0.15, 0.95], abs=1e-4)

    # Dual arm mode generates planners 2, 6, 7 split by ±object_width_m/2
    node_dual = VisionPose6dToGrasp(
        name="plan_dual",
        label="6D位姿TF变换与抓取规划",
        namespace="",
        params=ParamsWrapper(
            {
                "grasp_style": "legacy",
                "freeze_torso": False,
                "arm_mode": "dual",
                "object_width_m": 0.24,
                "cad_size_xyz_m": [0.24, 0.24, 0.24],
            }
        ),
        tf_lookup_fn=_mock_tf,
    )
    node_dual.initialise()
    assert node_dual.update() == Status.SUCCESS
    assert bb.get("grasp_selected_arm") == "both"
    dual_reach = bb.get("grasp_reach_cmds")
    assert [c["planner_index"] for c in dual_reach] == [2, 6, 7]
    assert dual_reach[1]["cmd_vec"][1] == pytest.approx(0.15 + 0.12, abs=1e-4)
    assert dual_reach[2]["cmd_vec"][1] == pytest.approx(0.15 - 0.12, abs=1e-4)

    # Out-of-bounds safety check rejects unsafe target
    bb.set(
        "pose6d_instances",
        [{"class_name": "far_obj", "pose_target": {"t_m": [2.50, 0.0, 0.95]}}],
    )
    node_oob = VisionPose6dToGrasp(
        name="plan_oob",
        label="6D位姿TF变换与抓取规划",
        namespace="",
        params=ParamsWrapper({"arm_mode": "auto"}),
    )
    node_oob.initialise()
    assert node_oob.update() == Status.FAILURE
    assert "超出安全工作空间" in node_oob.feedback_message


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_vision_pose6d_grasp_scenario_dry_run(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    py_trees.blackboard.Blackboard.clear()

    from apps.test_vision_pose6d_grasp_internal.run_vision_grasp_demo import (
        build_board_overrides,
        build_hardware_config,
        parse_args,
        patch_board_json,
    )
    from orchestration.engine.behavior_tree_controller import BehaviorTreeController
    from orchestration.nodes.control import wait_seconds as wait_seconds_mod
    from orchestration.utils.blackboard_utils import apply_blackboard_data_from_json

    scenario_dir = (
        REPO_ROOT / "orchestration" / "scenarios" / "scenarios_internal" / "vision_pose6d_grasp_v1"
    )
    assert (scenario_dir / "py_tree.json").is_file()
    assert (scenario_dir / "py_tree_child.json").is_file()
    assert (scenario_dir / "board.json").is_file()
    assert (scenario_dir / "hardware_config.json").is_file()
    hw_base = json.loads((scenario_dir / "hardware_config.json").read_text(encoding="utf-8"))
    assert hw_base.get("skip_camera") is True

    # Verify thin launcher has zero adapters imports
    launcher_src = (
        REPO_ROOT / "apps" / "test_vision_pose6d_grasp_internal" / "run_vision_grasp_demo.py"
    ).read_text(encoding="utf-8")
    assert "from adapters" not in launcher_src
    assert "import adapters" not in launcher_src

    mock_args = parse_args(["--observe-only", "--mock-vision"])
    mock_overrides = build_board_overrides(mock_args, summary_json_path="")
    assert mock_overrides["vision_detect_enable"] is False
    assert mock_overrides["pose6d_best_target"] == pytest.approx(
        [0.72, 0.00, 0.95, 0.0, 1.5707963, 0.0]
    )
    patched_hw = tmp_path / "hw.json"
    build_hardware_config(mock_args, scenario_dir / "hardware_config.json", patched_hw)
    hw_out = json.loads(patched_hw.read_text(encoding="utf-8"))
    assert hw_out["skip_camera"] is True
    assert hw_out["skip_end_effector"] is True

    summary_file = tmp_path / "summary.json"
    patched_board = tmp_path / "board.json"
    cli_args = parse_args(["--dry-run", "--head-pitch-deg", "10", "--arm", "dual"])
    overrides = build_board_overrides(cli_args, summary_json_path=str(summary_file))
    assert overrides["execute_arm_motion"] is False
    assert overrides["head_observe_pitch_deg"] == pytest.approx(10.0)
    patch_board_json(scenario_dir / "board.json", overrides, patched_board)

    monkeypatch.setenv("STUDIO_DRY_RUN", "1")
    monkeypatch.setattr(wait_seconds_mod, "_DRY_RUN", True)

    bb = py_trees.blackboard.Client(name="test_vision_grasp_bt", namespace="/")
    apply_blackboard_data_from_json(bb, str(patched_board), use_group_prefix=False)
    factory = BehaviorTreeFactory(
        bb,
        enable_parallel_loading=False,
        subtree_json_path=str(scenario_dir / "py_tree_child.json"),
    )
    factory.reload_subtree_config()
    controller = BehaviorTreeController(factory)
    tree = controller.load_tree_only(str(scenario_dir / "py_tree.json"), bb)
    assert tree is not None and tree.root is not None
    tree.tick()
    assert tree.root.status == Status.SUCCESS
    assert summary_file.is_file()
    summary = json.loads(summary_file.read_text(encoding="utf-8"))
    assert summary["selected_arm"] == "both"
    assert summary["object_xyz_base_m"] == pytest.approx([0.72, 0.0016, 0.95], abs=1e-2)
    assert set(summary["stages"].keys()) == {"pre", "approach", "reach", "lift"}


# ---------------------------------------------------------------------------
# Repository Hygiene Guard
# ---------------------------------------------------------------------------


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION,
    reason="internal vision modules excluded in opensource artifact",
)
def test_new_vision_toolchain_files_hygiene_no_user_paths_or_business_coupling():
    scan_paths = [
        REPO_ROOT / "config" / "vision_toolchain.yaml.template",
        REPO_ROOT / "module_internal" / "vision_collect",
        REPO_ROOT / "module_internal" / "vision_data",
        REPO_ROOT / "module_internal" / "vision_inference",
        REPO_ROOT / "skills" / "vision_internal",
        REPO_ROOT / "orchestration" / "nodes" / "vision_grasp_internal",
        REPO_ROOT / "orchestration" / "scenarios" / "scenarios_internal" / "vision_pose6d_grasp_v1",
        REPO_ROOT / "apps" / "test_vision_pose6d_grasp_internal",
        REPO_ROOT / "docs_internal" / "letools_vision_toolchain_guide.md",
    ]
    files_to_check: List[Path] = []
    for p in scan_paths:
        if p.is_file():
            files_to_check.append(p)
        elif p.is_dir():
            for child in p.rglob("*"):
                if child.is_file() and child.suffix in (".py", ".sh", ".yaml", ".template", ".md"):
                    files_to_check.append(child)

    assert len(files_to_check) >= 12
    for fpath in files_to_check:
        text = fpath.read_text(encoding="utf-8", errors="replace")
        low = text.lower()
        assert "/home/dsy" not in text, f"Hardcoded /home/dsy found in {fpath}"
        assert "zhaofeng" not in low, f"Business coupling 'zhaofeng' found in {fpath}"
        assert "haichen" not in low, f"Business coupling 'haichen' found in {fpath}"


@pytest.mark.unit
@pytest.mark.skipif(
    not _HAS_INTERNAL_VISION or torch is None or cv2 is None,
    reason="requires internal vision_inference, torch, and cv2",
)
def test_ensure_gdrnpp_paths_coexists_with_letools_core():
    import core as letools_core
    from core.common.logger import get_logger
    from module_internal.vision_inference.gdrn_engine.generic_predictor import (
        ensure_gdrnpp_paths,
    )

    assert callable(get_logger)
    engine_root = ensure_gdrnpp_paths()
    assert (engine_root / "core" / "gdrn_modeling").is_dir()
    assert str(engine_root / "core") in list(letools_core.__path__)
    # LeTools core.common remains importable alongside GDRN++ core
    from core.common.logger import get_logger as get_logger_after

    assert get_logger_after is get_logger

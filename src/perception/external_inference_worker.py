from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import sys
import traceback

import numpy as np
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.grasping.models import GraspCandidate, PerceptionResult
from src.grasping.planning import PureGraspPlanner
from src.perception.geometry import (
    depth_to_scene_points,
    keep_largest_point_cluster,
    median_filter_depth,
    remove_radius_outliers,
    save_segmentation_outputs,
)
from src.robot.types import EndPoseMMDeg
from src.run_grasp_pipeline_ros2 import build_config, build_parser
from src.utils.calibration import load_camera_to_tcp_transform


@dataclass(slots=True)
class SimpleIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    ppx: float
    ppy: float


def _json_dumps(payload: dict[str, object]) -> str:
    return json.dumps(payload, ensure_ascii=False, indent=2)


def _parse_options_json(text: str) -> dict[str, object]:
    if not text or not text.strip():
        return {}
    payload = json.loads(text)
    if not isinstance(payload, dict):
        raise ValueError("options_json must decode to an object")
    return payload


def _build_args_from_options(options: dict[str, object]) -> argparse.Namespace:
    parser = build_parser()
    args = parser.parse_args([])
    extra_cli_args: list[str] = []
    for key, value in options.items():
        if key == "extra_cli_args":
            if isinstance(value, list):
                extra_cli_args = [str(item) for item in value]
            continue
        if hasattr(args, key):
            setattr(args, key, value)
    if extra_cli_args:
        args = parser.parse_args(extra_cli_args, namespace=args)
    return args


def _load_hand_eye_matrix(config_path: str | Path) -> np.ndarray:
    resolved = Path(config_path).expanduser().resolve()
    with open(resolved, "r", encoding="utf-8") as handle:
        payload = yaml.safe_load(handle)
    calib = payload.get("calibration", {})
    transform, _ = load_camera_to_tcp_transform(calib, allow_legacy=False)
    return np.asarray(transform, dtype=np.float64).reshape(4, 4)


def _rotation_matrix_to_list(rotation: np.ndarray) -> list[list[float]]:
    matrix = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    return [[float(value) for value in row] for row in matrix]


def _candidate_to_dict(candidate: GraspCandidate) -> dict[str, object]:
    return {
        "instance_index": int(candidate.instance_index),
        "score": float(candidate.score),
        "width_m": float(candidate.width_m),
        "depth_m": float(candidate.depth_m),
        "translation_camera_m": [float(value) for value in candidate.translation_camera_m],
        "rotation_camera": _rotation_matrix_to_list(candidate.rotation_camera),
        "object_center_camera_m": (
            [float(value) for value in candidate.object_center_camera_m]
            if candidate.object_center_camera_m is not None
            else None
        ),
        "center_offset_m": (
            float(candidate.center_offset_m) if candidate.center_offset_m is not None else None
        ),
    }


def _plan_to_dict(plan) -> dict[str, object]:
    return {
        "candidate": _candidate_to_dict(plan.candidate),
        "target_base_m": [float(value) for value in plan.target_base_m],
        "target_rpy_deg": [float(value) for value in plan.target_rpy_deg],
        "pregrasp_base_m": [float(value) for value in plan.pregrasp_base_m],
        "grasp_base_m": [float(value) for value in plan.grasp_base_m],
        "retreat_base_m": [float(value) for value in plan.retreat_base_m],
        "within_workspace": bool(plan.within_workspace),
        "workspace_violations": [str(item) for item in plan.workspace_violations],
    }


class ExternalInferenceEngine:
    def __init__(self) -> None:
        self._segmenter = None
        self._graspnet = None
        self._runtime_key: tuple[str, str] | None = None
        self._planner: PureGraspPlanner | None = None
        self._config = None

    def _ensure_runtime(self, options: dict[str, object]) -> None:
        args = _build_args_from_options(options)
        config, _summary = build_config(args)
        hand_eye_path = str(options.get("hand_eye_config") or config.hand_eye_config_path)
        runtime_key = (
            str(config.graspnet_checkpoint),
            str(config.sam3_checkpoint),
            hand_eye_path,
        )
        if self._runtime_key == runtime_key and self._planner is not None:
            self._config = config
            self._planner.config = config
            return

        from src.perception.graspnet_runner import GraspNetRunner, resolve_graspnet_checkpoint
        from src.perception.sam3_segmenter import SAM3Segmenter

        checkpoint = resolve_graspnet_checkpoint(config.graspnet_checkpoint)
        if not checkpoint:
            raise RuntimeError("GraspNet checkpoint is not configured")

        hand_eye = _load_hand_eye_matrix(hand_eye_path)
        self._segmenter = SAM3Segmenter(
            device=config.grasp_device,
            checkpoint_path=config.sam3_checkpoint,
        )
        self._graspnet = GraspNetRunner(
            checkpoint_path=checkpoint,
            device=config.grasp_device,
            num_point=config.grasp_num_point,
            topk=config.grasp_topk,
            voxel_size=config.grasp_voxel_size,
            collision_thresh=config.grasp_collision_thresh,
            approach_dist=config.grasp_approach_dist,
        )
        self._planner = PureGraspPlanner(config, hand_eye)
        self._config = config
        self._runtime_key = runtime_key

    @property
    def config(self):
        if self._config is None:
            raise RuntimeError("runtime is not initialized")
        return self._config

    @property
    def planner(self) -> PureGraspPlanner:
        if self._planner is None:
            raise RuntimeError("planner is not initialized")
        return self._planner

    def _segmentation_count(self, segmentation: dict) -> int:
        masks = segmentation.get("masks", [])
        if hasattr(masks, "shape") and len(masks.shape) >= 3:
            return int(masks.shape[0])
        return int(len(masks))

    def _mask_centroid_uv(self, mask_np: np.ndarray) -> tuple[int, int] | None:
        import cv2

        if mask_np is None or not np.any(mask_np):
            return None
        mask_uint8 = mask_np.astype(np.uint8)
        moments = cv2.moments(mask_uint8)
        if moments["m00"] > 0:
            u = int(round(moments["m10"] / moments["m00"]))
            v = int(round(moments["m01"] / moments["m00"]))
            return u, v
        ys, xs = np.where(mask_uint8 > 0)
        if len(xs) == 0:
            return None
        return int(np.mean(xs)), int(np.mean(ys))

    def _filter_scene_grasps_by_mask(
        self,
        *,
        scene_grasp_group,
        mask_np: np.ndarray,
        depth_meters: np.ndarray,
        intrinsics: SimpleIntrinsics,
        projection_radius_px: int = 2,
        depth_tolerance_m: float = 0.04,
    ):
        if scene_grasp_group is None or len(scene_grasp_group) == 0:
            return None

        height, width = mask_np.shape[:2]
        fx = float(intrinsics.fx)
        fy = float(intrinsics.fy)
        cx = float(intrinsics.ppx)
        cy = float(intrinsics.ppy)

        keep_indices: list[int] = []
        topk = min(len(scene_grasp_group), self.config.grasp_topk)
        for grasp_index, grasp in enumerate(scene_grasp_group[:topk]):
            try:
                translation = np.asarray(getattr(grasp, "translation"), dtype=np.float64).reshape(3)
            except Exception:
                continue
            z = float(translation[2])
            if z <= 1e-6:
                continue
            u = int(round((float(translation[0]) * fx / z) + cx))
            v = int(round((float(translation[1]) * fy / z) + cy))
            if not (0 <= u < width and 0 <= v < height):
                continue

            u0 = max(0, u - projection_radius_px)
            u1 = min(width, u + projection_radius_px + 1)
            v0 = max(0, v - projection_radius_px)
            v1 = min(height, v + projection_radius_px + 1)
            if not np.any(mask_np[v0:v1, u0:u1]):
                continue

            local_depth = depth_meters[v, u]
            if local_depth > 0 and abs(float(local_depth) - z) > depth_tolerance_m:
                continue
            keep_indices.append(grasp_index)

        if not keep_indices:
            return None
        return self._graspnet.subset_grasp_group(scene_grasp_group, keep_indices)

    def _perception_overview_lines(self, perception: PerceptionResult, text_prompt: str) -> list[str]:
        instance_count = self._segmentation_count(perception.segmentation)
        lines = [
            f"perception overview: prompt={text_prompt!r} "
            f"instances={instance_count} scene_grasps={perception.scene_grasp_count} "
            f"scene_points={perception.scene_point_count}"
        ]
        if instance_count == 0:
            lines.append("segmentation produced 0 instances for the current prompt")
        return lines

    def analyze(
        self,
        *,
        scene_id: str,
        prompt: str,
        color_bgr: np.ndarray,
        depth_meters: np.ndarray,
        intrinsics: SimpleIntrinsics,
        tcp_pose: EndPoseMMDeg,
        base_to_camera: np.ndarray,
        options: dict[str, object],
        output_dir: Path,
    ) -> dict[str, object]:
        self._ensure_runtime(options)
        config = self.config

        filter_mode = str(config.pointcloud_filter_mode)
        if filter_mode == "median":
            depth_meters = median_filter_depth(depth_meters, kernel_size=config.median_kernel_size)

        segmentation = self._segmenter.segment_text(color_bgr, prompt)
        pointclouds = save_segmentation_outputs(
            color_bgr=color_bgr,
            depth_meters=depth_meters,
            masks=segmentation["masks"],
            scores=segmentation["scores"],
            boxes=segmentation["boxes"],
            text_prompt=prompt,
            intrinsics=intrinsics,
            clip_max=config.clip_max_m,
            output_dir=str(output_dir),
            pointcloud_filter_mode=filter_mode,
            island_eps_m=config.island_eps_m,
            island_min_points=config.island_min_points,
            radius_nb_points=config.radius_nb_points,
            radius_m=config.radius_m,
            pointcloud_backend="manual",
            depth_frame=None,
            color_frame=None,
        )

        scene_points = depth_to_scene_points(
            depth_meters,
            intrinsics,
            clip_max=config.clip_max_m,
            mask=None,
        )
        scene_grasp_group = self._graspnet.predict(
            scene_points=scene_points,
            object_points=scene_points,
        )
        scene_grasp_count = int(len(scene_grasp_group)) if scene_grasp_group is not None else 0

        grasp_groups = []
        object_point_counts: list[int] = []
        object_centers_camera_m: list[tuple[float, float, float] | None] = []
        object_centers_uv: list[tuple[int, int] | None] = []
        object_cloud_paths: list[str | None] = []
        masks = segmentation["masks"]
        count = self._segmentation_count(segmentation)

        for index in range(count):
            mask = masks[index].squeeze()
            mask_np = (
                mask.detach().cpu().numpy().astype(bool)
                if hasattr(mask, "detach")
                else np.asarray(mask).astype(bool)
            )
            object_points = depth_to_scene_points(
                depth_meters,
                intrinsics,
                clip_max=config.clip_max_m,
                mask=mask_np,
            )
            if filter_mode == "island" and object_points is not None and len(object_points) > 0:
                filtered_points, _ = keep_largest_point_cluster(
                    object_points,
                    eps_m=config.island_eps_m,
                    min_points=config.island_min_points,
                )
                object_points = filtered_points.astype(np.float32, copy=False)
            elif filter_mode == "radius" and object_points is not None and len(object_points) > 0:
                filtered_points, _ = remove_radius_outliers(
                    object_points,
                    nb_points=config.radius_nb_points,
                    radius_m=config.radius_m,
                )
                object_points = filtered_points.astype(np.float32, copy=False)

            object_point_counts.append(int(len(object_points)) if object_points is not None else 0)
            if pointclouds[index] is not None and len(pointclouds[index].points) > 0:
                center = np.asarray(pointclouds[index].get_center(), dtype=np.float64).reshape(3)
                object_centers_camera_m.append((float(center[0]), float(center[1]), float(center[2])))
            else:
                object_centers_camera_m.append(None)
            object_centers_uv.append(self._mask_centroid_uv(mask_np))
            grasp_groups.append(
                self._filter_scene_grasps_by_mask(
                    scene_grasp_group=scene_grasp_group,
                    mask_np=mask_np,
                    depth_meters=depth_meters,
                    intrinsics=intrinsics,
                )
            )
            if object_points is not None and len(object_points) > 0:
                cloud_path = output_dir / f"instance_cloud_{index:02d}.npy"
                np.save(cloud_path, np.asarray(object_points, dtype=np.float32))
                object_cloud_paths.append(cloud_path.name)
            else:
                object_cloud_paths.append(None)

        if scene_points is not None:
            np.save(output_dir / "scene_points.npy", np.asarray(scene_points, dtype=np.float32))

        preview_notice = ""
        if config.show_pointcloud:
            preview_notice = (
                "show_pointcloud requested but Open3D popup preview is disabled in external worker mode; "
                "use RViz topics for preview instead"
            )

        perception = PerceptionResult(
            color_bgr=color_bgr,
            depth_meters=depth_meters,
            segmentation=segmentation,
            scene_points=scene_points,
            pointclouds=pointclouds,
            grasp_groups=grasp_groups,
            scene_grasp_count=scene_grasp_count,
            scene_point_count=int(len(scene_points)) if scene_points is not None else 0,
            object_point_counts=object_point_counts,
            object_centers_camera_m=object_centers_camera_m,
            object_centers_uv=object_centers_uv,
        )
        candidate_pool, diagnostics, max_angle = self.planner.collect_grasp_candidates(
            perception,
            tcp_pose,
            base_to_camera,
        )
        if not diagnostics:
            diagnostics = self._perception_overview_lines(perception, prompt)
        if preview_notice:
            diagnostics.append(preview_notice)

        candidate = candidate_pool[0][0] if candidate_pool else None
        plan = self.planner.plan_grasp(candidate, tcp_pose, base_to_camera) if candidate is not None else None
        summary_lines: list[str] = []
        if candidate is None:
            summary_lines.append("no valid grasp candidate found")
            summary_lines.extend(diagnostics)
        else:
            summary_lines.append(f"selected grasp score={candidate.score:.4f}")
            summary_lines.extend(diagnostics[:3])

        return {
            "scene_id": scene_id,
            "prompt": prompt,
            "perception": {
                "scene_id": scene_id,
                "prompt": prompt,
                "camera_frame": str(options.get("camera_frame") or ""),
                "instance_count": int(len(object_point_counts)),
                "scene_grasp_count": int(perception.scene_grasp_count),
                "scene_point_count": int(perception.scene_point_count),
                "object_point_counts": [int(value) for value in object_point_counts],
                "debug_lines": [str(line) for line in diagnostics],
                "scene_points_path": "scene_points.npy" if scene_points is not None else None,
                "object_cloud_paths": object_cloud_paths,
            },
            "candidate_pool": [
                {
                    "candidate": _candidate_to_dict(item[0]),
                    "approach_angle_deg": float(item[1]),
                    "rotation_delta_deg": float(item[2]),
                }
                for item in candidate_pool
            ],
            "candidate": _candidate_to_dict(candidate) if candidate is not None else None,
            "plan": _plan_to_dict(plan) if plan is not None else None,
            "use_pregrasp": bool(config.enable_pregrasp),
            "diagnostics": [str(line) for line in diagnostics],
            "summary": "\n".join(summary_lines),
            "max_approach_angle_deg": float(max_angle),
        }


def _load_request(path: Path) -> dict[str, object]:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def _save_response(path: Path, payload: dict[str, object]) -> None:
    path.write_text(_json_dumps(payload), encoding="utf-8")


def _handle_one_request(engine: ExternalInferenceEngine, request: dict[str, object]) -> dict[str, object]:
    """Process a single inference request dict and return a response dict."""
    work_dir = Path(str(request["work_dir"])).expanduser().resolve()
    color_bgr = np.load(work_dir / str(request["color_npy"]))
    depth_meters = np.load(work_dir / str(request["depth_npy"]))
    camera_info = dict(request["camera_info"])
    intrinsics = SimpleIntrinsics(
        width=int(camera_info["width"]),
        height=int(camera_info["height"]),
        fx=float(camera_info["k"][0]),
        fy=float(camera_info["k"][4]),
        ppx=float(camera_info["k"][2]),
        ppy=float(camera_info["k"][5]),
    )
    tcp_values = list(request["tcp_pose"])
    tcp_pose = EndPoseMMDeg(
        x_mm=float(tcp_values[0]),
        y_mm=float(tcp_values[1]),
        z_mm=float(tcp_values[2]),
        roll_deg=float(tcp_values[3]),
        pitch_deg=float(tcp_values[4]),
        yaw_deg=float(tcp_values[5]),
    )
    base_to_camera = np.asarray(request["base_to_camera"], dtype=np.float64).reshape(4, 4)
    options = _parse_options_json(str(request.get("options_json", "")))
    options["camera_frame"] = str(request.get("camera_frame", ""))

    result = engine.analyze(
        scene_id=str(request["scene_id"]),
        prompt=str(request["prompt"]),
        color_bgr=color_bgr,
        depth_meters=depth_meters,
        intrinsics=intrinsics,
        tcp_pose=tcp_pose,
        base_to_camera=base_to_camera,
        options=options,
        output_dir=work_dir,
    )
    return {"success": True, "message": "analysis completed", "result": result}


def _run_daemon() -> int:
    """Daemon mode: read JSON-line requests from stdin, write JSON-line responses to stdout.

    Protocol:
      - Parent writes one JSON object per line to the process stdin.
      - Worker writes one JSON object per line to stdout for each request.
      - A request with {"type": "ping"} returns {"type": "pong"}.
      - A request with {"type": "shutdown"} causes a clean exit.
      - All other requests are treated as inference requests.
      - stderr is used for diagnostic logging only.
    """
    engine = ExternalInferenceEngine()
    # Use unbuffered binary I/O to avoid line-buffering issues across Python versions.
    stdin = sys.stdin.buffer
    stdout = sys.stdout.buffer

    print("[inference_worker] daemon ready", file=sys.stderr, flush=True)

    while True:
        try:
            raw = stdin.readline()
        except Exception as exc:
            print(f"[inference_worker] stdin read error: {exc}", file=sys.stderr, flush=True)
            break
        if not raw:
            # EOF — parent closed the pipe, exit cleanly.
            break
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        try:
            request = json.loads(line)
        except json.JSONDecodeError as exc:
            response = {"success": False, "message": f"invalid JSON: {exc}"}
            stdout.write((json.dumps(response, ensure_ascii=False) + "\n").encode("utf-8"))
            stdout.flush()
            continue

        msg_type = str(request.get("type", ""))
        if msg_type == "ping":
            stdout.write(b'{"type":"pong"}\n')
            stdout.flush()
            continue
        if msg_type == "shutdown":
            print("[inference_worker] shutdown requested", file=sys.stderr, flush=True)
            break

        try:
            response = _handle_one_request(engine, request)
        except Exception as exc:
            response = {"success": False, "message": str(exc), "traceback": traceback.format_exc()}
            print(f"[inference_worker] request failed: {exc}", file=sys.stderr, flush=True)

        stdout.write((json.dumps(response, ensure_ascii=False) + "\n").encode("utf-8"))
        stdout.flush()

    print("[inference_worker] exiting", file=sys.stderr, flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--request-json", default="")
    parser.add_argument("--response-json", default="")
    parser.add_argument("--daemon", action="store_true",
                        help="Run as a persistent daemon reading requests from stdin.")
    args = parser.parse_args()

    if args.daemon:
        return _run_daemon()

    # Legacy single-shot mode (kept for backward compatibility).
    request_path = Path(args.request_json).expanduser().resolve()
    response_path = Path(args.response_json).expanduser().resolve()
    response_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        request = _load_request(request_path)
        work_dir = request_path.parent
        # Inject work_dir so _handle_one_request can find the npy files.
        request["work_dir"] = str(work_dir)
        response = _handle_one_request(ExternalInferenceEngine(), request)
        _save_response(response_path, response)
        return 0
    except Exception as exc:
        _save_response(
            response_path,
            {"success": False, "message": str(exc), "traceback": traceback.format_exc()},
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

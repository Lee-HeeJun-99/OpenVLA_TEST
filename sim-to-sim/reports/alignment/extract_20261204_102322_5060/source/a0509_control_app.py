from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
import time
import traceback
from pathlib import Path


WORKSPACE = Path(__file__).resolve().parents[1]
CONTROL_ROOT = Path(__file__).resolve().parent
DEFAULT_ISAAC_ROOT = Path(r"C:\isaac-sim-5.1")
DEFAULT_PROJECT = DEFAULT_ISAAC_ROOT / "custom" / "a0509_project"
DEFAULT_SCENE = (
    DEFAULT_PROJECT / "USD" / "version_1" / "a0509_version_1_scaled_85x60.usda"
)
DEFAULT_URDF = DEFAULT_PROJECT / "urdf" / "a0509.urdf"
DEFAULT_DESCRIPTOR = CONTROL_ROOT / "config" / "a0509_robot_descriptor.yaml"
DEFAULT_RRT_CONFIG = CONTROL_ROOT / "config" / "a0509_rrt_config.yaml"
DEFAULT_HOME_CONFIG = CONTROL_ROOT / "config" / "a0509_home_pose.json"
DEFAULT_OUTPUT_ROOT = WORKSPACE / "data" / "openvla_a0509"
DEFAULT_CAMERA_PREVIEW_DIR = WORKSPACE / "outputs" / "isaac_sim" / "zed2i_preview"
DEFAULT_VLA_STATISTICS = (
    WORKSPACE
    / "outputs"
    / "trained_models"
    / "checkpoints"
    / "step_000250"
    / "dataset_statistics.json"
)
DEFAULT_VLA_VALIDATION_OUTPUT = (
    WORKSPACE
    / "outputs"
    / "isaac_sim"
    / "vla_validation"
    / "step250_seed3026.json"
)
DEFAULT_RED_CUBE_PRIM = "/World/Cube_7cm"
DEFAULT_YELLOW_CUBE_PRIM = "/World/Environment/Objects/YellowCube"
DEFAULT_BLUE_CUBE_PRIM = "/World/Environment/Objects/BlueCube"
ASCII_RUNTIME_CONFIG_ROOT = Path(
    r"C:\Users\Public\Documents\ESTsoft\CreatorTemp\a0509_vla_control"
)


class ExistingStageClock:
    """Expose timing only; physics and prims remain owned by the opened USD stage."""

    def __init__(self, timeline, physics_dt: float) -> None:
        self._timeline = timeline
        self._physics_dt = float(physics_dt)
        self._manual_time: float | None = None

    def get_physics_dt(self) -> float:
        return self._physics_dt

    @property
    def current_time(self) -> float:
        if self._manual_time is not None:
            return self._manual_time
        return float(self._timeline.get_current_time())

    def enable_manual_time(self) -> None:
        self._manual_time = float(self._timeline.get_current_time())

    def advance(self) -> None:
        if self._manual_time is None:
            raise RuntimeError("Manual simulation time is not enabled")
        self._manual_time += self._physics_dt


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Interactive A0509 IK/RRT controller and OpenVLA recorder."
    )
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--descriptor", type=Path, default=DEFAULT_DESCRIPTOR)
    parser.add_argument("--rrt-config", type=Path, default=DEFAULT_RRT_CONFIG)
    parser.add_argument("--home-config", type=Path, default=DEFAULT_HOME_CONFIG)
    parser.add_argument("--output-root", type=Path, default=DEFAULT_OUTPUT_ROOT)
    parser.add_argument("--robot-prim", default="/World/a0509/base")
    parser.add_argument(
        "--base-yaw-deg",
        type=float,
        default=0.0,
        help="Robot articulation Z yaw applied in the session layer.",
    )
    parser.add_argument("--cube-prim", default=DEFAULT_RED_CUBE_PRIM)
    parser.add_argument(
        "--red-cube-label",
        default="red",
        help=(
            "Language label used for the cube at --cube-prim. "
            "Use 'orange' when evaluating models trained on orange-cube data."
        ),
    )
    parser.add_argument(
        "--red-cube-display-color",
        type=float,
        nargs=3,
        default=None,
        metavar=("R", "G", "B"),
        help=(
            "Optional session-layer RGB displayColor override for --cube-prim."
        ),
    )
    parser.add_argument("--yellow-cube-prim", default=DEFAULT_YELLOW_CUBE_PRIM)
    parser.add_argument("--blue-cube-prim", default=DEFAULT_BLUE_CUBE_PRIM)
    parser.add_argument("--end-effector-frame", default="tool0")
    parser.add_argument(
        "--enable-camera",
        action="store_true",
        help="Enable camera observations after a valid camera prim is added to the scene.",
    )
    parser.add_argument(
        "--primary-camera",
        default="/World/a0509/link_6/tool0/left_Camera",
    )
    parser.add_argument(
        "--secondary-camera",
        default="/World/a0509/link_6/tool0/right_Camera",
        help="Right stereo camera; both eyes use independent render products.",
    )
    parser.add_argument("--disable-secondary-camera", action="store_true")
    parser.add_argument("--camera-width", type=int, default=1280)
    parser.add_argument(
        "--camera-height",
        type=int,
        default=720,
        help="Stereo capture height; 0 preserves each camera prim's aperture aspect ratio.",
    )
    parser.add_argument(
        "--camera-local-rotate-xyz-deg",
        type=float,
        nargs=3,
        default=None,
        metavar=("RX", "RY", "RZ"),
        help=(
            "Optional session-layer local rotateXYZ override for primary and "
            "secondary cameras. Useful for camera extrinsic sweeps."
        ),
    )
    parser.add_argument(
        "--camera-local-translate-m",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help=(
            "Optional session-layer local translation override for primary and "
            "secondary cameras. Use with extrinsic sweeps; this preserves the "
            "left/right stereo baseline when --camera-local-translate-mode=offset."
        ),
    )
    parser.add_argument(
        "--camera-local-translate-mode",
        choices=("absolute", "offset"),
        default="offset",
        help=(
            "How --camera-local-translate-m is applied. offset adds XYZ to the "
            "existing camera translate, absolute replaces it."
        ),
    )
    parser.add_argument(
        "--camera-preview-hz",
        type=float,
        default=2.0,
        help="Docked primary-camera preview refresh rate.",
    )
    parser.add_argument(
        "--camera-preview-width",
        type=int,
        default=384,
        help="Docked preview width; capture data keeps its configured resolution.",
    )
    parser.add_argument("--record-hz", type=float, default=10.0)
    parser.add_argument("--physics-hz", type=float, default=60.0)
    parser.add_argument("--render-hz", type=float, default=30.0)
    parser.add_argument(
        "--uncapped-simulation",
        action="store_true",
        help="Disable Kit real-time and presentation rate limits in headless runs.",
    )
    parser.add_argument(
        "--physics-only-between-renders",
        action="store_true",
        help="Step PhysX without rendering between headless render ticks.",
    )
    parser.add_argument(
        "--motion-speed-scale",
        type=float,
        default=0.42817409318054506,
        help="Trajectory speed multiplier; GUI range is 0.1x to 4.0x.",
    )
    parser.add_argument(
        "--scene-settle-seconds",
        type=float,
        default=1.5,
        help="Advance physics before reading the cube pose or enabling controls.",
    )
    parser.add_argument(
        "--camera-warmup-seconds",
        type=float,
        default=1.5,
        help="Wall-clock warmup for RTX camera render products before recording.",
    )
    parser.add_argument(
        "--instruction",
        default="Pick up the red cube.",
    )
    parser.add_argument(
        "--grasp-dz-m",
        type=float,
        default=0.2644,
        help="Vertical cube-to-tool0 offset used for automatic grasp targets.",
    )
    parser.add_argument(
        "--enable-steamvr",
        action="store_true",
        help="Enable SteamVR tracker input for manual Cartesian IK control.",
    )
    parser.add_argument(
        "--steamvr-on-start",
        action="store_true",
        help="Start in manual SteamVR source after the runtime is ready.",
    )
    parser.add_argument(
        "--steamvr-tracker-serial",
        default=None,
        help="Optional SteamVR tracker serial. If omitted, the first generic tracker is used.",
    )
    parser.add_argument(
        "--steamvr-device-role",
        choices=("tracker", "controller", "any"),
        default="tracker",
        help="Device class to use when no serial is supplied.",
    )
    parser.add_argument(
        "--steamvr-axis-map",
        default="x,-z,y",
        help="Map SteamVR XYZ into Isaac XYZ, e.g. x,-z,y.",
    )
    parser.add_argument(
        "--steamvr-scale",
        type=float,
        default=1.0,
        help="Scale applied to tracker displacement before sending IK targets.",
    )
    parser.add_argument(
        "--steamvr-position-offset",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.0),
        metavar=("X", "Y", "Z"),
        help="Fixed Isaac-world offset added to SteamVR-derived EE targets in meters.",
    )
    parser.add_argument(
        "--steamvr-no-orientation",
        action="store_true",
        help="Use tracker position only and keep the current EE orientation.",
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--auto-start", action="store_true")
    parser.add_argument(
        "--move-home-on-start",
        action="store_true",
        help="Plan and execute a collision-aware move to the stored Home pose.",
    )
    parser.add_argument(
        "--auto-collect-episodes",
        type=int,
        default=0,
        help="Run this many randomized automatic collection episodes.",
    )
    parser.add_argument(
        "--auto-collect-seed",
        type=int,
        default=2026,
        help="Random seed for automated cube layouts and target colors.",
    )
    parser.add_argument(
        "--auto-collect-corrective-fraction",
        type=float,
        default=0.0,
        help="Fraction of episodes that start from an unrecorded near-miss pose.",
    )
    parser.add_argument(
        "--auto-collect-corrective-xy-min-m",
        type=float,
        default=0.06,
    )
    parser.add_argument(
        "--auto-collect-corrective-xy-max-m",
        type=float,
        default=0.10,
    )
    parser.add_argument(
        "--auto-collect-corrective-height-m",
        type=float,
        default=0.04,
    )
    parser.add_argument(
        "--auto-collect-trajectory-profile",
        choices=("continuous_approach", "phased"),
        default="continuous_approach",
    )
    parser.add_argument(
        "--auto-collect-gripper-action-mode",
        choices=("continuous", "binary"),
        default="continuous",
    )
    parser.add_argument(
        "--auto-collect-setup-speed-scale",
        type=float,
        default=4.0,
        help=(
            "Speed used only for unrecorded Home resets and corrective "
            "start positioning."
        ),
    )
    parser.add_argument("--vla-validate-episodes", type=int, default=0)
    parser.add_argument("--vla-validation-seed", type=int, default=3026)
    parser.add_argument("--vla-server-url", default="http://127.0.0.1:8765")
    parser.add_argument("--vla-expected-variant", default=None)
    parser.add_argument(
        "--vla-statistics",
        type=Path,
        default=DEFAULT_VLA_STATISTICS,
    )
    parser.add_argument(
        "--vla-validation-output",
        type=Path,
        default=DEFAULT_VLA_VALIDATION_OUTPUT,
    )
    parser.add_argument("--vla-max-policy-steps", type=int, default=90)
    parser.add_argument("--vla-stagnation-policy-steps", type=int, default=12)
    parser.add_argument("--vla-actions-per-inference", type=int, default=1)
    parser.add_argument(
        "--vla-target-color",
        choices=("red", "yellow", "blue"),
        default=None,
        help=(
            "Force closed-loop VLA validation to use one internal target cube."
        ),
    )
    parser.add_argument(
        "--vla-single-target-cube",
        action="store_true",
        help=(
            "During VLA validation, move non-target cubes out of view/workspace "
            "and evaluate a single visible target cube."
        ),
    )
    parser.add_argument("--vla-continuous-gripper", action="store_true")
    parser.add_argument(
        "--vla-proprio-joint-offsets-rad",
        type=float,
        nargs=6,
        default=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help=(
            "Joint offsets applied only to OFT proprio input before wrapping "
            "to the checkpoint training branch."
        ),
    )
    parser.add_argument(
        "--vla-lock-ik-orientation",
        action="store_true",
        help=(
            "Hold the current wrist orientation during VLA validation IK and "
            "apply only the predicted Cartesian position delta."
        ),
    )
    parser.add_argument(
        "--vla-match-proprio-branch",
        action="store_true",
        help=(
            "Wrap OFT proprio input joints onto the checkpoint statistics "
            "branch. Off by default to preserve the raw runtime joint state."
        ),
    )
    parser.add_argument(
        "--vla-enable-geometry-gate",
        action="store_true",
        help=(
            "Post-process OFT actions using target cube geometry: keep XY "
            "motion target-directed, limit descent before alignment, and block "
            "early gripper close."
        ),
    )
    parser.add_argument("--vla-geometry-gate-xy-aligned-m", type=float, default=0.06)
    parser.add_argument("--vla-geometry-gate-descent-xy-m", type=float, default=0.10)
    parser.add_argument("--vla-geometry-gate-max-xy-step-m", type=float, default=0.018)
    parser.add_argument("--vla-geometry-gate-min-xy-step-m", type=float, default=0.003)
    parser.add_argument("--vla-geometry-gate-max-descent-m", type=float, default=0.008)
    parser.add_argument("--vla-geometry-gate-close-xy-m", type=float, default=0.05)
    parser.add_argument("--vla-geometry-gate-close-z-m", type=float, default=0.11)
    parser.add_argument(
        "--vla-layout-manifest",
        type=Path,
        default=None,
        help="Optional fixed held-out cube-layout manifest for comparable rollouts.",
    )
    parser.add_argument(
        "--vla-video-frames-dir",
        type=Path,
        default=None,
        help="Optional directory for closed-loop validation video frames.",
    )
    parser.add_argument("--vla-video-fps", type=int, default=30)
    parser.add_argument(
        "--dataset-replay-episode",
        type=Path,
        default=None,
        help="Phase 2: replay one recorded dataset episode's GT actions in Isaac Sim.",
    )
    parser.add_argument(
        "--dataset-replay-output",
        type=Path,
        default=WORKSPACE / "output" / "phase2_gt_replay" / "report.json",
    )
    parser.add_argument("--dataset-replay-max-steps", type=int, default=0)
    parser.add_argument("--dataset-replay-hold-steps", type=int, default=12)
    parser.add_argument("--dataset-replay-settle-steps", type=int, default=60)
    parser.add_argument("--dataset-replay-no-gripper", action="store_true")
    parser.add_argument("--dataset-replay-no-cube-placement", action="store_true")
    parser.add_argument(
        "--dataset-replay-capture-images",
        action="store_true",
        help="Save camera frames synchronized to dataset replay steps.",
    )
    parser.add_argument(
        "--dataset-replay-image-output-dir",
        type=Path,
        default=WORKSPACE / "output" / "phase2_gt_replay" / "images",
    )
    parser.add_argument("--dataset-replay-jpeg-quality", type=int, default=92)
    parser.add_argument(
        "--dataset-replay-target-color",
        choices=("red", "yellow", "blue"),
        default="red",
    )
    parser.add_argument("--smoke-test", action="store_true")
    parser.add_argument("--smoke-plan", action="store_true")
    parser.add_argument("--smoke-home-cycle", action="store_true")
    parser.add_argument("--capture-camera-preview", action="store_true")
    parser.add_argument(
        "--camera-preview-dir",
        type=Path,
        default=DEFAULT_CAMERA_PREVIEW_DIR,
    )
    parser.add_argument(
        "--smoke-report",
        type=Path,
        default=WORKSPACE / "outputs" / "isaac_sim" / "a0509_control_smoke.json",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=0,
        help="0 keeps the GUI open; headless runs default to 120 steps.",
    )
    return parser.parse_args()


def _resolve_required(path: Path, label: str) -> Path:
    resolved = path.expanduser().resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"{label} does not exist: {resolved}")
    return resolved


def _stage_for_native_runtime(path: Path, label: str) -> Path:
    """Lula on Windows can terminate on non-ASCII native file paths."""
    try:
        str(path).encode("ascii")
        return path
    except UnicodeEncodeError:
        ASCII_RUNTIME_CONFIG_ROOT.mkdir(parents=True, exist_ok=True)
        staged = ASCII_RUNTIME_CONFIG_ROOT / path.name
        shutil.copy2(path, staged)
        print(f"A0509_CONTROL_STAGED_{label.upper()}={staged}", flush=True)
        return staged


def _save_camera_previews(cameras: dict, output_dir: Path) -> dict[str, str]:
    import numpy as np
    from PIL import Image, ImageDraw

    output_dir = output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    eye_names = {"primary": "left", "secondary": "right"}
    images: list[tuple[str, Image.Image]] = []
    output_paths: dict[str, str] = {}

    for name, camera in cameras.items():
        frame = camera.get_rgba()
        frame_array = None if frame is None else np.asarray(frame)
        if frame_array is None or frame_array.size == 0:
            raise RuntimeError(f"Camera {name} returned an empty preview frame")
        if np.issubdtype(frame_array.dtype, np.floating):
            frame_array = np.clip(frame_array * 255.0, 0.0, 255.0).astype(
                np.uint8
            )
        else:
            frame_array = frame_array.astype(np.uint8, copy=False)

        eye_name = eye_names.get(name, name)
        image = Image.fromarray(frame_array[:, :, :3], mode="RGB")
        image_path = output_dir / f"zed2i_{eye_name}.png"
        image.save(image_path)
        images.append((eye_name.title(), image))
        output_paths[eye_name] = str(image_path)

    if len(images) >= 2:
        header_height = 44
        gutter_width = 8
        canvas_width = sum(image.width for _, image in images) + gutter_width
        canvas_height = max(image.height for _, image in images) + header_height
        canvas = Image.new("RGB", (canvas_width, canvas_height), (20, 22, 24))
        draw = ImageDraw.Draw(canvas)
        x_offset = 0
        for label, image in images:
            draw.text((x_offset + 16, 14), f"ZED 2i {label}", fill=(245, 245, 245))
            canvas.paste(image, (x_offset, header_height))
            x_offset += image.width + gutter_width
        pair_path = output_dir / "zed2i_stereo_pair.png"
        canvas.save(pair_path)
        output_paths["stereo_pair"] = str(pair_path)

    return output_paths


def main() -> None:
    args = parse_args()
    if args.disable_secondary_camera:
        args.secondary_camera = ""
    print(f"A0509_CONTROL_ARGS={vars(args)}", flush=True)
    scene_path = _resolve_required(args.scene, "Scene")
    urdf_path = _resolve_required(args.urdf, "URDF")
    descriptor_source_path = _resolve_required(args.descriptor, "Robot descriptor")
    rrt_config_source_path = _resolve_required(args.rrt_config, "RRT config")
    descriptor_path = _stage_for_native_runtime(
        descriptor_source_path, "descriptor"
    )
    rrt_config_path = _stage_for_native_runtime(rrt_config_source_path, "rrt_config")
    if args.record_hz <= 0 or args.physics_hz <= 0 or args.render_hz <= 0:
        raise ValueError("Physics, render, and recording frequencies must be positive")
    if args.camera_preview_hz <= 0 or args.camera_preview_width < 64:
        raise ValueError("Camera preview rate must be positive and width must be >= 64")
    if not 0.1 <= args.motion_speed_scale <= 4.0:
        raise ValueError("Motion speed scale must be between 0.1 and 4.0")
    if args.auto_collect_episodes < 0:
        raise ValueError("Auto collection episode count cannot be negative")
    if args.grasp_dz_m <= 0.0:
        raise ValueError("Grasp dZ must be positive")
    if args.steamvr_on_start and not args.enable_steamvr:
        raise ValueError("--steamvr-on-start requires --enable-steamvr")
    if args.steamvr_scale <= 0.0:
        raise ValueError("--steamvr-scale must be positive")
    if not 0.0 <= args.auto_collect_corrective_fraction <= 1.0:
        raise ValueError("Corrective fraction must be between 0 and 1")
    if args.vla_validate_episodes < 0:
        raise ValueError("VLA validation episode count cannot be negative")
    if args.vla_video_fps < 1:
        raise ValueError("VLA validation video FPS must be positive")
    if not 1 <= args.vla_stagnation_policy_steps <= args.vla_max_policy_steps:
        raise ValueError(
            "VLA stagnation policy steps must be within max policy steps"
        )
    if args.vla_actions_per_inference < 1:
        raise ValueError("VLA actions per inference must be positive")
    if args.vla_video_frames_dir is not None and args.vla_validate_episodes < 1:
        raise ValueError(
            "--vla-video-frames-dir requires --vla-validate-episodes"
        )
    if args.dataset_replay_max_steps < 0:
        raise ValueError("Dataset replay max steps cannot be negative")
    if args.dataset_replay_hold_steps < 1:
        raise ValueError("Dataset replay hold steps must be positive")
    if args.dataset_replay_settle_steps < 0:
        raise ValueError("Dataset replay settle steps cannot be negative")
    if not 1 <= args.dataset_replay_jpeg_quality <= 100:
        raise ValueError("Dataset replay JPEG quality must be in [1, 100]")
    if args.dataset_replay_capture_images and not args.enable_camera:
        raise ValueError("--dataset-replay-capture-images requires --enable-camera")
    active_automatic_modes = sum(
        [
            bool(args.auto_start),
            bool(args.move_home_on_start),
            args.auto_collect_episodes > 0,
            args.vla_validate_episodes > 0,
            args.dataset_replay_episode is not None,
        ]
    )
    if active_automatic_modes > 1:
        raise ValueError(
            "--auto-start, --move-home-on-start, --auto-collect-episodes, "
            "--vla-validate-episodes, and --dataset-replay-episode are mutually exclusive"
        )
    if args.vla_validate_episodes > 0 and not args.enable_camera:
        raise ValueError("--vla-validate-episodes requires --enable-camera")
    if args.physics_only_between_renders and not args.headless:
        raise ValueError("--physics-only-between-renders requires --headless")

    scene_sha256_before = hashlib.sha256(scene_path.read_bytes()).hexdigest()

    from isaacsim import SimulationApp

    simulation_app = SimulationApp(
        {
            "headless": args.headless,
            "renderer": "RayTracedLighting",
            "open_usd": str(scene_path),
            "create_new_stage": False,
            "width": 1440,
            "height": 900,
        }
    )
    try:
        try:
            _run(
                args,
                simulation_app,
                scene_path,
                urdf_path,
                descriptor_path,
                rrt_config_path,
            )
        except BaseException:
            print("A0509_CONTROL_FATAL_EXCEPTION", flush=True)
            traceback.print_exc(file=sys.stdout)
            raise
    finally:
        scene_sha256_after = hashlib.sha256(scene_path.read_bytes()).hexdigest()
        scene_file_unchanged = scene_sha256_after == scene_sha256_before
        print(
            "A0509_CONTROL_SOURCE_FILE_CHECK "
            f"unchanged={scene_file_unchanged} sha256={scene_sha256_after} "
            f"path={scene_path}",
            flush=True,
        )
        simulation_app.close()


def _run(
    args: argparse.Namespace,
    simulation_app,
    scene_path: Path,
    urdf_path: Path,
    descriptor_path: Path,
    rrt_config_path: Path,
) -> None:
    sys.path.insert(0, str(CONTROL_ROOT))

    import carb
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from pxr import UsdGeom, UsdPhysics

    if args.uncapped_simulation:
        settings = carb.settings.get_settings()
        for path in (
            "/app/runLoops/main/rateLimitEnabled",
            "/app/runLoops/main/syncToPresent",
            "/app/runLoops/present/rateLimitEnabled",
            "/app/runLoops/rendering_0/rateLimitEnabled",
            "/app/runLoops/rendering_0/syncToPresent",
            "/app/runLoops/rendering_1/rateLimitEnabled",
            "/app/runLoops/rendering_1/syncToPresent",
            "/app/runLoopsGlobal/syncToPresent",
            "/app/vsync",
        ):
            settings.set_bool(path, False)
        print(
            "A0509_CONTROL_SIMULATION_RATE_LIMIT uncapped=true",
            flush=True,
        )

    enable_extension("isaacsim.util.debug_draw")
    simulation_app.update()

    from a0509_control.episode_recorder import EpisodeRecorder
    from a0509_control.automated_collection import CollectionConfig
    from a0509_control.dataset_gt_replay import (
        DatasetGTReplay,
        DatasetReplayConfig,
    )
    from a0509_control.isaac_runtime import (
        A0509CameraPreviewWindow,
        A0509ControlRuntime,
        A0509ControlWindow,
        print_smoke_report,
    )
    from a0509_control.lula_planner import A0509LulaPlanner
    from a0509_control.steamvr_tracker import (
        SteamVRTrackerConfig,
        SteamVRTrackerInput,
    )
    from a0509_control.vla_client import VLAInferenceClient
    from a0509_control.vla_validation import (
        VLAPolicyValidator,
        VLAValidationConfig,
    )

    stage = omni.usd.get_context().get_stage()
    root_layer = stage.GetRootLayer()
    opened_root_path = Path(root_layer.realPath).resolve()
    if opened_root_path != scene_path:
        raise RuntimeError(
            "Isaac opened a different root layer: "
            f"expected={scene_path}, actual={opened_root_path}"
        )
    root_text_before = root_layer.ExportToString()
    root_dirty_on_open = bool(root_layer.dirty)
    session_layer = stage.GetSessionLayer()
    stage.SetEditTarget(session_layer)
    robot_root_path = str(Path(args.robot_prim).parent).replace("\\", "/")
    robot_root_prim = stage.GetPrimAtPath(robot_root_path)
    if not robot_root_prim.IsValid():
        raise RuntimeError(f"Robot root prim is missing: {robot_root_path}")
    robot_root_xform = UsdGeom.Xformable(robot_root_prim)
    base_yaw_op = next(
        (
            op
            for op in robot_root_xform.GetOrderedXformOps()
            if str(op.GetOpName()) == "xformOp:rotateZ:baseYaw"
        ),
        None,
    )
    if base_yaw_op is None:
        base_yaw_op = robot_root_xform.AddRotateZOp(
            precision=UsdGeom.XformOp.PrecisionDouble,
            opSuffix="baseYaw",
        )
    base_yaw_op.Set(float(args.base_yaw_deg))
    print(
        "A0509_CONTROL_BASE_YAW "
        f"prim={robot_root_path} yaw_deg={float(args.base_yaw_deg)} "
        "source=session_layer",
        flush=True,
    )
    print(
        "A0509_CONTROL_ATTACH_ONLY "
        f"root_layer={opened_root_path} "
        f"edit_target={stage.GetEditTarget().GetLayer().identifier} "
        f"root_dirty_on_open={root_dirty_on_open}",
        flush=True,
    )
    target_cube_prims = {
        "red": args.cube_prim,
        "yellow": args.yellow_cube_prim,
        "blue": args.blue_cube_prim,
    }
    required_prims = [args.robot_prim, *target_cube_prims.values()]
    if args.enable_camera:
        required_prims.append(args.primary_camera)
        if args.secondary_camera:
            required_prims.append(args.secondary_camera)
    missing_prims = [path for path in required_prims if not stage.GetPrimAtPath(path).IsValid()]
    if missing_prims:
        raise RuntimeError(f"Required prims are missing from the custom USD: {missing_prims}")
    if args.camera_local_rotate_xyz_deg is not None:
        stage.SetEditTarget(session_layer)
        rotation = tuple(float(value) for value in args.camera_local_rotate_xyz_deg)
        camera_paths = [args.primary_camera]
        if args.secondary_camera:
            camera_paths.append(args.secondary_camera)
        for camera_path in camera_paths:
            camera_prim = stage.GetPrimAtPath(camera_path)
            if not camera_prim.IsValid():
                continue
            camera_xform = UsdGeom.Xformable(camera_prim)
            rotate_op = next(
                (
                    op
                    for op in camera_xform.GetOrderedXformOps()
                    if str(op.GetOpName()) == "xformOp:rotateXYZ"
                ),
                None,
            )
            if rotate_op is None:
                rotate_op = camera_xform.AddRotateXYZOp(
                    precision=UsdGeom.XformOp.PrecisionDouble
                )
            rotate_op.Set(rotation)
        print(
            "A0509_CONTROL_CAMERA_LOCAL_ROTATE_OVERRIDE "
            f"camera_paths={camera_paths} rotate_xyz_deg={rotation} "
            "source=session_layer",
            flush=True,
        )
    if args.camera_local_translate_m is not None:
        stage.SetEditTarget(session_layer)
        translation = tuple(float(value) for value in args.camera_local_translate_m)
        camera_paths = [args.primary_camera]
        if args.secondary_camera:
            camera_paths.append(args.secondary_camera)
        applied_translations = {}
        for camera_path in camera_paths:
            camera_prim = stage.GetPrimAtPath(camera_path)
            if not camera_prim.IsValid():
                continue
            camera_xform = UsdGeom.Xformable(camera_prim)
            translate_op = next(
                (
                    op
                    for op in camera_xform.GetOrderedXformOps()
                    if str(op.GetOpName()) == "xformOp:translate"
                ),
                None,
            )
            if translate_op is None:
                translate_op = camera_xform.AddTranslateOp(
                    precision=UsdGeom.XformOp.PrecisionDouble
                )
                current_translation = (0.0, 0.0, 0.0)
            else:
                current_translation = tuple(float(value) for value in translate_op.Get())
            if args.camera_local_translate_mode == "offset":
                next_translation = tuple(
                    current + delta
                    for current, delta in zip(current_translation, translation)
                )
            else:
                next_translation = translation
            translate_op.Set(next_translation)
            applied_translations[str(camera_path)] = next_translation
        print(
            "A0509_CONTROL_CAMERA_LOCAL_TRANSLATE_OVERRIDE "
            f"camera_paths={camera_paths} translate_m={translation} "
            f"mode={args.camera_local_translate_mode} "
            f"applied={applied_translations} source=session_layer",
            flush=True,
        )

    target_cube_layers = {}
    for color, prim_path in target_cube_prims.items():
        prim_stack = stage.GetPrimAtPath(prim_path).GetPrimStack()
        target_cube_layers[color] = [
            str(spec.layer.realPath or spec.layer.identifier) for spec in prim_stack
        ]
    strongest_cube_layers = {
        color: layers[0] if layers else None
        for color, layers in target_cube_layers.items()
    }
    target_cubes_same_authored_layer = (
        len(set(strongest_cube_layers.values())) == 1
    )
    print(
        "A0509_CONTROL_TARGET_CUBE_LAYERS "
        f"same={target_cubes_same_authored_layer} "
        f"strongest={strongest_cube_layers}",
        flush=True,
    )
    target_cube_labels = {
        "red": str(args.red_cube_label).strip().lower() or "red",
        "yellow": "yellow",
        "blue": "blue",
    }
    if args.red_cube_display_color is not None:
        red_cube_prim = stage.GetPrimAtPath(args.cube_prim)
        display_color = tuple(float(value) for value in args.red_cube_display_color)
        UsdGeom.Gprim(red_cube_prim).CreateDisplayColorAttr().Set(
            [display_color]
        )
        print(
            "A0509_CONTROL_RED_CUBE_DISPLAY_COLOR "
            f"prim={args.cube_prim} label={target_cube_labels['red']} "
            f"rgb={list(display_color)} source=session_layer",
            flush=True,
        )

    physics_scene_paths = [
        str(prim.GetPath())
        for prim in stage.Traverse()
        if prim.IsA(UsdPhysics.Scene)
    ]
    if not physics_scene_paths:
        stage.SetEditTarget(session_layer)
        physics_scene = UsdPhysics.Scene.Define(stage, "/physicsScene")
        physics_scene.CreateGravityDirectionAttr((0.0, 0.0, -1.0))
        physics_scene.CreateGravityMagnitudeAttr(9.81)
        physics_scene_paths = [str(physics_scene.GetPath())]
        print(
            "A0509_CONTROL_SESSION_PHYSICS_SCENE "
            "path=/physicsScene source_usda_modified=false",
            flush=True,
        )
    print(
        f"A0509_CONTROL_EXISTING_PHYSICS_SCENES={physics_scene_paths}",
        flush=True,
    )

    physics_dt = 1.0 / float(args.physics_hz)
    timeline = omni.timeline.get_timeline_interface()
    stage_clock = ExistingStageClock(timeline, physics_dt)
    robot = SingleArticulation(
        prim_path=args.robot_prim,
        name="a0509_attached_articulation",
        reset_xform_properties=False,
    )
    target_cubes = {
        color: SingleRigidPrim(
            prim_path,
            name=f"a0509_{color}_target_cube",
            reset_xform_properties=False,
        )
        for color, prim_path in target_cube_prims.items()
    }
    timeline.play()
    for _ in range(3):
        simulation_app.update()
    stage.SetEditTarget(session_layer)
    robot.initialize()
    for cube in target_cubes.values():
        cube.initialize()
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view

        set_camera_view(
            eye=np.array([3.0, 3.0, 2.5], dtype=np.float64),
            target=np.array([0.0, 0.0, 1.0], dtype=np.float64),
            camera_prim_path="/OmniverseKit_Persp",
        )
        print(
            "A0509_CONTROL_VIEW_READY camera=/OmniverseKit_Persp "
            "eye=[3.0,3.0,2.5] target=[0.0,0.0,1.0]",
            flush=True,
        )
    # Camera annotator graphs must be attached while the existing timeline is playing.
    print(f"A0509_CONTROL_ROBOT_READY dofs={robot.dof_names}", flush=True)

    expected_dofs = {
        *(f"joint_{index}" for index in range(1, 7)),
        "gripper_joint_1",
        "gripper_joint_2",
    }
    missing_dofs = expected_dofs.difference(robot.dof_names)
    if missing_dofs:
        raise RuntimeError(f"A0509 articulation is missing DOFs: {sorted(missing_dofs)}")

    camera_resolutions: dict[str, tuple[int, int]] = {}
    camera_calibration: dict[str, dict] = {}
    cameras = {}
    active_viewport = None

    if args.enable_camera:
        stage.SetEditTarget(session_layer)
        import omni.replicator.core as rep
        from isaacsim.sensors.camera import Camera
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Sdf, UsdGeom, UsdRender

        def camera_configuration(prim_path: str) -> tuple[tuple[int, int], dict]:
            camera_prim = stage.GetPrimAtPath(prim_path)
            usd_camera = UsdGeom.Camera(camera_prim)
            horizontal_aperture = float(usd_camera.GetHorizontalApertureAttr().Get())
            vertical_aperture = float(usd_camera.GetVerticalApertureAttr().Get())
            height = int(args.camera_height)
            if height <= 0:
                height = max(
                    1,
                    int(
                        round(
                            args.camera_width
                            * vertical_aperture
                            / horizontal_aperture
                        )
                    ),
                )
            resolution = (int(args.camera_width), height)
            calibration = {
                "prim_path": prim_path,
                "resolution": list(resolution),
                "focal_length": float(usd_camera.GetFocalLengthAttr().Get()),
                "horizontal_aperture": horizontal_aperture,
                "vertical_aperture": vertical_aperture,
                "clipping_range": list(usd_camera.GetClippingRangeAttr().Get()),
                "stereo_role": str(usd_camera.GetStereoRoleAttr().Get()),
                "cad_lens_center_mm": list(
                    camera_prim.GetAttribute("zed2i:cadLensCenterMm").Get()
                ),
                "mount_reference": str(
                    camera_prim.GetAttribute("zed2i:mountReference").Get()
                ),
            }
            return resolution, calibration

        primary_resolution, primary_calibration = camera_configuration(
            args.primary_camera
        )
        camera_resolutions["primary"] = primary_resolution
        camera_calibration["primary"] = primary_calibration
        active_viewport = get_active_viewport()
        cameras["primary"] = Camera(
            prim_path=args.primary_camera,
            frequency=float(args.record_hz),
            resolution=primary_resolution,
        )
        if args.secondary_camera and stage.GetPrimAtPath(
            args.secondary_camera
        ).IsValid():
            secondary_resolution, secondary_calibration = camera_configuration(
                args.secondary_camera
            )
            camera_resolutions["secondary"] = secondary_resolution
            camera_calibration["secondary"] = secondary_calibration
            cameras["secondary"] = Camera(
                prim_path=args.secondary_camera,
                frequency=float(args.record_hz),
                resolution=secondary_resolution,
            )
        for camera in cameras.values():
            stage.SetEditTarget(session_layer)
            camera.initialize()

        for name, camera in cameras.items():
            render_product = UsdRender.Product(
                stage.GetPrimAtPath(camera.get_render_product_path())
            )
            print(
                "A0509_CONTROL_RENDER_PRODUCT "
                f"name={name} path={camera.get_render_product_path()} "
                f"camera={[str(path) for path in render_product.GetCameraRel().GetTargets()]} "
                f"resolution={render_product.GetResolutionAttr().Get()} "
                f"vars={[str(path) for path in render_product.GetOrderedVarsRel().GetTargets()]}",
                flush=True,
            )

        render_settings_prim = stage.GetPrimAtPath(
            "/Render/OmniverseGlobalRenderSettings"
        )
        if render_settings_prim.IsValid() and render_settings_prim.IsA(
            UsdRender.Settings
        ):
            stage.SetEditTarget(session_layer)
            products_relation = UsdRender.Settings(render_settings_prim).GetProductsRel()
            product_targets = list(products_relation.GetTargets())
            for camera in cameras.values():
                render_product_path = camera.get_render_product_path()
                if render_product_path not in {str(path) for path in product_targets}:
                    product_targets.append(Sdf.Path(render_product_path))
            products_relation.SetTargets(product_targets)
            print(
                f"A0509_CONTROL_RENDER_PRODUCTS={[str(path) for path in product_targets]}",
                flush=True,
            )
        print(f"A0509_CONTROL_CAMERAS_READY names={list(cameras)}", flush=True)
    else:
        print("A0509_CONTROL_CAMERAS_DISABLED state_only_recording=true", flush=True)

    planner = A0509LulaPlanner(
        robot=robot,
        robot_description_path=descriptor_path,
        urdf_path=urdf_path,
        rrt_config_path=rrt_config_path,
        end_effector_frame=args.end_effector_frame,
        physics_dt=physics_dt,
        motion_speed_scale=args.motion_speed_scale,
    )
    print("A0509_CONTROL_PLANNER_READY", flush=True)
    recorder = EpisodeRecorder(args.output_root.expanduser().resolve())
    steamvr_input = None
    if args.enable_steamvr:
        steamvr_input = SteamVRTrackerInput(
            SteamVRTrackerConfig(
                serial=args.steamvr_tracker_serial,
                role=args.steamvr_device_role,
                axis_map=args.steamvr_axis_map,
                scale=args.steamvr_scale,
                position_offset_m=tuple(args.steamvr_position_offset),
                follow_orientation=not args.steamvr_no_orientation,
            )
        )
        print(
            "A0509_CONTROL_STEAMVR_CONFIG "
            f"serial={args.steamvr_tracker_serial} "
            f"role={args.steamvr_device_role} "
            f"axis_map={args.steamvr_axis_map} "
            f"scale={args.steamvr_scale:g} "
            f"follow_orientation={not args.steamvr_no_orientation}",
            flush=True,
        )
    runtime = A0509ControlRuntime(
        stage_clock=stage_clock,
        robot=robot,
        target_cubes=target_cubes,
        cameras=cameras,
        viewport_api=active_viewport,
        planner=planner,
        recorder=recorder,
        instruction=args.instruction,
        record_hz=args.record_hz,
        physics_hz=args.physics_hz,
        home_config_path=args.home_config,
        grasp_dz_m=args.grasp_dz_m,
        steamvr_input=steamvr_input,
        metadata={
            "dataset_format": "a0509_openvla_oft_continuous_transition_v2",
            "scene_usd": str(scene_path),
            "robot_prim": args.robot_prim,
            "cube_prim": args.cube_prim,
            "target_cube_prims": target_cube_prims,
            "target_cube_labels": target_cube_labels,
            "target_cube_authored_layers": target_cube_layers,
            "target_cubes_same_authored_layer": target_cubes_same_authored_layer,
            "end_effector_frame": args.end_effector_frame,
            "urdf": str(urdf_path),
            "robot_descriptor": str(descriptor_path),
            "rrt_config": str(rrt_config_path),
            "home_config": str(args.home_config.expanduser().resolve()),
            "default_motion_speed_scale": float(args.motion_speed_scale),
            "simulation_execution": {
                "physics_hz": float(args.physics_hz),
                "record_hz": float(args.record_hz),
                "app_render_hz": float(args.render_hz),
                "uncapped": bool(args.uncapped_simulation),
                "physics_only_between_renders": bool(
                    args.physics_only_between_renders
                ),
            },
            "image_collection_enabled": bool(args.enable_camera),
            "image_status": (
                "configured"
                if args.enable_camera
                else "not_recorded_no_camera_configured"
            ),
            "camera_resolutions": {
                name: list(resolution) for name, resolution in camera_resolutions.items()
            },
            "camera_calibration": camera_calibration,
            "camera_prims": (
                {
                    "primary": args.primary_camera,
                    "secondary": args.secondary_camera,
                }
                if args.enable_camera
                else {}
            ),
            "stereo_camera": (
                {
                    "model": "ZED 2i",
                    "nominal_baseline_m": 0.12,
                    "lens_model": "2.1mm pinhole approximation",
                    "hardware_aligned": True,
                    "mount_reference": (
                        "gripper_body_with_camera.dae/ZED2i_002"
                    ),
                    "factory_calibration_required": True,
                }
                if args.enable_camera
                else {}
            ),
            "joint_order": list(robot.dof_names),
            "arm_action_order": [f"joint_{index}" for index in range(1, 7)],
            "gripper_action_order": ["gripper_joint_1", "gripper_joint_2"],
            "steamvr_enabled": bool(args.enable_steamvr),
            "steamvr_config": (
                {
                    "serial": args.steamvr_tracker_serial,
                    "role": args.steamvr_device_role,
                    "axis_map": args.steamvr_axis_map,
                    "scale": float(args.steamvr_scale),
                    "position_offset_m": list(args.steamvr_position_offset),
                    "follow_orientation": not args.steamvr_no_orientation,
                }
                if args.enable_steamvr
                else {}
            ),
        },
    )
    print("A0509_CONTROL_RUNTIME_READY", flush=True)
    control_window = (
        None
        if args.headless
        else A0509ControlWindow(runtime)
    )
    camera_preview_window = (
        None
        if args.headless or not cameras
        else A0509CameraPreviewWindow(
            runtime,
            camera_preview_hz=args.camera_preview_hz,
            camera_preview_width=args.camera_preview_width,
        )
    )
    vla_validator = None
    dataset_replay = None

    try:
        settle_steps = max(
            0,
            int(round(max(0.0, args.scene_settle_seconds) / physics_dt)),
        )
        for _ in range(settle_steps):
            simulation_app.update()

        if cameras:
            print("A0509_CONTROL_CAMERA_WARMUP_START", flush=True)
            for _ in range(3):
                simulation_app.update()
            for _ in range(3):
                rep.orchestrator.step(
                    delta_time=0.0,
                    rt_subframes=2,
                    pause_timeline=False,
                )
                simulation_app.update()
            warmup_deadline = time.perf_counter() + max(
                0.0, args.camera_warmup_seconds
            )
            while time.perf_counter() < warmup_deadline:
                simulation_app.update()
                time.sleep(min(physics_dt, 1.0 / 60.0))
            print("A0509_CONTROL_CAMERA_WARMUP_DONE", flush=True)

        if args.capture_camera_preview:
            if not cameras:
                raise RuntimeError(
                    "--capture-camera-preview requires --enable-camera"
                )
            preview_paths = _save_camera_previews(
                cameras,
                args.camera_preview_dir,
            )
            print(
                f"A0509_CONTROL_CAMERA_PREVIEWS={preview_paths}",
                flush=True,
            )

        if args.smoke_test:
            smoke_report = runtime.smoke_report(include_plan=args.smoke_plan)
            if args.smoke_home_cycle:
                smoke_report["home_cycle"] = _run_home_smoke_cycle(
                    runtime,
                    robot,
                    simulation_app,
                )
            smoke_report_path = args.smoke_report.expanduser().resolve()
            smoke_report_path.parent.mkdir(parents=True, exist_ok=True)
            smoke_report_path.write_text(
                json.dumps(smoke_report, indent=2), encoding="utf-8"
            )
            print_smoke_report(smoke_report)

        if args.move_home_on_start:
            if not runtime.start_home_motion():
                raise RuntimeError(runtime.status_message)
            print(
                "A0509_CONTROL_HOME_STARTED "
                f"joint_targets_deg={np.rad2deg(runtime.home_joint_positions_rad).tolist()}",
                flush=True,
            )
        if args.auto_start:
            runtime.start_auto()
        if args.steamvr_on_start:
            runtime.set_manual_source("steamvr")
        if args.auto_collect_episodes > 0:
            started = runtime.start_automated_collection(
                CollectionConfig(
                    episode_count=args.auto_collect_episodes,
                    seed=args.auto_collect_seed,
                    corrective_fraction=args.auto_collect_corrective_fraction,
                    corrective_xy_min_m=args.auto_collect_corrective_xy_min_m,
                    corrective_xy_max_m=args.auto_collect_corrective_xy_max_m,
                corrective_height_m=args.auto_collect_corrective_height_m,
                trajectory_profile=args.auto_collect_trajectory_profile,
                gripper_action_mode=args.auto_collect_gripper_action_mode,
                setup_motion_speed_scale=(
                    args.auto_collect_setup_speed_scale
                ),
            )
            )
            if not started:
                raise RuntimeError(runtime.status_message)
        if args.vla_validate_episodes > 0:
            print("A0509_VLA_VALIDATION_CONFIGURING", flush=True)
            statistics_path = _resolve_required(
                args.vla_statistics,
                "VLA dataset statistics",
            )
            statistics = json.loads(statistics_path.read_text(encoding="utf-8"))
            dataset_statistics = statistics.get(
                "a0509_sim_cube_pick",
                statistics,
            )
            action_statistics = dataset_statistics["action"]
            proprio_statistics = dataset_statistics.get("proprio")
            vla_validator = VLAPolicyValidator(
                runtime=runtime,
                client=VLAInferenceClient(
                    args.vla_server_url,
                    expected_variant=args.vla_expected_variant,
                ),
                output_path=args.vla_validation_output,
                config=VLAValidationConfig(
                    episode_count=args.vla_validate_episodes,
                    seed=args.vla_validation_seed,
                    max_policy_steps=args.vla_max_policy_steps,
                    stagnation_policy_steps=args.vla_stagnation_policy_steps,
                    actions_per_inference=args.vla_actions_per_inference,
                    continuous_gripper=args.vla_continuous_gripper,
                    enable_geometry_gate=args.vla_enable_geometry_gate,
                    geometry_gate_xy_aligned_m=(
                        args.vla_geometry_gate_xy_aligned_m
                    ),
                    geometry_gate_descent_xy_m=(
                        args.vla_geometry_gate_descent_xy_m
                    ),
                    geometry_gate_max_xy_step_m=(
                        args.vla_geometry_gate_max_xy_step_m
                    ),
                    geometry_gate_min_xy_step_m=(
                        args.vla_geometry_gate_min_xy_step_m
                    ),
                    geometry_gate_max_descent_m=(
                        args.vla_geometry_gate_max_descent_m
                    ),
                    geometry_gate_close_xy_m=args.vla_geometry_gate_close_xy_m,
                    geometry_gate_close_z_m=args.vla_geometry_gate_close_z_m,
                    layout_manifest_path=args.vla_layout_manifest,
                    target_color=args.vla_target_color,
                    single_target_cube=args.vla_single_target_cube,
                    lock_ik_orientation=args.vla_lock_ik_orientation,
                    match_proprio_branch=args.vla_match_proprio_branch,
                    proprio_joint_offsets_rad=tuple(
                        args.vla_proprio_joint_offsets_rad
                    ),
                ),
                action_low=np.asarray(action_statistics["q01"], dtype=np.float64),
                action_high=np.asarray(action_statistics["q99"], dtype=np.float64),
                proprio_low=(
                    None
                    if proprio_statistics is None
                    else np.asarray(proprio_statistics["q01"], dtype=np.float64)
                ),
                proprio_high=(
                    None
                    if proprio_statistics is None
                    else np.asarray(proprio_statistics["q99"], dtype=np.float64)
                ),
                video_frames_dir=args.vla_video_frames_dir,
                video_fps=args.vla_video_fps,
                physics_hz=args.physics_hz,
            )
            vla_validator.start()
            print(
                "A0509_VLA_VALIDATION_STARTED="
                + json.dumps(
                    {
                        "episodes": args.vla_validate_episodes,
                        "seed": args.vla_validation_seed,
                        "server_url": args.vla_server_url,
                        "expected_variant": args.vla_expected_variant,
                        "output": str(
                            args.vla_validation_output.expanduser().resolve()
                        ),
                    }
                ),
                flush=True,
            )
        if args.dataset_replay_episode is not None:
            dataset_replay = DatasetGTReplay(
                runtime=runtime,
                config=DatasetReplayConfig(
                    episode_path=args.dataset_replay_episode.expanduser().resolve(),
                    output_path=args.dataset_replay_output.expanduser().resolve(),
                    max_steps=args.dataset_replay_max_steps,
                    hold_steps=args.dataset_replay_hold_steps,
                    settle_steps=args.dataset_replay_settle_steps,
                    publish_gripper=not args.dataset_replay_no_gripper,
                    place_target_cube=not args.dataset_replay_no_cube_placement,
                    target_cube_color=args.dataset_replay_target_color,
                    image_output_dir=(
                        args.dataset_replay_image_output_dir.expanduser().resolve()
                    ),
                    capture_images=args.dataset_replay_capture_images,
                    jpeg_quality=args.dataset_replay_jpeg_quality,
                ),
            )
            dataset_replay.start()

        manual_physics = None
        manual_render_stride = max(
            1,
            int(round(float(args.physics_hz) / float(args.render_hz))),
        )
        if args.physics_only_between_renders:
            import omni.physx

            manual_physics = omni.physx.get_physx_simulation_interface()
            stage_clock.enable_manual_time()
            carb.settings.get_settings().set_bool(
                "/app/player/playSimulations",
                False,
            )
            print(
                "A0509_CONTROL_PHYSICS_ONLY "
                f"enabled=true physics_hz={args.physics_hz:g} "
                f"render_hz={args.render_hz:g} "
                f"render_stride={manual_render_stride}",
                flush=True,
            )

        step_limit = args.steps
        if args.headless and step_limit == 0:
            if args.vla_validate_episodes > 0:
                step_limit = max(20000, args.vla_validate_episodes * 2000)
            elif args.auto_collect_episodes > 0:
                step_limit = 20000
            else:
                step_limit = 120
        completed_steps = 0
        while simulation_app.is_running() and (step_limit == 0 or completed_steps < step_limit):
            if vla_validator is not None:
                vla_validator.before_physics_step()
            if dataset_replay is not None:
                dataset_replay.before_physics_step()
            runtime.before_physics_step()
            if manual_physics is None:
                simulation_app.update()
            else:
                manual_physics.simulate(
                    physics_dt,
                    float(stage_clock.current_time),
                )
                manual_physics.fetch_results()
                stage_clock.advance()
            runtime.after_physics_step()
            if dataset_replay is not None:
                dataset_replay.after_physics_step()
            if vla_validator is not None:
                vla_validator.after_physics_step()
            if (
                manual_physics is not None
                and (completed_steps + 1) % manual_render_stride == 0
            ):
                simulation_app.update()
            if control_window is not None and completed_steps % 15 == 0:
                control_window.update()
            if camera_preview_window is not None and completed_steps % 15 == 0:
                camera_preview_window.update()
            completed_steps += 1
            if (
                args.headless
                and args.auto_start
                and runtime.phase in {"done", "failed"}
            ):
                break
            if (
                args.headless
                and args.auto_collect_episodes > 0
                and not runtime.collection_active
                and runtime.collection_phase in {"complete", "failed", "stopped"}
            ):
                break
            if (
                args.headless
                and vla_validator is not None
                and not vla_validator.active
                and vla_validator.status in {"complete", "failed", "stopped"}
            ):
                break
            if (
                args.headless
                and dataset_replay is not None
                and not dataset_replay.active
                and dataset_replay.status in {"complete", "failed", "stopped"}
            ):
                break
        if args.auto_collect_episodes > 0:
            print(
                "A0509_CONTROL_COLLECTION_REPORT="
                + json.dumps(runtime.collection_status, indent=2),
                flush=True,
            )
        if vla_validator is not None:
            print(
                "A0509_VLA_VALIDATION_REPORT="
                + json.dumps(vla_validator.report, indent=2),
                flush=True,
            )
        if dataset_replay is not None:
            print(
                "A0509_PHASE2_GT_REPLAY_DONE="
                + json.dumps(dataset_replay.report, indent=2),
                flush=True,
            )
    finally:
        if args.physics_only_between_renders:
            carb.settings.get_settings().set_bool(
                "/app/player/playSimulations",
                True,
            )
        if vla_validator is not None:
            vla_validator.close()
        if dataset_replay is not None:
            dataset_replay.close()
        runtime.close()
        if control_window is not None:
            control_window.close()
        if camera_preview_window is not None:
            camera_preview_window.close()
        if cameras:
            for camera in cameras.values():
                camera.pause()
                for annotator_name in list(camera._custom_annotators):
                    camera.detach_annotator(annotator_name)
            from omni.replicator.core.scripts.utils.viewport_manager import (
                destroy_hydra_textures,
            )

            destroy_hydra_textures()
            for camera in cameras.values():
                camera._render_product = None
            simulation_app.update()
        timeline.stop()
        root_text_runtime = root_layer.ExportToString()
        root_runtime_changed = root_text_runtime != root_text_before
        if root_runtime_changed:
            if not root_layer.ImportFromString(root_text_before):
                raise RuntimeError(
                    "Failed to restore the root layer after removing runtime-only USD specs"
                )
        root_text_after = root_layer.ExportToString()
        root_content_unchanged = root_text_after == root_text_before
        print(
            "A0509_CONTROL_ROOT_LAYER_CHECK "
            f"content_unchanged={root_content_unchanged} "
            f"runtime_changes_reverted={root_runtime_changed and root_content_unchanged} "
            f"dirty_on_open={root_dirty_on_open} dirty_on_close={root_layer.dirty} "
            f"root_layer={root_layer.realPath}",
            flush=True,
        )
        if not root_content_unchanged:
            import difflib

            root_diff = "".join(
                difflib.unified_diff(
                    root_text_before.splitlines(keepends=True),
                    root_text_after.splitlines(keepends=True),
                    fromfile="root_before",
                    tofile="root_after",
                )
            )
            print(f"A0509_CONTROL_ROOT_LAYER_DIFF\n{root_diff}", flush=True)
            raise RuntimeError(
                "The root layer content changed in memory; refusing to treat this run as attach-only"
            )


def _run_home_smoke_cycle(runtime, robot, simulation_app) -> dict:
    import json

    import numpy as np

    home_positions = np.asarray(
        runtime.home_joint_positions_rad, dtype=np.float64
    ).copy()
    displaced_positions = home_positions.copy()
    properties = robot.dof_properties
    displacement_joint = None
    displacement_rad = None
    for local_index, dof_index in enumerate(runtime.arm_indices):
        lower = float(properties[dof_index]["lower"])
        upper = float(properties[dof_index]["upper"])
        for candidate in (np.deg2rad(5.0), np.deg2rad(-5.0)):
            proposed = home_positions[local_index] + candidate
            if (
                (not np.isfinite(lower) or proposed >= lower)
                and (not np.isfinite(upper) or proposed <= upper)
            ):
                displacement_joint = local_index
                displacement_rad = float(candidate)
                displaced_positions[local_index] = proposed
                break
        if displacement_joint is not None:
            break
    if displacement_joint is None or displacement_rad is None:
        raise RuntimeError("No arm joint has enough range for the Home smoke cycle")

    arm_indices = np.asarray(runtime.arm_indices, dtype=np.int64)
    robot.set_joint_positions(displaced_positions, joint_indices=arm_indices)
    robot.set_joint_velocities(
        np.zeros_like(displaced_positions), joint_indices=arm_indices
    )
    runtime.sync_manual_targets_from_robot()
    runtime.before_physics_step()
    simulation_app.update()
    runtime.after_physics_step()

    before_positions = np.asarray(
        robot.get_joint_positions(runtime.arm_indices), dtype=np.float64
    )
    if not runtime.start_home_motion():
        raise RuntimeError(f"Home smoke cycle rejected: {runtime.status_message}")

    completed_steps = 0
    for completed_steps in range(1, 5001):
        runtime.before_physics_step()
        simulation_app.update()
        runtime.after_physics_step()
        if runtime.mode == "manual" and runtime.phase in {"done", "failed"}:
            break

    final_positions = np.asarray(
        robot.get_joint_positions(runtime.arm_indices), dtype=np.float64
    )
    final_error = np.abs(final_positions - home_positions)
    success = runtime.phase == "done" and float(np.max(final_error)) < np.deg2rad(0.5)
    report = {
        "success": bool(success),
        "displaced_joint": runtime.ARM_JOINT_NAMES[displacement_joint],
        "displacement_deg": float(np.rad2deg(displacement_rad)),
        "error_before_deg": np.rad2deg(
            np.abs(before_positions - home_positions)
        ).tolist(),
        "final_error_deg": np.rad2deg(final_error).tolist(),
        "completed_steps": completed_steps,
        "final_phase": runtime.phase,
        "planner": runtime.last_plan_stats,
    }
    print(f"A0509_CONTROL_HOME_SMOKE={json.dumps(report)}", flush=True)
    if not success:
        raise RuntimeError(f"Home smoke cycle failed: {report}")
    return report


if __name__ == "__main__":
    main()

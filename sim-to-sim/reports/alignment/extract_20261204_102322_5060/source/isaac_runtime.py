from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import omni.kit.app
import omni.ui as ui
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles
from isaacsim.core.utils.types import ArticulationAction

from .automated_collection import (
    CollectionConfig,
    DEFAULT_WORKSPACE_X_MAX_M,
    DEFAULT_WORKSPACE_X_MIN_M,
    DEFAULT_WORKSPACE_Y_MAX_M,
    DEFAULT_WORKSPACE_Y_MIN_M,
    TABLE_SURFACE_Z_M,
    balanced_target_schedule,
    corrective_episode_schedule,
    layout_has_minimum_spacing,
    sample_corrective_start_pose,
    sample_cube_layout,
)
from .episode_recorder import EpisodeRecorder, quaternion_delta_rotvec
from .home_pose import HomePose, load_home_pose, save_home_pose
from .lula_planner import A0509LulaPlanner
from .steamvr_tracker import SteamVRTrackerInput


class A0509ControlRuntime:
    ARM_JOINT_NAMES = [f"joint_{index}" for index in range(1, 7)]
    GRIPPER_JOINT_NAMES = ["gripper_joint_1", "gripper_joint_2"]

    def __init__(
        self,
        stage_clock,
        robot,
        target_cubes: Mapping[str, Any],
        cameras: Mapping[str, Any],
        viewport_api,
        planner: A0509LulaPlanner,
        recorder: EpisodeRecorder,
        instruction: str,
        record_hz: float,
        physics_hz: float,
        home_config_path: Path,
        metadata: Mapping[str, Any],
        grasp_dz_m: float = 0.2644,
        steamvr_input: SteamVRTrackerInput | None = None,
    ) -> None:
        self.stage_clock = stage_clock
        self.robot = robot
        self.target_cubes = {
            str(color).strip().lower(): cube
            for color, cube in target_cubes.items()
        }
        missing_target_colors = {"red", "yellow", "blue"}.difference(
            self.target_cubes
        )
        if missing_target_colors:
            raise ValueError(
                "Missing target cubes: "
                + ", ".join(sorted(missing_target_colors))
            )
        self.target_cube_color = "red"
        self.cube = self.target_cubes[self.target_cube_color]
        self.cameras = dict(cameras)
        self.viewport_api = viewport_api
        self.planner = planner
        self.recorder = recorder
        self.instruction = instruction
        self.metadata = dict(metadata)
        self.target_cube_labels = {
            str(color).strip().lower(): str(label).strip().lower()
            for color, label in self.metadata.get("target_cube_labels", {}).items()
            if str(color).strip() and str(label).strip()
        }
        self.metadata["target_cube_color"] = self.target_cube_color
        self.metadata["target_cube_prim"] = self.target_cube_prim_path
        self.steamvr_input = steamvr_input

        self.arm_indices = [robot.get_dof_index(name) for name in self.ARM_JOINT_NAMES]
        self.gripper_indices = [
            robot.get_dof_index(name) for name in self.GRIPPER_JOINT_NAMES
        ]
        self.physics_hz = float(physics_hz)
        self.record_stride = max(1, int(round(float(physics_hz) / float(record_hz))))

        ee_position, ee_quaternion = self.planner.get_end_effector_pose()
        self.joint_target_rad = np.asarray(
            robot.get_joint_positions(self.arm_indices), dtype=np.float64
        )
        self.cartesian_target_position_m = ee_position.copy()
        self.cartesian_target_rpy_deg = quat_to_euler_angles(
            ee_quaternion, degrees=True
        )
        self.manual_gripper_closedness = self._read_gripper_closedness()
        self.home_config_path = Path(home_config_path).expanduser().resolve()
        self.home_joint_positions_rad = self.joint_target_rad.copy()
        self.home_gripper_closedness = self.manual_gripper_closedness
        home_status = self._initialize_home_pose()

        if grasp_dz_m <= 0.0:
            raise ValueError("grasp_dz_m must be positive")
        # The finger collision meshes center near local y=0.03 m, z=0.207 m.
        self.auto_position_offset_m = np.array(
            [0.0, 0.03, float(grasp_dz_m)],
            dtype=np.float64,
        )
        self.metadata["grasp_position_offset_m"] = (
            self.auto_position_offset_m.tolist()
        )
        self.auto_rpy_offset_deg = np.array([180.0, 0.0, 0.0], dtype=np.float64)
        self.pregrasp_height_m = 0.15
        self.lift_height_m = 0.20
        self.cube_dimensions_m = self._measure_cube_dimensions_m()
        self.max_gripper_opening_m = self._max_gripper_opening_m()

        self.mode = "manual"
        self.manual_source = "joint"
        self.phase = "idle"
        self.status_message = home_status
        self.last_ik_success: bool | None = None
        self.last_plan_stats: dict[str, Any] | None = None

        self._step_index = 0
        self._last_cartesian_request: tuple[float, ...] | None = None
        self._cached_cartesian_action: ArticulationAction | None = None
        self._motion_actions: deque = deque()
        self._settle_steps = 0
        self._phase_timer = 0
        self._home_motion_speed_scale_override: float | None = None
        self._auto_targets: dict[str, dict[str, np.ndarray]] = {}
        self._auto_initial_cube_position_m: np.ndarray | None = None
        self._active_target_name: str | None = None
        self._commanded_joint_target: list[float] | None = None
        self._gripper_command = self.manual_gripper_closedness
        self._active_trajectory_profile = "continuous_approach"
        self._active_gripper_action_mode = "continuous"
        self._gripper_open_duration_s = 0.6
        self._gripper_close_duration_s = 0.6
        self._gripper_close_increment = 1.0 / max(
            1.0,
            self._gripper_close_duration_s * self.physics_hz,
        )
        self._gripper_close_hold_steps = 3
        self._record_next_step_index: int | None = None
        self._pending_auto_episode_metadata: dict[str, Any] | None = None
        self._pending_viewport_captures: deque = deque(maxlen=64)

        self.last_auto_success: bool | None = None
        self.last_auto_reason: str | None = None
        self.last_auto_cube_lift_m: float | None = None

        self._cube_spawn_positions_m: dict[str, np.ndarray] = {}
        self._cube_spawn_quaternions_wxyz: dict[str, np.ndarray] = {}
        for color, cube in self.target_cubes.items():
            position, quaternion = cube.get_world_pose()
            self._cube_spawn_positions_m[color] = np.asarray(
                position, dtype=np.float64
            ).copy()
            self._cube_spawn_quaternions_wxyz[color] = np.asarray(
                quaternion, dtype=np.float64
            ).copy()

        self.collection_active = False
        self.collection_phase = "idle"
        self.collection_config: CollectionConfig | None = None
        self.collection_run_id: str | None = None
        self.collection_manifest_path: Path | None = None
        self.collection_requested = 0
        self.collection_completed = 0
        self.collection_successes = 0
        self.collection_failures = 0
        self.collection_layout_rejections = 0
        self.collection_home_reset_fallbacks = 0
        self.collection_current_index = -1
        self.collection_results: list[dict[str, Any]] = []
        self._collection_rng: np.random.Generator | None = None
        self._collection_target_schedule: list[str] = []
        self._collection_corrective_schedule: list[bool] = []
        self._collection_layout: dict[str, np.ndarray] | None = None
        self._collection_settled_layout: dict[str, np.ndarray] | None = None
        self._collection_demonstration_type = "nominal"
        self._collection_corrective_start_pose: dict[str, np.ndarray] | None = None
        self._collection_timer = 0
        self._collection_layout_attempt = 0
        self._collection_terminal_reason = ""

    @property
    def auto_active(self) -> bool:
        return self.mode == "auto" and self.phase not in {"idle", "done", "failed"}

    @property
    def home_active(self) -> bool:
        return self.mode == "home" and self.phase not in {"idle", "done", "failed"}

    @property
    def motion_speed_scale(self) -> float:
        return float(self.planner.motion_speed_scale)

    @property
    def collection_status(self) -> dict[str, Any]:
        return {
            "active": self.collection_active,
            "phase": self.collection_phase,
            "run_id": self.collection_run_id,
            "manifest_path": (
                None
                if self.collection_manifest_path is None
                else str(self.collection_manifest_path)
            ),
            "requested": self.collection_requested,
            "completed": self.collection_completed,
            "successes": self.collection_successes,
            "failures": self.collection_failures,
            "layout_rejections": self.collection_layout_rejections,
            "current_episode_number": (
                self.collection_current_index + 1
                if self.collection_current_index >= 0
                else 0
            ),
            "current_target_color": (
                self.target_cube_color if self.collection_active else None
            ),
            "terminal_reason": self._collection_terminal_reason,
        }

    def set_motion_speed_scale(self, scale: float) -> None:
        applied = self.planner.set_motion_speed_scale(scale)
        self.status_message = (
            f"Motion speed set to {applied:.2f}x (next trajectory)"
        )

    def set_manual_mode(self) -> None:
        if self.collection_active:
            self.status_message = (
                "Stop automated collection before switching to manual control"
            )
            return
        if self.auto_active:
            self.abort_auto("switched_to_manual")
        if self.home_active:
            self._motion_actions.clear()
        self.mode = "manual"
        self.phase = "idle"
        self.sync_manual_targets_from_robot()
        self.status_message = "Manual control"

    def set_manual_source(self, source: str) -> None:
        if self.collection_active:
            self.status_message = (
                "Stop automated collection before changing manual controls"
            )
            return
        if source not in {"joint", "cartesian", "steamvr"}:
            raise ValueError(f"Unknown manual source: {source}")
        self.manual_source = source
        self.sync_manual_targets_from_robot()
        if source == "steamvr":
            if self.steamvr_input is None:
                self.manual_source = "cartesian"
                self.status_message = "SteamVR input is not configured"
                return
            self.steamvr_input.clear_zero()
            self.status_message = "Manual SteamVR control; zero will be captured"
        else:
            self.status_message = f"Manual {source} control"

    def zero_steamvr_tracker(self) -> bool:
        if self.steamvr_input is None:
            self.status_message = "SteamVR input is not configured"
            return False
        try:
            position, quaternion = self.planner.get_end_effector_pose()
            pose = self.steamvr_input.set_zero(position, quaternion)
        except Exception as error:
            self.status_message = f"SteamVR zero failed: {error}"
            return False
        self.status_message = (
            "SteamVR zero captured "
            f"device={pose.device_index} serial={pose.serial or 'unknown'}"
        )
        return True

    def sync_manual_targets_from_robot(self) -> None:
        self.joint_target_rad = np.asarray(
            self.robot.get_joint_positions(self.arm_indices), dtype=np.float64
        )
        position, quaternion = self.planner.get_end_effector_pose()
        self.cartesian_target_position_m = position
        self.cartesian_target_rpy_deg = quat_to_euler_angles(
            quaternion, degrees=True
        )
        self.manual_gripper_closedness = self._read_gripper_closedness()
        self._last_cartesian_request = None
        self._cached_cartesian_action = None

    def _initialize_home_pose(self) -> str:
        try:
            stored_pose = load_home_pose(
                self.home_config_path,
                self.ARM_JOINT_NAMES,
            )
        except Exception as error:
            return f"Invalid Home config; using startup pose: {error}"

        if stored_pose is None:
            startup_pose = HomePose.create(
                self.ARM_JOINT_NAMES,
                self.home_joint_positions_rad,
                self.home_gripper_closedness,
            )
            save_home_pose(self.home_config_path, startup_pose)
            return "Startup pose saved as Home"

        self.home_joint_positions_rad = np.asarray(
            stored_pose.joint_positions_rad, dtype=np.float64
        )
        self.home_gripper_closedness = stored_pose.gripper_closedness
        return f"Home pose loaded from {self.home_config_path.name}"

    def _validated_home_joint_positions(self) -> np.ndarray:
        positions = np.asarray(self.home_joint_positions_rad, dtype=np.float64)
        if positions.shape != (len(self.arm_indices),):
            raise ValueError(
                f"expected {len(self.arm_indices)} arm joints, got {positions.shape}"
            )
        if not np.all(np.isfinite(positions)):
            raise ValueError("joint positions must be finite")
        if not np.isfinite(self.home_gripper_closedness) or not (
            0.0 <= self.home_gripper_closedness <= 1.0
        ):
            raise ValueError("gripper closedness must be between 0 and 1")

        properties = self.robot.dof_properties
        for name, dof_index, value in zip(
            self.ARM_JOINT_NAMES,
            self.arm_indices,
            positions,
        ):
            lower = float(properties[dof_index]["lower"])
            upper = float(properties[dof_index]["upper"])
            if np.isfinite(lower) and value < lower - 1e-6:
                raise ValueError(f"{name} is below its lower limit")
            if np.isfinite(upper) and value > upper + 1e-6:
                raise ValueError(f"{name} is above its upper limit")
        return positions.copy()

    def set_home_from_current(self) -> bool:
        if self.collection_active or self.auto_active or self.home_active:
            self.status_message = "Stop the active motion before setting Home"
            return False
        self.home_joint_positions_rad = np.asarray(
            self.robot.get_joint_positions(self.arm_indices), dtype=np.float64
        )
        self.home_gripper_closedness = self._read_gripper_closedness()
        return self.save_home_configuration("Current pose saved as Home")

    def save_home_configuration(self, success_message: str = "Home pose saved") -> bool:
        try:
            positions = self._validated_home_joint_positions()
            pose = HomePose.create(
                self.ARM_JOINT_NAMES,
                positions,
                self.home_gripper_closedness,
            )
            save_home_pose(self.home_config_path, pose)
        except Exception as error:
            self.status_message = f"Home save failed: {error}"
            return False
        self.home_joint_positions_rad = positions
        self.home_gripper_closedness = pose.gripper_closedness
        self.status_message = success_message
        return True

    def start_home_motion(
        self,
        collection_managed: bool = False,
        setup_motion_speed_scale: float | None = None,
    ) -> bool:
        if self.collection_active and not collection_managed:
            self.status_message = (
                "Stop automated collection before moving Home manually"
            )
            return False
        if self.home_active:
            return False
        if self.auto_active:
            self.abort_auto("home_requested")
        if self.recorder.is_recording:
            self.stop_recording(success=False, reason="home_requested")
        try:
            self.home_joint_positions_rad = self._validated_home_joint_positions()
            if setup_motion_speed_scale is not None:
                setup_motion_speed_scale = float(setup_motion_speed_scale)
                if (
                    not np.isfinite(setup_motion_speed_scale)
                    or not 0.1 <= setup_motion_speed_scale <= 4.0
                ):
                    raise ValueError(
                        "setup_motion_speed_scale must be between 0.1 and 4.0"
                    )
        except Exception as error:
            self.status_message = f"Home start rejected: {error}"
            return False

        self.mode = "home"
        self.phase = "plan_home"
        self._home_motion_speed_scale_override = setup_motion_speed_scale
        self._motion_actions.clear()
        self._active_target_name = None
        self._gripper_command = float(self.home_gripper_closedness)
        self.status_message = "Planning collision-aware path to Home"
        return True

    def open_gripper(self) -> None:
        if self.collection_active:
            self.status_message = (
                "Stop automated collection before manual gripper control"
            )
            return
        if self.auto_active:
            self.abort_auto("open_gripper_requested")
        if self.home_active:
            self._motion_actions.clear()
        self.mode = "manual"
        self.phase = "idle"
        self.sync_manual_targets_from_robot()
        self.manual_gripper_closedness = 0.0
        self._gripper_command = 0.0
        self.status_message = "Gripper opening"

    def set_recording_output_root(self, raw_path: str) -> bool:
        if self.collection_active:
            self.status_message = (
                "Stop automated collection before changing the recording path"
            )
            return False
        path_text = str(raw_path).strip()
        if not path_text:
            self.status_message = "Recording path cannot be empty"
            return False
        try:
            resolved = self.recorder.set_output_root(Path(path_text))
        except Exception as error:
            self.status_message = f"Recording path rejected: {error}"
            return False
        self.metadata["recording_output_root"] = str(resolved)
        self.status_message = f"Recording path set: {resolved}"
        return True

    def set_language_instruction(self, raw_instruction: str) -> bool:
        if self.collection_active:
            self.status_message = (
                "Stop automated collection before changing the instruction"
            )
            return False
        instruction = str(raw_instruction).strip()
        if not instruction:
            self.status_message = "Language instruction cannot be empty"
            return False
        if self.recorder.is_recording:
            self.status_message = (
                "Stop the active recording before changing the instruction"
            )
            return False
        self.instruction = instruction
        self.metadata["language_instruction"] = instruction
        self.status_message = f'Instruction set: "{instruction}"'
        return True

    @property
    def target_cube_prim_path(self) -> str:
        configured_paths = self.metadata.get("target_cube_prims", {})
        return str(
            configured_paths.get(self.target_cube_color)
            or getattr(self.cube, "prim_path", "")
        )

    def select_target_cube(self, color: str) -> bool:
        normalized_color = str(color).strip().lower()
        if normalized_color not in self.target_cubes:
            self.status_message = f"Unknown target cube color: {color}"
            return False
        if (
            self.collection_active
            or self.auto_active
            or self.recorder.is_recording
        ):
            self.status_message = (
                "Stop automated collection, automatic control, and recording "
                "before changing the target cube"
            )
            return False

        self._apply_target_cube_selection(normalized_color)
        return True

    def _apply_target_cube_selection(self, normalized_color: str) -> None:
        self.target_cube_color = normalized_color
        self.cube = self.target_cubes[normalized_color]
        self.cube_dimensions_m = self._measure_cube_dimensions_m()
        self._auto_targets = {}
        self._auto_initial_cube_position_m = None
        self.metadata["cube_prim"] = self.target_cube_prim_path
        self.metadata["target_cube_color"] = normalized_color
        self.metadata["target_cube_prim"] = self.target_cube_prim_path

        target_label = self.target_cube_labels.get(
            normalized_color,
            normalized_color,
        )
        instruction = f"Pick up the {target_label} cube."
        self.instruction = instruction
        self.metadata["language_instruction"] = instruction
        self.status_message = (
            f"Target cube: {target_label.upper()} | "
            f'Instruction: "{instruction}"'
        )

    def extract_cube_grasp_targets(self) -> dict[str, dict[str, np.ndarray]]:
        cube_position, cube_quaternion = self.cube.get_world_pose()
        cube_position = np.asarray(cube_position, dtype=np.float64)
        cube_rpy_deg = quat_to_euler_angles(cube_quaternion, degrees=True)

        grasp_position = cube_position + self.auto_position_offset_m
        grasp_rpy_deg = cube_rpy_deg + self.auto_rpy_offset_deg
        grasp_quaternion = euler_angles_to_quat(grasp_rpy_deg, degrees=True)
        pregrasp_position = grasp_position + np.array(
            [0.0, 0.0, self.pregrasp_height_m]
        )
        lift_position = grasp_position + np.array([0.0, 0.0, self.lift_height_m])

        return {
            "pregrasp": {
                "position_m": pregrasp_position,
                "quaternion_wxyz": grasp_quaternion.copy(),
                "rpy_deg": grasp_rpy_deg.copy(),
            },
            "grasp": {
                "position_m": grasp_position,
                "quaternion_wxyz": grasp_quaternion.copy(),
                "rpy_deg": grasp_rpy_deg.copy(),
            },
            "lift": {
                "position_m": lift_position,
                "quaternion_wxyz": grasp_quaternion.copy(),
                "rpy_deg": grasp_rpy_deg.copy(),
            },
        }

    def validate_auto_targets(self) -> dict[str, bool]:
        targets = self.extract_cube_grasp_targets()
        results: dict[str, bool] = {}
        for name, target in targets.items():
            result = self.planner.compute_ik(
                target["position_m"], target["quaternion_wxyz"]
            )
            results[name] = result.success
        self.last_ik_success = all(results.values())
        return results

    def start_auto(self, collection_managed: bool = False) -> bool:
        if self.collection_active and not collection_managed:
            self.status_message = (
                "Stop automated collection before starting a manual auto episode"
            )
            return False
        if self.auto_active:
            return False
        if self.recorder.is_recording:
            self.stop_recording(success=False, reason="replaced_by_auto_episode")

        self.last_auto_success = None
        self.last_auto_reason = None
        self.last_auto_cube_lift_m = None
        cube_width = self._cube_grasp_width_m()
        if (
            cube_width is not None
            and cube_width > self.max_gripper_opening_m + 0.002
        ):
            self.mode = "manual"
            self.phase = "failed"
            self.status_message = (
                "Auto start rejected: cube width "
                f"{cube_width:.3f} m exceeds gripper opening "
                f"{self.max_gripper_opening_m:.3f} m"
            )
            self.last_auto_success = False
            self.last_auto_reason = "cube_exceeds_gripper_opening"
            return False

        self._auto_targets = self.extract_cube_grasp_targets()
        self._auto_initial_cube_position_m = np.asarray(
            self.cube.get_world_pose()[0], dtype=np.float64
        )
        ik_results = self.validate_auto_targets()
        if not all(ik_results.values()):
            failed = ", ".join(name for name, ok in ik_results.items() if not ok)
            self.status_message = f"Auto start rejected: IK failed at {failed}"
            self.phase = "failed"
            self.last_auto_success = False
            self.last_auto_reason = f"ik_failed_at_{failed.replace(', ', '_')}"
            return False

        collection_config = self.collection_config if collection_managed else None
        self._active_trajectory_profile = (
            collection_config.trajectory_profile
            if collection_config is not None
            else "continuous_approach"
        )
        self._active_gripper_action_mode = (
            collection_config.gripper_action_mode
            if collection_config is not None
            else "continuous"
        )
        trajectory_profile = (
            "phased_rrt_pregrasp_plus_linear_grasp_v1"
            if self._active_trajectory_profile == "phased"
            else "continuous_rrt_pregrasp_plus_linear_grasp_v2"
        )
        gripper_action_type = (
            "continuous_closedness_target"
            if self._active_gripper_action_mode == "continuous"
            else "binary_closedness_target"
        )
        self._pending_auto_episode_metadata = {
            **self.metadata,
            "mode": f"automatic_{self.target_cube_color}_cube_pick",
            "demonstration_type": self._collection_demonstration_type,
            "motion_speed_scale": self.motion_speed_scale,
            "motion_limit_scale_mode": "linear_velocity_acceleration_jerk",
            "language_instruction": self.instruction,
            "target_cube_color": self.target_cube_color,
            "target_cube_prim": self.target_cube_prim_path,
            "recording_output_root": str(self.recorder.output_root),
            "target_poses": self._auto_targets,
            "record_frequency_hz": 1.0
            / (
                self.record_stride
                * float(self.stage_clock.get_physics_dt())
            ),
            "trajectory_profile": trajectory_profile,
            "gripper_action_type": gripper_action_type,
            "gripper_open_duration_s": self._gripper_open_duration_s,
            "gripper_close_duration_s": self._gripper_close_duration_s,
        }
        self.mode = "auto"
        if self._active_trajectory_profile == "phased":
            self.phase = "opening_gripper"
            self._phase_timer = max(
                1,
                int(round(self._gripper_open_duration_s * self.physics_hz)),
            )
            self._gripper_command = self._read_gripper_closedness()
            try:
                self._start_auto_recording()
            except Exception as error:
                self.mode = "manual"
                self.phase = "failed"
                self.last_auto_success = False
                self.last_auto_reason = f"recording_start_failed: {error}"
                self.status_message = f"Auto recording failed: {error}"
                return False
        elif self._read_gripper_closedness() <= 0.02:
            self.phase = "plan_approach"
            self._phase_timer = 0
        else:
            self.phase = "preparing_gripper"
            self._phase_timer = max(30, int(round(self.physics_hz)))
        self._motion_actions.clear()
        self._settle_steps = 0
        self._active_target_name = None
        if self._active_trajectory_profile != "phased":
            self._gripper_command = 0.0
        self.status_message = (
            "Auto pick using phased planner with continuous gripper"
            if self._active_trajectory_profile == "phased"
            else "Auto pick preparing continuous approach; recording starts with motion"
        )
        return True

    def abort_auto(self, reason: str = "user_abort") -> None:
        self._motion_actions.clear()
        self._pending_auto_episode_metadata = None
        self.phase = "failed"
        self.status_message = f"Auto pick stopped: {reason}"
        self.last_auto_success = False
        self.last_auto_reason = str(reason)
        self.last_auto_cube_lift_m = None
        self.stop_recording(success=False, reason=reason)
        self.mode = "manual"

    def stop_control(self) -> None:
        if self.collection_active:
            self.stop_automated_collection("user_stop")
            return
        if self.auto_active:
            self.abort_auto("user_abort")
            return
        if self.home_active:
            self._motion_actions.clear()
            self.mode = "manual"
            self.phase = "idle"
            self.sync_manual_targets_from_robot()
            self.status_message = "Home motion stopped"
            return
        if self.recorder.is_recording:
            self.stop_recording(success=True, reason="user_stop")
        self.mode = "manual"
        self.phase = "idle"
        self.status_message = "Stopped"

    def start_manual_recording(self) -> bool:
        if self.collection_active:
            self.status_message = (
                "Stop automated collection before manual recording"
            )
            return False
        if self.recorder.is_recording:
            return False
        episode_dir = self.recorder.start(
            {
                **self.metadata,
                "mode": f"manual_{self.manual_source}",
                "motion_speed_scale": self.motion_speed_scale,
                "motion_limit_scale_mode": (
                    "linear_velocity_acceleration_jerk"
                ),
                "language_instruction": self.instruction,
                "target_cube_color": self.target_cube_color,
                "target_cube_prim": self.target_cube_prim_path,
                "recording_output_root": str(self.recorder.output_root),
                "record_frequency_hz": 1.0
                / (
                    self.record_stride
                    * float(self.stage_clock.get_physics_dt())
                ),
            },
            "manual_control",
        )
        self._start_recording_schedule(capture_initial=True)
        self.status_message = f"Manual recording: {episode_dir.name}"
        return True

    def stop_recording(self, success: bool = True, reason: str = "user_stop") -> None:
        if self.recorder.is_recording:
            if self.cameras:
                try:
                    import omni.renderer_capture

                    omni.renderer_capture.acquire_renderer_capture_interface().wait_async_capture()
                except Exception:
                    pass
            self.recorder.stop(success=success, reason=reason)
            self._record_next_step_index = None

    def start_automated_collection(self, config: CollectionConfig) -> bool:
        try:
            config = config.validated()
        except Exception as error:
            self.status_message = f"Collection settings rejected: {error}"
            return False
        if (
            self.collection_active
            or self.auto_active
            or self.home_active
            or self.recorder.is_recording
        ):
            self.status_message = (
                "Stop the active motion or recording before automated collection"
            )
            return False
        if any(
            not all(
                hasattr(cube, method_name)
                for method_name in (
                    "set_world_pose",
                    "set_linear_velocity",
                    "set_angular_velocity",
                )
            )
            for cube in self.target_cubes.values()
        ):
            self.status_message = (
                "Automated collection requires initialized rigid cube prims"
            )
            return False

        self.recorder.output_root.mkdir(parents=True, exist_ok=True)
        run_timestamp = time.strftime("%Y%m%d_%H%M%S")
        run_nonce = time.time_ns() % 1_000_000
        self.collection_run_id = (
            f"collection_{run_timestamp}_{run_nonce:06d}_seed{config.seed}"
        )
        self.collection_manifest_path = (
            self.recorder.output_root
            / f"{self.collection_run_id}_manifest.json"
        )
        self.collection_config = config
        self.collection_requested = config.episode_count
        self.collection_completed = 0
        self.collection_successes = 0
        self.collection_failures = 0
        self.collection_layout_rejections = 0
        self.collection_home_reset_fallbacks = 0
        self.collection_current_index = -1
        self.collection_results = []
        self._collection_rng = np.random.default_rng(config.seed)
        self._collection_target_schedule = balanced_target_schedule(
            config.episode_count,
            self._collection_rng,
        )
        self._collection_corrective_schedule = corrective_episode_schedule(
            self._collection_target_schedule,
            config.corrective_fraction,
            self._collection_rng,
        )
        self._collection_layout = None
        self._collection_settled_layout = None
        self._collection_demonstration_type = "nominal"
        self._collection_corrective_start_pose = None
        self._collection_layout_attempt = 0
        self._collection_terminal_reason = ""
        self.collection_active = True
        self.collection_phase = "opening_for_reset"
        self._collection_timer = 20
        self.mode = "manual"
        self.phase = "idle"
        self.manual_source = "joint"
        self.sync_manual_targets_from_robot()
        self.manual_gripper_closedness = 0.0
        self._gripper_command = 0.0
        self.metadata["automated_collection_run_id"] = self.collection_run_id
        self.metadata["automated_collection_config"] = config.to_dict()
        self.status_message = (
            f"Automated collection started: {config.episode_count} episodes, "
            f"seed {config.seed}"
        )
        self._write_collection_manifest()
        return True

    def stop_automated_collection(self, reason: str = "user_stop") -> None:
        if not self.collection_active:
            return
        self.collection_active = False
        if self.auto_active:
            self.abort_auto(f"collection_{reason}")
        elif self.home_active:
            self._motion_actions.clear()
            self.mode = "manual"
            self.phase = "idle"
            self.sync_manual_targets_from_robot()
        elif self.recorder.is_recording:
            self.stop_recording(success=False, reason=f"collection_{reason}")
        self.collection_phase = "stopped"
        self._collection_terminal_reason = str(reason)
        self.status_message = (
            "Automated collection stopped: "
            f"{self.collection_completed}/{self.collection_requested} episodes"
        )
        self._write_collection_manifest()

    def _update_automated_collection(self) -> None:
        config = self.collection_config
        if config is None:
            self._finish_automated_collection(
                status="failed",
                reason="missing_collection_config",
            )
            return

        if self.collection_phase == "opening_for_reset":
            self.manual_gripper_closedness = 0.0
            self._gripper_command = 0.0
            self._collection_timer -= 1
            if self._collection_timer <= 0:
                self.collection_phase = "request_home"
            return

        if self.collection_phase == "request_home":
            if not self.start_home_motion(collection_managed=True):
                self._force_collection_home_reset(
                    f"home_start_failed: {self.status_message}"
                )
                return
            self.collection_phase = "waiting_for_home"
            self.status_message = (
                "Automated collection: returning to Home before layout sampling"
            )
            return

        if self.collection_phase == "waiting_for_home":
            if self.home_active:
                return
            if self.mode == "manual" and self.phase == "done":
                self.manual_gripper_closedness = 0.0
                self._gripper_command = 0.0
                self.collection_phase = "placing_layout"
                return
            if self.phase == "failed":
                self._force_collection_home_reset(
                    f"home_motion_failed: {self.status_message}"
                )
            return

        if self.collection_phase == "placing_layout":
            self._place_collection_layout()
            return

        if self.collection_phase == "settling_layout":
            self.manual_gripper_closedness = 0.0
            self._gripper_command = 0.0
            self._collection_timer -= 1
            if self._collection_timer <= 0:
                self._validate_collection_layout()
            return

        if self.collection_phase == "planning_corrective_start":
            self._plan_collection_corrective_start()
            return

        if self.collection_phase == "moving_corrective_start":
            self._move_to_collection_corrective_start()
            return

        if self.collection_phase == "starting_rollout":
            if self.start_auto(collection_managed=True):
                self.collection_phase = "waiting_for_rollout"
                return
            self.collection_layout_rejections += 1
            self._collection_layout_attempt += 1
            if self._collection_layout_attempt >= config.max_layout_attempts:
                self._finish_automated_collection(
                    status="failed",
                    reason=f"auto_start_failed: {self.status_message}",
                )
            else:
                self.collection_phase = "placing_layout"
            return

        if self.collection_phase == "waiting_for_rollout":
            if self.auto_active or self.last_auto_success is None:
                return
            self._record_collection_result()
            if self.collection_completed >= self.collection_requested:
                self._finish_automated_collection(
                    status="complete",
                    reason="requested_episodes_completed",
                )
                return
            self.collection_phase = "opening_for_reset"
            self._collection_timer = 20
            self.manual_gripper_closedness = 0.0
            self._gripper_command = 0.0

    def _force_collection_home_reset(self, planner_reason: str) -> None:
        arm_indices = np.asarray(self.arm_indices, dtype=np.int64)
        try:
            home_positions = np.asarray(
                self._validated_home_joint_positions(),
                dtype=np.float64,
            )
            self.robot.set_joint_positions(
                home_positions,
                joint_indices=arm_indices,
            )
            self.robot.set_joint_velocities(
                np.zeros_like(home_positions),
                joint_indices=arm_indices,
            )
            self._gripper_command = float(self.home_gripper_closedness)
            self._apply_gripper(self._gripper_command)
            self.mode = "manual"
            self.phase = "done"
            self.sync_manual_targets_from_robot()
        except Exception as error:
            self._finish_automated_collection(
                status="failed",
                reason=(
                    f"{planner_reason}; forced_home_reset_failed: {error}"
                ),
            )
            return
        self.collection_home_reset_fallbacks += 1
        print(
            "A0509_COLLECTION_FORCED_HOME_RESET="
            f"{self.collection_home_reset_fallbacks} reason={planner_reason}",
            flush=True,
        )
        self.collection_phase = "placing_layout"
        self.status_message = (
            "Automated collection: forced Home reset after planner failure"
        )

    def _place_collection_layout(self) -> None:
        config = self.collection_config
        rng = self._collection_rng
        if config is None or rng is None:
            self._finish_automated_collection(
                status="failed",
                reason="collection_sampler_not_initialized",
            )
            return

        self.collection_current_index = self.collection_completed
        self._collection_demonstration_type = "nominal"
        self._collection_corrective_start_pose = None
        target_color = self._collection_target_schedule[
            self.collection_current_index
        ]
        self._apply_target_cube_selection(target_color)
        try:
            layout = sample_cube_layout(
                config,
                rng,
                {
                    color: float(position[2])
                    for color, position in self._cube_spawn_positions_m.items()
                },
            )
            for color, position in layout.items():
                cube = self.target_cubes[color]
                cube.set_world_pose(
                    position=position,
                    orientation=self._cube_spawn_quaternions_wxyz[color],
                )
                cube.set_linear_velocity(np.zeros(3, dtype=np.float64))
                cube.set_angular_velocity(np.zeros(3, dtype=np.float64))
        except Exception as error:
            self._finish_automated_collection(
                status="failed",
                reason=f"layout_placement_failed: {error}",
            )
            return

        self._collection_layout = {
            color: position.copy() for color, position in layout.items()
        }
        self._collection_settled_layout = None
        self._collection_timer = config.settle_steps
        self.collection_phase = "settling_layout"
        self.status_message = (
            "Automated collection: settling layout for episode "
            f"{self.collection_current_index + 1}/{self.collection_requested}, "
            f"target {target_color.upper()}"
        )

    def _validate_collection_layout(self) -> None:
        config = self.collection_config
        if config is None:
            return
        settled_layout = {
            color: np.asarray(cube.get_world_pose()[0], dtype=np.float64)
            for color, cube in self.target_cubes.items()
        }
        self._collection_settled_layout = settled_layout
        position_valid = all(
            np.all(np.isfinite(position))
            and config.x_min_m - 0.01 <= position[0] <= config.x_max_m + 0.01
            and config.y_min_m - 0.01 <= position[1] <= config.y_max_m + 0.01
            and abs(
                position[2] - self._cube_spawn_positions_m[color][2]
            )
            <= 0.03
            for color, position in settled_layout.items()
        )
        spacing_valid = layout_has_minimum_spacing(
            settled_layout,
            config.min_spacing_m * 0.95,
        )
        ik_results = (
            self.validate_auto_targets()
            if position_valid and spacing_valid
            else {}
        )
        ik_valid = bool(ik_results) and all(ik_results.values())
        corrective_pose = None
        corrective_ik_valid = True
        is_corrective = self._collection_corrective_schedule[
            self.collection_current_index
        ]
        if position_valid and spacing_valid and ik_valid and is_corrective:
            assert self._collection_rng is not None
            targets = self.extract_cube_grasp_targets()
            corrective_pose = sample_corrective_start_pose(
                targets["grasp"]["position_m"],
                targets["grasp"]["quaternion_wxyz"],
                config,
                self._collection_rng,
            )
            corrective_ik_valid = self.planner.compute_ik(
                corrective_pose["position_m"],
                corrective_pose["quaternion_wxyz"],
            ).success
        if not (
            position_valid
            and spacing_valid
            and ik_valid
            and corrective_ik_valid
        ):
            self.collection_layout_rejections += 1
            self._collection_layout_attempt += 1
            if self._collection_layout_attempt >= config.max_layout_attempts:
                self._finish_automated_collection(
                    status="failed",
                    reason=(
                        "layout_validation_exhausted: "
                        f"position={position_valid}, spacing={spacing_valid}, "
                        f"ik={ik_results}, corrective_ik={corrective_ik_valid}"
                    ),
                )
                return
            self.collection_phase = "placing_layout"
            self.status_message = (
                "Automated collection: rejected layout "
                f"{self._collection_layout_attempt}/{config.max_layout_attempts}"
            )
            return

        self._collection_demonstration_type = (
            "corrective_recovery" if is_corrective else "nominal"
        )
        self._collection_corrective_start_pose = corrective_pose
        self.metadata["automated_collection_episode"] = {
            "run_id": self.collection_run_id,
            "seed": config.seed,
            "episode_index": self.collection_current_index,
            "episode_number": self.collection_current_index + 1,
            "target_color": self.target_cube_color,
            "layout_attempt": self._collection_layout_attempt + 1,
            "sampled_layout_m": self._jsonable_layout(
                self._collection_layout
            ),
            "settled_layout_m": self._jsonable_layout(
                self._collection_settled_layout
            ),
            "demonstration_type": self._collection_demonstration_type,
            "unrecorded_perturbation": bool(is_corrective),
            "corrective_start_pose": (
                None
                if corrective_pose is None
                else {
                    key: np.asarray(value, dtype=np.float64).tolist()
                    for key, value in corrective_pose.items()
                }
            ),
            "training_semantics": (
                "The off-target move is not recorded. Samples begin at the "
                "near-miss state and contain only expert replanning and recovery."
                if is_corrective
                else "Nominal expert demonstration from Home."
            ),
        }
        self.collection_phase = (
            "planning_corrective_start"
            if is_corrective
            else "starting_rollout"
        )
        self.status_message = (
            "Automated collection: layout accepted; "
            f"{self._collection_demonstration_type} episode "
            f"{self.collection_current_index + 1}"
        )

    def _plan_collection_corrective_start(self) -> None:
        config = self.collection_config
        target = self._collection_corrective_start_pose
        if config is None or target is None:
            self._finish_automated_collection(
                status="failed",
                reason="missing_corrective_start_pose",
            )
            return
        recorded_speed_scale = self.motion_speed_scale
        planning_speed_scale = config.setup_motion_speed_scale
        try:
            if planning_speed_scale != recorded_speed_scale:
                self.planner.set_motion_speed_scale(planning_speed_scale)
            result = self.planner.plan_to_pose(
                target["position_m"],
                target["quaternion_wxyz"],
            )
        except Exception as error:
            self.collection_layout_rejections += 1
            self._collection_layout_attempt += 1
            if self._collection_layout_attempt >= config.max_layout_attempts:
                self._finish_automated_collection(
                    status="failed",
                    reason=f"corrective_start_planning_failed: {error}",
                )
                return
            self.mode = "manual"
            self.phase = "idle"
            self.collection_phase = "placing_layout"
            self.status_message = (
                "Automated collection: corrective start rejected; "
                f"resampling layout ({error})"
            )
            return
        finally:
            if self.motion_speed_scale != recorded_speed_scale:
                self.planner.set_motion_speed_scale(recorded_speed_scale)

        self.last_plan_stats = {
            "planner_type": "rrt_corrective_perturbation_unrecorded",
            "motion_speed_scale": planning_speed_scale,
            "recorded_motion_speed_scale": recorded_speed_scale,
            "rrt_waypoints": result.rrt_waypoint_count,
            "interpolated_waypoints": result.interpolated_waypoint_count,
            "trajectory_actions": len(result.actions),
            "trajectory_duration_s": len(result.actions)
            * float(self.stage_clock.get_physics_dt()),
        }
        self._motion_actions = deque(result.actions)
        self._settle_steps = config.corrective_settle_steps
        self._active_target_name = None
        self.mode = "collection_perturbation"
        self.phase = "moving_corrective_start"
        self.collection_phase = "moving_corrective_start"
        self._gripper_command = 0.0
        self.status_message = (
            "Automated collection: moving to unrecorded near-miss state"
        )

    def _move_to_collection_corrective_start(self) -> None:
        if self._motion_actions:
            action = self._motion_actions.popleft()
            self.robot.apply_action(action)
            if action.joint_positions is not None:
                self._commanded_joint_target = np.asarray(
                    action.joint_positions,
                    dtype=np.float64,
                ).tolist()
            return
        if self._settle_steps > 0:
            self._settle_steps -= 1
            return

        self.mode = "manual"
        self.phase = "idle"
        self.manual_source = "joint"
        self.sync_manual_targets_from_robot()
        self.collection_phase = "starting_rollout"
        self.status_message = (
            "Automated collection: near-miss state reached; "
            "starting recorded expert recovery"
        )

    def _record_collection_result(self) -> None:
        success = bool(self.last_auto_success)
        result = {
            "episode_index": self.collection_current_index,
            "episode_number": self.collection_current_index + 1,
            "target_color": self.target_cube_color,
            "instruction": self.instruction,
            "demonstration_type": self._collection_demonstration_type,
            "success": success,
            "reason": self.last_auto_reason,
            "cube_lift_m": self.last_auto_cube_lift_m,
            "episode_dir": (
                None
                if self.recorder.episode_dir is None
                else str(self.recorder.episode_dir)
            ),
            "sampled_layout_m": self._jsonable_layout(
                self._collection_layout
            ),
            "settled_layout_m": self._jsonable_layout(
                self._collection_settled_layout
            ),
            "corrective_start_pose": (
                None
                if self._collection_corrective_start_pose is None
                else {
                    key: np.asarray(value, dtype=np.float64).tolist()
                    for key, value in self._collection_corrective_start_pose.items()
                }
            ),
            "recorder": dict(self.recorder.status),
        }
        self.collection_results.append(result)
        self.collection_completed += 1
        if success:
            self.collection_successes += 1
        else:
            self.collection_failures += 1
        self._collection_layout_attempt = 0
        self._write_collection_manifest()
        self.status_message = (
            "Automated collection: episode "
            f"{self.collection_completed}/{self.collection_requested} "
            f"{'succeeded' if success else 'failed'}"
        )

    def _finish_automated_collection(self, status: str, reason: str) -> None:
        self.collection_active = False
        self.collection_phase = str(status)
        self._collection_terminal_reason = str(reason)
        self._write_collection_manifest()
        self.status_message = (
            "Automated collection "
            f"{status}: {self.collection_completed}/{self.collection_requested} "
            f"episodes, {self.collection_successes} success, "
            f"{self.collection_failures} failure"
        )

    def _write_collection_manifest(self) -> None:
        manifest_path = self.collection_manifest_path
        if manifest_path is None:
            return
        manifest = {
            "run_id": self.collection_run_id,
            "active": self.collection_active,
            "status": self.collection_phase,
            "terminal_reason": self._collection_terminal_reason,
            "scene_usd": self.metadata.get("scene_usd"),
            "config": (
                None
                if self.collection_config is None
                else self.collection_config.to_dict()
            ),
            "target_schedule": list(self._collection_target_schedule),
            "corrective_schedule": list(self._collection_corrective_schedule),
            "counters": {
                "requested": self.collection_requested,
                "completed": self.collection_completed,
                "successes": self.collection_successes,
                "failures": self.collection_failures,
                "layout_rejections": self.collection_layout_rejections,
                "home_reset_fallbacks": self.collection_home_reset_fallbacks,
                "nominal_completed": sum(
                    result.get("demonstration_type") == "nominal"
                    for result in self.collection_results
                ),
                "corrective_completed": sum(
                    result.get("demonstration_type") == "corrective_recovery"
                    for result in self.collection_results
                ),
            },
            "current_episode_index": self.collection_current_index,
            "results": list(self.collection_results),
        }
        try:
            manifest_path.parent.mkdir(parents=True, exist_ok=True)
            temporary_path = manifest_path.with_suffix(".json.tmp")
            temporary_path.write_text(
                json.dumps(manifest, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            temporary_path.replace(manifest_path)
        except Exception as error:
            self.status_message = f"Collection manifest write failed: {error}"

    @staticmethod
    def _jsonable_layout(
        layout: Mapping[str, np.ndarray] | None,
    ) -> dict[str, list[float]] | None:
        if layout is None:
            return None
        return {
            color: np.asarray(position, dtype=np.float64).tolist()
            for color, position in layout.items()
        }

    def before_physics_step(self) -> None:
        if self.collection_active:
            self._update_automated_collection()
        if self.mode == "manual":
            self._update_manual_control()
        elif self.mode == "auto":
            self._update_auto_control()
        elif self.mode == "home":
            self._update_home_control()
        self._apply_gripper(self._gripper_command)

    def after_physics_step(self) -> None:
        self._step_index += 1
        if (
            self.recorder.is_recording
            and self._record_next_step_index is not None
            and self._step_index >= self._record_next_step_index
        ):
            self._capture_training_step()
            self._record_next_step_index += self.record_stride

    def close(self) -> None:
        if self.collection_active:
            self.stop_automated_collection("application_closed")
        if self.recorder.is_recording:
            self.stop_recording(success=False, reason="application_closed")
        if self.steamvr_input is not None:
            self.steamvr_input.close()

    def smoke_report(self, include_plan: bool = False) -> dict[str, Any]:
        original_target_color = self.target_cube_color
        original_instruction = self.instruction
        target_cube_checks = {}
        for color in ["red", "yellow", "blue"]:
            selected = self.select_target_cube(color)
            cube = self.target_cubes[color]
            position, quaternion = cube.get_world_pose()
            target_cube_checks[color] = {
                "selection_success": selected,
                "prim_path": self.target_cube_prim_path,
                "instruction": self.instruction,
                "position_m": np.asarray(position, dtype=np.float64).tolist(),
                "quaternion_wxyz": np.asarray(
                    quaternion,
                    dtype=np.float64,
                ).tolist(),
                "ik_results": self.validate_auto_targets() if selected else {},
            }
        self.select_target_cube(original_target_color)
        self.instruction = original_instruction
        self.metadata["language_instruction"] = original_instruction

        current_position, current_quaternion = self.planner.get_end_effector_pose()
        cube_position, cube_quaternion = self.cube.get_world_pose()
        targets = self.extract_cube_grasp_targets()
        ik_results = self.validate_auto_targets()
        camera_frames = {}
        camera_world_positions = {}
        for name, camera in self.cameras.items():
            frame = camera.get_rgba()
            frame_array = None if frame is None else np.asarray(frame)
            current_frame = camera.get_current_frame()
            current_rgb = current_frame.get("rgb")
            current_rgb_array = None if current_rgb is None else np.asarray(current_rgb)
            camera_position, camera_quaternion = camera.get_world_pose(
                camera_axes="world"
            )
            camera_position = np.asarray(camera_position, dtype=np.float64)
            camera_quaternion = np.asarray(camera_quaternion, dtype=np.float64)
            camera_world_positions[name] = camera_position
            camera_frames[name] = {
                "shape": None if frame_array is None else list(frame_array.shape),
                "dtype": None if frame_array is None else str(frame_array.dtype),
                "size": 0 if frame_array is None else int(frame_array.size),
                "mean": None
                if frame_array is None or frame_array.size == 0
                else float(np.mean(frame_array)),
                "std": None
                if frame_array is None or frame_array.size == 0
                else float(np.std(frame_array)),
                "render_product_path": camera.get_render_product_path(),
                "is_paused": camera.is_paused(),
                "current_frame_keys": list(current_frame.keys()),
                "current_rgb_shape": None
                if current_rgb_array is None
                else list(current_rgb_array.shape),
                "rendering_frame": current_frame.get("rendering_frame"),
                "rendering_time": current_frame.get("rendering_time"),
                "world_pose": {
                    "position_m": camera_position.tolist(),
                    "quaternion_wxyz": camera_quaternion.tolist(),
                },
            }

        cube_grasp_width_m = self._cube_grasp_width_m()
        stereo_baseline_m = None
        if {"primary", "secondary"}.issubset(camera_world_positions):
            stereo_baseline_m = float(
                np.linalg.norm(
                    camera_world_positions["primary"]
                    - camera_world_positions["secondary"]
                )
            )
        report: dict[str, Any] = {
            "dof_names": self.robot.dof_names,
            "arm_indices": self.arm_indices,
            "gripper_indices": self.gripper_indices,
            "end_effector_pose": {
                "position_m": current_position.tolist(),
                "quaternion_wxyz": current_quaternion.tolist(),
            },
            "cube_pose": {
                "position_m": np.asarray(cube_position).tolist(),
                "quaternion_wxyz": np.asarray(cube_quaternion).tolist(),
            },
            "target_cube_color": self.target_cube_color,
            "target_cube_prim": self.target_cube_prim_path,
            "target_cube_selection_checks": target_cube_checks,
            "target_cubes_same_height": (
                max(check["position_m"][2] for check in target_cube_checks.values())
                - min(check["position_m"][2] for check in target_cube_checks.values())
                <= 1e-5
            ),
            "auto_targets": self._jsonable_targets(targets),
            "ik_results": ik_results,
            "cameras": list(self.cameras),
            "camera_frames": camera_frames,
            "stereo_baseline_m": stereo_baseline_m,
            "cube_dimensions_m": (
                None
                if self.cube_dimensions_m is None
                else self.cube_dimensions_m.tolist()
            ),
            "cube_grasp_width_m": cube_grasp_width_m,
            "max_gripper_opening_m": self.max_gripper_opening_m,
            "grasp_geometry_compatible": self._grasp_geometry_compatible(),
            "motion_speed_scale": self.motion_speed_scale,
            "home_pose": {
                "config_path": str(self.home_config_path),
                "joint_names": list(self.ARM_JOINT_NAMES),
                "joint_positions_rad": self.home_joint_positions_rad.tolist(),
                "gripper_closedness": float(self.home_gripper_closedness),
            },
        }
        if include_plan and ik_results["pregrasp"]:
            plan = self.planner.plan_to_pose(
                targets["pregrasp"]["position_m"],
                targets["pregrasp"]["quaternion_wxyz"],
            )
            report["pregrasp_plan"] = {
                "action_count": len(plan.actions),
                "duration_s": len(plan.actions)
                * float(self.stage_clock.get_physics_dt()),
                "motion_speed_scale": self.motion_speed_scale,
                "rrt_waypoint_count": plan.rrt_waypoint_count,
                "interpolated_waypoint_count": plan.interpolated_waypoint_count,
            }
        return report

    def _update_manual_control(self) -> None:
        self._gripper_command = float(
            np.clip(self.manual_gripper_closedness, 0.0, 1.0)
        )
        if self.manual_source == "steamvr":
            if self.steamvr_input is None:
                self.status_message = "SteamVR input is not configured"
                return
            try:
                ee_position, ee_quaternion = self.planner.get_end_effector_pose()
                target_position, target_quaternion, pose = (
                    self.steamvr_input.target_from_tracker(
                        ee_position,
                        ee_quaternion,
                    )
                )
                self.cartesian_target_position_m = target_position
                self.cartesian_target_rpy_deg = quat_to_euler_angles(
                    target_quaternion,
                    degrees=True,
                )
                self.metadata["steamvr_tracker"] = {
                    "device_index": pose.device_index,
                    "serial": pose.serial,
                    "axis_map": self.steamvr_input.config.axis_map,
                    "scale": float(self.steamvr_input.config.scale),
                    "follow_orientation": bool(
                        self.steamvr_input.config.follow_orientation
                    ),
                }
            except Exception as error:
                self._cached_cartesian_action = None
                self.status_message = f"SteamVR tracking failed: {error}"
                return

        if self.manual_source == "joint":
            action = ArticulationAction(
                joint_positions=np.asarray(self.joint_target_rad, dtype=np.float64),
                joint_indices=np.asarray(self.arm_indices, dtype=np.int64),
            )
            self.robot.apply_action(action)
            self._commanded_joint_target = self.joint_target_rad.tolist()
            return

        target_quaternion = euler_angles_to_quat(
            self.cartesian_target_rpy_deg, degrees=True
        )
        request = tuple(
            np.concatenate([self.cartesian_target_position_m, target_quaternion]).tolist()
        )
        if request != self._last_cartesian_request:
            ik_result = self.planner.compute_ik(
                self.cartesian_target_position_m,
                target_quaternion,
            )
            self.last_ik_success = ik_result.success
            if ik_result.success and ik_result.joint_positions is not None:
                self._cached_cartesian_action = ArticulationAction(
                    joint_positions=ik_result.joint_positions,
                    joint_indices=np.asarray(self.arm_indices, dtype=np.int64),
                )
                self._commanded_joint_target = ik_result.joint_positions.tolist()
                self.status_message = "Manual Cartesian IK solved"
            else:
                self._cached_cartesian_action = None
                self.status_message = "Manual Cartesian IK failed"
            self._last_cartesian_request = request
        if self._cached_cartesian_action is not None:
            self.robot.apply_action(self._cached_cartesian_action)

    def _update_auto_control(self) -> None:
        if self.phase == "opening_gripper":
            if self._active_gripper_action_mode == "continuous":
                self._gripper_command = max(
                    0.0,
                    self._gripper_command - self._gripper_close_increment,
                )
            else:
                self._gripper_command = 0.0
            self._phase_timer -= 1
            if self._phase_timer <= 0:
                self.phase = "plan_pregrasp"
            return

        if self.phase == "preparing_gripper":
            self._gripper_command = max(
                0.0,
                self._gripper_command - self._gripper_close_increment,
            )
            self._phase_timer -= 1
            if (
                self._read_gripper_closedness() <= 0.02
                or self._phase_timer <= 0
            ):
                self.phase = "plan_approach"
            return

        if self.phase.startswith("plan_"):
            target_name = self.phase.removeprefix("plan_")
            self._plan_auto_target(target_name)
            return

        if self.phase.startswith("move_"):
            self._run_planned_motion(self.phase.removeprefix("move_"))
            return

        if self.phase == "closing_gripper":
            if self._active_gripper_action_mode == "continuous":
                self._gripper_command = min(
                    1.0,
                    self._gripper_command + self._gripper_close_increment,
                )
            else:
                self._gripper_command = 1.0
            if self._gripper_command >= 1.0 - 1e-9:
                self._phase_timer -= 1
            if (
                self._gripper_command >= 1.0 - 1e-9
                and self._phase_timer <= 0
            ):
                self.phase = "plan_lift"
            return

    def _update_home_control(self) -> None:
        self._gripper_command = float(self.home_gripper_closedness)
        if self.phase == "plan_home":
            current_positions = np.asarray(
                self.robot.get_joint_positions(self.arm_indices), dtype=np.float64
            )
            if np.max(np.abs(current_positions - self.home_joint_positions_rad)) < 1e-3:
                self._finish_home_motion("Already at Home")
                return
            recorded_speed_scale = self.motion_speed_scale
            if self._home_motion_speed_scale_override is not None:
                planning_speed_scale = self._home_motion_speed_scale_override
            elif self.collection_active and self.collection_config is not None:
                planning_speed_scale = self.collection_config.setup_motion_speed_scale
            else:
                planning_speed_scale = recorded_speed_scale
            try:
                if planning_speed_scale != recorded_speed_scale:
                    self.planner.set_motion_speed_scale(
                        planning_speed_scale
                    )
                result = self.planner.plan_to_joint_positions(
                    self.home_joint_positions_rad
                )
            except Exception as error:
                self._motion_actions.clear()
                self.mode = "manual"
                self.phase = "failed"
                self._home_motion_speed_scale_override = None
                self.sync_manual_targets_from_robot()
                self.status_message = f"Home planning failed: {error}"
                return
            finally:
                if self.motion_speed_scale != recorded_speed_scale:
                    self.planner.set_motion_speed_scale(
                        recorded_speed_scale
                    )
                self._home_motion_speed_scale_override = None

            self.last_plan_stats = {
                "planner_type": "rrt_cspace_home",
                "motion_speed_scale": planning_speed_scale,
                "recorded_motion_speed_scale": recorded_speed_scale,
                "rrt_waypoints": result.rrt_waypoint_count,
                "interpolated_waypoints": result.interpolated_waypoint_count,
                "trajectory_actions": len(result.actions),
                "trajectory_duration_s": len(result.actions)
                * float(self.stage_clock.get_physics_dt()),
            }
            self._motion_actions = deque(result.actions)
            self._settle_steps = 15
            self.phase = "move_home"
            self.status_message = (
                f"Moving Home: {len(result.actions)} trajectory actions"
            )
            return

        if self.phase == "move_home":
            self._run_planned_motion("home")

    def _finish_home_motion(self, message: str = "Home reached") -> None:
        self._motion_actions.clear()
        self._home_motion_speed_scale_override = None
        self.mode = "manual"
        self.phase = "done"
        self.manual_source = "joint"
        self.sync_manual_targets_from_robot()
        self.status_message = message

    def _plan_auto_target(self, target_name: str) -> None:
        target = (
            self._auto_targets["grasp"]
            if target_name == "approach"
            else self._auto_targets[target_name]
        )
        if self._active_trajectory_profile == "phased":
            requested_planner = (
                "RRT" if target_name == "pregrasp" else "linear IK"
            )
        else:
            requested_planner = (
                "continuous RRT + linear IK"
                if target_name == "approach"
                else "linear IK"
            )
        self.status_message = f"Planning {target_name} with {requested_planner}"
        try:
            if (
                self._active_trajectory_profile == "phased"
                and target_name == "pregrasp"
            ):
                planner_type = "rrt_pregrasp"
                result = self.planner.plan_to_pose(
                    target["position_m"],
                    target["quaternion_wxyz"],
                )
            elif target_name == "approach":
                planner_type = "rrt_plus_linear_ik_continuous"
                pregrasp = self._auto_targets["pregrasp"]
                grasp = self._auto_targets["grasp"]
                result = self.planner.plan_continuous_approach(
                    pregrasp["position_m"],
                    pregrasp["quaternion_wxyz"],
                    grasp["position_m"],
                    grasp["quaternion_wxyz"],
                )
            else:
                planner_type = "linear_ik"
                result = self.planner.plan_linear_to_pose(
                    target["position_m"],
                    target["quaternion_wxyz"],
                )
        except Exception as error:
            self.abort_auto(f"{target_name}_planning_failed: {error}")
            return

        self.last_plan_stats = {
            "planner_type": planner_type,
            "motion_speed_scale": self.motion_speed_scale,
            "rrt_waypoints": result.rrt_waypoint_count,
            "interpolated_waypoints": result.interpolated_waypoint_count,
            "trajectory_actions": len(result.actions),
            "trajectory_duration_s": len(result.actions)
            * float(self.stage_clock.get_physics_dt()),
        }
        self._motion_actions = deque(result.actions)
        self._settle_steps = 0
        self._active_target_name = (
            "grasp" if target_name == "approach" else target_name
        )
        self.phase = f"move_{target_name}"
        if target_name == "approach":
            try:
                self._start_auto_recording()
            except Exception as error:
                self.abort_auto(f"recording_start_failed: {error}")
                return
        self.status_message = (
            f"Executing {target_name}: {len(result.actions)} trajectory actions"
        )

    def _run_planned_motion(self, target_name: str) -> None:
        if self._motion_actions:
            action = self._motion_actions.popleft()
            self.robot.apply_action(action)
            if action.joint_positions is not None:
                self._commanded_joint_target = np.asarray(
                    action.joint_positions, dtype=np.float64
                ).tolist()
            return

        if self._settle_steps > 0:
            self._settle_steps -= 1
            return

        if target_name == "pregrasp":
            self.phase = "plan_grasp"
        elif target_name in {"approach", "grasp"}:
            self.phase = "closing_gripper"
            self._phase_timer = self._gripper_close_hold_steps
        elif target_name == "lift":
            cube_position = np.asarray(self.cube.get_world_pose()[0], dtype=np.float64)
            initial_cube_position = self._auto_initial_cube_position_m
            cube_lift_m = (
                0.0
                if initial_cube_position is None
                else float(cube_position[2] - initial_cube_position[2])
            )
            success = cube_lift_m >= max(0.05, self.lift_height_m * 0.5)
            self.phase = "done" if success else "failed"
            if success:
                reason = "auto_pick_completed_cube_lifted"
                self.status_message = f"Auto pick completed; cube lift {cube_lift_m:.3f} m"
            else:
                reason = "auto_motion_completed_cube_not_lifted"
                self.status_message = (
                    "Auto motion completed but grasp failed; "
                    f"cube lift {cube_lift_m:.3f} m"
                )
            self.last_auto_success = success
            self.last_auto_reason = reason
            self.last_auto_cube_lift_m = cube_lift_m
            self.stop_recording(success=success, reason=reason)
            self.mode = "manual"
            self.sync_manual_targets_from_robot()
        elif target_name == "home":
            self._finish_home_motion()

    def _apply_gripper(self, closedness: float) -> None:
        closedness = float(np.clip(closedness, 0.0, 1.0))
        opening = 1.0 - closedness
        positions = np.array([-0.029 * opening, 0.029 * opening], dtype=np.float64)
        self.robot.apply_action(
            ArticulationAction(
                joint_positions=positions,
                joint_indices=np.asarray(self.gripper_indices, dtype=np.int64),
            )
        )

    def _read_gripper_closedness(self) -> float:
        positions = np.asarray(
            self.robot.get_joint_positions(self.gripper_indices), dtype=np.float64
        )
        opening = float(np.clip((-positions[0] + positions[1]) / 0.058, 0.0, 1.0))
        return 1.0 - opening

    def _max_gripper_opening_m(self) -> float:
        properties = self.robot.dof_properties
        return float(
            sum(
                max(
                    0.0,
                    float(properties[index]["upper"])
                    - float(properties[index]["lower"]),
                )
                for index in self.gripper_indices
            )
        )

    def _measure_cube_dimensions_m(self) -> np.ndarray | None:
        try:
            import omni.usd
            from pxr import Usd, UsdGeom

            stage = omni.usd.get_context().get_stage()
            prim_path = self.target_cube_prim_path
            prim = stage.GetPrimAtPath(prim_path)
            cache = UsdGeom.BBoxCache(
                Usd.TimeCode.Default(),
                [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
            )
            aligned_range = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            return np.asarray(aligned_range.GetSize(), dtype=np.float64)
        except Exception:
            return None

    def _cube_grasp_width_m(self) -> float | None:
        measured_dimensions = self._measure_cube_dimensions_m()
        if measured_dimensions is not None:
            self.cube_dimensions_m = measured_dimensions
        if self.cube_dimensions_m is None:
            return None
        return float(min(self.cube_dimensions_m[0], self.cube_dimensions_m[1]))

    def _grasp_geometry_compatible(self) -> bool | None:
        cube_width = self._cube_grasp_width_m()
        if cube_width is None:
            return None
        return cube_width <= self.max_gripper_opening_m + 0.002

    def _capture_training_step(self) -> None:
        step = self._build_training_step()
        if not self.cameras:
            accepted = self.recorder.submit({}, step)
            if not accepted:
                self.status_message = "Recorder queue full: a state sample was dropped"
            return

        import omni.kit.renderer_capture
        import omni.replicator.core as rep
        from omni.kit.viewport.utility import capture_viewport_to_buffer

        # Render sensor products at the same simulation timestamp as the state sample.
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
        images: dict[str, np.ndarray] = {}
        for name, camera in self.cameras.items():
            rgba = camera.get_rgba()
            if rgba is None:
                continue
            rgba = np.asarray(rgba)
            if rgba.size == 0:
                continue
            images[name] = rgba[:, :, :3]
        if images:
            accepted = self.recorder.submit(images, step)
            if not accepted:
                self.status_message = "Recorder queue full: a frame was dropped"
            return

        if self.viewport_api is None:
            self.status_message = "Recording skipped: no viewport capture source"
            return

        def on_viewport_captured(buffer, buffer_size, width, height, pixel_format) -> None:
            try:
                flat_rgba = omni.kit.renderer_capture.convert_raw_bytes_to_list(
                    buffer,
                    buffer_size,
                    width,
                    height,
                    pixel_format,
                )
                rgba = np.asarray(flat_rgba, dtype=np.uint8).reshape(
                    int(height), int(width), 4
                )
                accepted = self.recorder.submit({"primary": rgba[:, :, :3]}, step)
                if not accepted:
                    self.status_message = "Recorder queue full: a frame was dropped"
            except Exception as error:
                self.status_message = f"Viewport capture failed: {error}"

        capture = capture_viewport_to_buffer(
            self.viewport_api,
            on_viewport_captured,
        )
        self._pending_viewport_captures.append(capture)

    def _start_recording_schedule(self, capture_initial: bool) -> None:
        self._record_next_step_index = self._step_index + self.record_stride
        if capture_initial:
            self._capture_training_step()

    def _start_auto_recording(self) -> None:
        metadata = self._pending_auto_episode_metadata
        if metadata is None:
            raise RuntimeError("Automatic episode metadata was not prepared")
        episode_dir = self.recorder.start(
            metadata,
            f"auto_{self.target_cube_color}_cube_pick",
        )
        self._pending_auto_episode_metadata = None
        self._start_recording_schedule(capture_initial=True)
        self.status_message = f"Auto motion recording: {episode_dir.name}"

    def _build_training_step(self) -> dict[str, Any]:
        joint_positions = np.asarray(self.robot.get_joint_positions(), dtype=np.float64)
        joint_velocities = np.asarray(self.robot.get_joint_velocities(), dtype=np.float64)
        ee_position, ee_quaternion = self.planner.get_end_effector_pose()
        cube_position, cube_quaternion = self.cube.get_world_pose()
        target = self._current_control_target()

        target_error = None
        if target is not None:
            target_error = np.concatenate(
                [
                    target["position_m"] - ee_position,
                    quaternion_delta_rotvec(
                        ee_quaternion, target["quaternion_wxyz"]
                    ),
                    [self._gripper_command],
                ]
            ).tolist()

        return {
            "timestamp_ns": time.time_ns(),
            "sim_time_s": float(self._step_index / self.physics_hz),
            "timeline_time_s": float(self.stage_clock.current_time),
            "task": {
                "language_instruction": self.instruction,
                "target_cube_color": self.target_cube_color,
            },
            "observation": {
                "joint_names": list(self.robot.dof_names),
                "joint_position_rad": joint_positions,
                "joint_velocity_rad_s": joint_velocities,
                "end_effector_pose": {
                    "position_m": ee_position,
                    "quaternion_wxyz": ee_quaternion,
                },
                "cube_pose": {
                    "position_m": np.asarray(cube_position, dtype=np.float64),
                    "quaternion_wxyz": np.asarray(cube_quaternion, dtype=np.float64),
                },
                "target_cube": {
                    "color": self.target_cube_color,
                    "prim_path": self.target_cube_prim_path,
                    "position_m": np.asarray(cube_position, dtype=np.float64),
                    "quaternion_wxyz": np.asarray(
                        cube_quaternion,
                        dtype=np.float64,
                    ),
                },
                "gripper_joint_position_m": joint_positions[self.gripper_indices],
                "gripper_closedness": self._read_gripper_closedness(),
            },
            "control": {
                "mode": self.mode,
                "manual_source": self.manual_source,
                "planner_phase": self.phase,
                "target_pose": target,
                "target_error_7d": target_error,
                "joint_position_target_rad": self._commanded_joint_target,
                "gripper_closedness_target": self._gripper_command,
            },
        }

    def _current_control_target(self) -> dict[str, Any] | None:
        if self.mode == "auto" and self._active_target_name is not None:
            return self._auto_targets[self._active_target_name]
        if self.mode == "manual" and self.manual_source in {"cartesian", "steamvr"}:
            quaternion = euler_angles_to_quat(
                self.cartesian_target_rpy_deg, degrees=True
            )
            return {
                "position_m": self.cartesian_target_position_m.copy(),
                "quaternion_wxyz": quaternion,
                "rpy_deg": self.cartesian_target_rpy_deg.copy(),
            }
        return None

    @staticmethod
    def _jsonable_targets(targets: Mapping[str, Mapping[str, np.ndarray]]) -> dict:
        return {
            name: {key: np.asarray(value).tolist() for key, value in target.items()}
            for name, target in targets.items()
        }


class A0509CameraPreviewWindow:
    def __init__(
        self,
        runtime: A0509ControlRuntime,
        camera_preview_hz: float = 2.0,
        camera_preview_width: int = 384,
    ) -> None:
        self.runtime = runtime
        self.camera_preview_hz = float(camera_preview_hz)
        self.camera_preview_width = int(camera_preview_width)
        self._last_camera_preview_time = 0.0
        self._first_frame_logged = False
        self.window = ui.Window(
            "A0509 Camera Preview",
            width=520,
            height=330,
            dockPreference=ui.DockPreference.RIGHT,
        )
        self.camera_preview_provider = ui.ByteImageProvider()
        self.camera_preview_provider.set_bytes_data([0, 0, 0, 255], [1, 1])
        self.camera_preview_image = None
        self.camera_preview_label = None
        self._dock_task = None
        self._build()
        self._dock_task = asyncio.ensure_future(self._dock_into_main_window())

    async def _dock_into_main_window(self) -> None:
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        stage_window = ui.Workspace.get_window("Stage")
        if stage_window is not None and self.window is not None:
            self.window.dock_in(stage_window, ui.DockPosition.BOTTOM, 0.45)
            print(
                "A0509_CAMERA_PREVIEW_DOCKED target=Stage position=BOTTOM",
                flush=True,
            )
            return
        print("A0509_CAMERA_PREVIEW_DOCK_FAILED target=Stage", flush=True)

    def _build(self) -> None:
        preview_height = max(
            1,
            int(round(self.camera_preview_width * 9.0 / 16.0)),
        )
        with self.window.frame:
            with ui.VStack(spacing=5):
                with ui.HStack(height=preview_height):
                    ui.Spacer()
                    self.camera_preview_image = ui.ImageWithProvider(
                        self.camera_preview_provider,
                        width=self.camera_preview_width,
                        height=preview_height,
                        fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT,
                        pixel_aligned=True,
                    )
                    ui.Spacer()
                self.camera_preview_label = ui.Label(
                    (
                        "Waiting for primary camera..."
                        if self.runtime.cameras
                        else "Camera disabled"
                    ),
                    height=24,
                )

    def update(self) -> None:
        if not self.runtime.cameras:
            return
        now = time.perf_counter()
        if now - self._last_camera_preview_time < 1.0 / self.camera_preview_hz:
            return
        self._last_camera_preview_time = now

        camera = self.runtime.cameras.get("primary")
        if camera is None:
            camera = next(iter(self.runtime.cameras.values()))
        frame = camera.get_rgba()
        if frame is None:
            if self.camera_preview_label is not None:
                self.camera_preview_label.text = "Waiting for camera frame..."
            return

        rgba = np.asarray(frame)
        if rgba.ndim != 3 or rgba.shape[2] < 3 or rgba.size == 0:
            if self.camera_preview_label is not None:
                self.camera_preview_label.text = "Invalid camera frame"
            return
        if rgba.dtype != np.uint8:
            rgba = np.asarray(rgba, dtype=np.float32)
            if float(np.max(rgba)) <= 1.0:
                rgba = rgba * 255.0
            rgba = np.clip(rgba, 0.0, 255.0).astype(np.uint8)
        if rgba.shape[2] == 3:
            alpha = np.full((*rgba.shape[:2], 1), 255, dtype=np.uint8)
            rgba = np.concatenate([rgba, alpha], axis=2)
        else:
            rgba = rgba[:, :, :4]

        source_height, source_width = rgba.shape[:2]
        preview_width = min(self.camera_preview_width, source_width)
        preview_height = max(
            1,
            int(round(source_height * preview_width / source_width)),
        )
        x_indices = np.linspace(
            0,
            source_width - 1,
            preview_width,
            dtype=np.int64,
        )
        y_indices = np.linspace(
            0,
            source_height - 1,
            preview_height,
            dtype=np.int64,
        )
        preview = np.ascontiguousarray(
            rgba[y_indices[:, None], x_indices[None, :], :]
        )
        self.camera_preview_provider.set_bytes_data(
            list(preview.tobytes()),
            [preview_width, preview_height],
        )
        if self.camera_preview_label is not None:
            self.camera_preview_label.text = (
                f"Primary | {source_width}x{source_height} -> "
                f"{preview_width}x{preview_height} | {self.camera_preview_hz:.1f} FPS"
            )
        if not self._first_frame_logged:
            print(
                "A0509_CAMERA_PREVIEW_READY "
                f"source={source_width}x{source_height} "
                f"preview={preview_width}x{preview_height} "
                f"hz={self.camera_preview_hz:.1f}",
                flush=True,
            )
            self._first_frame_logged = True

    def close(self) -> None:
        if self._dock_task is not None and not self._dock_task.done():
            self._dock_task.cancel()
        self._dock_task = None
        self.window.visible = False


class A0509ControlWindow:
    def __init__(self, runtime: A0509ControlRuntime) -> None:
        self.runtime = runtime
        self.window = ui.Window(
            "A0509 VLA Control",
            width=500,
            height=860,
            dockPreference=ui.DockPreference.RIGHT,
        )
        self._dock_task = None
        self.joint_models: list[ui.SimpleFloatModel] = []
        self.cartesian_models: list[ui.SimpleFloatModel] = []
        self.gripper_model: ui.SimpleFloatModel | None = None
        self.home_joint_models: list[ui.SimpleFloatModel] = []
        self.home_gripper_model: ui.SimpleFloatModel | None = None
        self.output_path_model = ui.SimpleStringModel(
            str(self.runtime.recorder.output_root)
        )
        self.instruction_model = ui.SimpleStringModel(self.runtime.instruction)
        self._folder_picker = None
        self.auto_position_models: list[ui.SimpleFloatModel] = []
        self.auto_rpy_models: list[ui.SimpleFloatModel] = []
        self.pregrasp_model: ui.SimpleFloatModel | None = None
        self.lift_model: ui.SimpleFloatModel | None = None
        self.motion_speed_model: ui.SimpleFloatModel | None = None
        self.collection_episode_model = ui.SimpleIntModel(30)
        self.collection_seed_model = ui.SimpleIntModel(2026)
        self.collection_x_min_model = ui.SimpleFloatModel(
            DEFAULT_WORKSPACE_X_MIN_M
        )
        self.collection_x_max_model = ui.SimpleFloatModel(
            DEFAULT_WORKSPACE_X_MAX_M
        )
        self.collection_y_min_model = ui.SimpleFloatModel(
            DEFAULT_WORKSPACE_Y_MIN_M
        )
        self.collection_y_max_model = ui.SimpleFloatModel(
            DEFAULT_WORKSPACE_Y_MAX_M
        )
        self.collection_spacing_model = ui.SimpleFloatModel(0.10)
        self.collection_settle_seconds_model = ui.SimpleFloatModel(1.0)
        self.workspace_overlay_enabled_model = ui.SimpleBoolModel(True)
        self._workspace_draw = None
        self.status_label = None
        self.collection_status_label = None
        self.target_cube_label = None
        self.target_label = None
        self._build()
        for model in (
            self.collection_x_min_model,
            self.collection_x_max_model,
            self.collection_y_min_model,
            self.collection_y_max_model,
        ):
            model.add_value_changed_fn(
                lambda _model: self._redraw_workspace_overlay()
            )
        self.workspace_overlay_enabled_model.add_value_changed_fn(
            lambda _model: self._redraw_workspace_overlay()
        )
        self._redraw_workspace_overlay()
        self._dock_task = asyncio.ensure_future(self._dock_into_main_window())

    async def _dock_into_main_window(self) -> None:
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        property_window = ui.Workspace.get_window("Property")
        if property_window is not None and self.window is not None:
            self.window.dock_in(property_window, ui.DockPosition.SAME)
            print(
                "A0509_CONTROL_WINDOW_DOCKED target=Property position=SAME",
                flush=True,
            )
            return
        viewport = ui.Workspace.get_window("Viewport")
        if viewport is not None and self.window is not None:
            self.window.dock_in(viewport, ui.DockPosition.RIGHT, 0.32)
            print(
                "A0509_CONTROL_WINDOW_DOCKED target=Viewport position=RIGHT fallback=true",
                flush=True,
            )
            return
        print("A0509_CONTROL_WINDOW_DOCK_FAILED", flush=True)

    def _build(self) -> None:
        with self.window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=8, height=0):
                    ui.Label("A0509 Control and Data Capture", height=28)
                    with ui.HStack(height=34, spacing=6):
                        ui.Button("Manual", clicked_fn=self._on_manual)
                        ui.Button("Auto Pick + Record", clicked_fn=self._on_auto)
                        ui.Button("Home", clicked_fn=self._on_go_home)
                        ui.Button("Stop", clicked_fn=self.runtime.stop_control)

                    self.status_label = ui.Label(
                        "Ready", height=48, word_wrap=True
                    )

                    self.motion_speed_model = self._slider_row(
                        "Speed x",
                        self.runtime.motion_speed_scale,
                        0.1,
                        4.0,
                        0.01,
                    )
                    self.motion_speed_model.add_value_changed_fn(
                        lambda model: self.runtime.set_motion_speed_scale(
                            model.as_float
                        )
                    )

                    with ui.CollapsableFrame("Home position", collapsed=False):
                        with ui.VStack(spacing=5):
                            ui.Label("Home joint targets (degrees)", height=22)
                            properties = self.runtime.robot.dof_properties
                            home_degrees = np.rad2deg(
                                self.runtime.home_joint_positions_rad
                            )
                            for local_index, (name, dof_index) in enumerate(
                                zip(
                                    self.runtime.ARM_JOINT_NAMES,
                                    self.runtime.arm_indices,
                                )
                            ):
                                lower = float(
                                    np.rad2deg(properties[dof_index]["lower"])
                                )
                                upper = float(
                                    np.rad2deg(properties[dof_index]["upper"])
                                )
                                if (
                                    not np.isfinite(lower)
                                    or not np.isfinite(upper)
                                    or lower >= upper
                                ):
                                    lower, upper = -360.0, 360.0
                                model = self._slider_row(
                                    name,
                                    float(home_degrees[local_index]),
                                    lower,
                                    upper,
                                    0.5,
                                )
                                model.add_value_changed_fn(
                                    lambda value_model, index=local_index: self._set_home_joint_value(
                                        index, value_model.as_float
                                    )
                                )
                                self.home_joint_models.append(model)

                            self.home_gripper_model = self._slider_row(
                                "Grip",
                                self.runtime.home_gripper_closedness,
                                0.0,
                                1.0,
                                0.01,
                            )
                            self.home_gripper_model.add_value_changed_fn(
                                lambda model: setattr(
                                    self.runtime,
                                    "home_gripper_closedness",
                                    float(model.as_float),
                                )
                            )
                            with ui.HStack(height=32, spacing=6):
                                ui.Button(
                                    "Set Current",
                                    clicked_fn=self._on_set_current_home,
                                )
                                ui.Button(
                                    "Save Home",
                                    clicked_fn=self.runtime.save_home_configuration,
                                )
                                ui.Button(
                                    "Move Home",
                                    clicked_fn=self._on_go_home,
                                )
                            ui.Label(
                                str(self.runtime.home_config_path),
                                height=38,
                                word_wrap=True,
                            )

                    with ui.CollapsableFrame("Manual control", collapsed=False):
                        with ui.VStack(spacing=5):
                            with ui.HStack(height=30, spacing=6):
                                ui.Button("Joint", clicked_fn=self._on_joint_source)
                                ui.Button("Cartesian IK", clicked_fn=self._on_cartesian_source)
                                ui.Button("SteamVR", clicked_fn=self._on_steamvr_source)
                                ui.Button("Sync", clicked_fn=self._sync_from_robot)

                            ui.Label("Joint targets (degrees)", height=22)
                            properties = self.runtime.robot.dof_properties
                            current_deg = np.rad2deg(self.runtime.joint_target_rad)
                            for local_index, (name, dof_index) in enumerate(
                                zip(self.runtime.ARM_JOINT_NAMES, self.runtime.arm_indices)
                            ):
                                lower = float(np.rad2deg(properties[dof_index]["lower"]))
                                upper = float(np.rad2deg(properties[dof_index]["upper"]))
                                if not np.isfinite(lower) or not np.isfinite(upper) or lower >= upper:
                                    lower, upper = -360.0, 360.0
                                model = self._slider_row(
                                    name,
                                    float(current_deg[local_index]),
                                    lower,
                                    upper,
                                    0.5,
                                )
                                model.add_value_changed_fn(
                                    lambda value_model, index=local_index: self._set_joint_value(
                                        index, value_model.as_float
                                    )
                                )
                                self.joint_models.append(model)

                            ui.Label("End-effector target (m, degrees)", height=22)
                            cartesian_values = np.concatenate(
                                [
                                    self.runtime.cartesian_target_position_m,
                                    self.runtime.cartesian_target_rpy_deg,
                                ]
                            )
                            cartesian_specs = [
                                ("X", -1.0, 1.0, 0.002),
                                ("Y", -1.0, 1.0, 0.002),
                                ("Z", 0.0, 1.8, 0.002),
                                ("RX", -180.0, 180.0, 0.5),
                                ("RY", -180.0, 180.0, 0.5),
                                ("RZ", -180.0, 180.0, 0.5),
                            ]
                            for index, (label, lower, upper, step) in enumerate(cartesian_specs):
                                model = self._slider_row(
                                    label,
                                    float(cartesian_values[index]),
                                    lower,
                                    upper,
                                    step,
                                )
                                model.add_value_changed_fn(
                                    lambda value_model, axis=index: self._set_cartesian_value(
                                        axis, value_model.as_float
                                    )
                                )
                                self.cartesian_models.append(model)

                            self.gripper_model = self._slider_row(
                                "Grip", self.runtime.manual_gripper_closedness, 0.0, 1.0, 0.01
                            )
                            self.gripper_model.add_value_changed_fn(
                                lambda model: setattr(
                                    self.runtime,
                                    "manual_gripper_closedness",
                                    float(model.as_float),
                                )
                            )
                            ui.Button(
                                "Open Gripper",
                                height=30,
                                clicked_fn=self._on_open_gripper,
                            )
                            ui.Button(
                                "SteamVR Zero",
                                height=30,
                                clicked_fn=self._on_zero_steamvr,
                            )

                            with ui.HStack(height=32, spacing=6):
                                ui.Button(
                                    "Start manual recording",
                                    clicked_fn=self._on_start_manual_recording,
                                )
                                ui.Button(
                                    "Stop recording",
                                    clicked_fn=lambda: self.runtime.stop_recording(
                                        True, "manual_recording_stopped"
                                    ),
                                )

                    with ui.CollapsableFrame("Automatic cube pick", collapsed=False):
                        with ui.VStack(spacing=5):
                            ui.Label("Target cube", height=22)
                            with ui.HStack(height=32, spacing=6):
                                ui.Button(
                                    "Red",
                                    clicked_fn=lambda: self._on_select_target_cube(
                                        "red"
                                    ),
                                )
                                ui.Button(
                                    "Yellow",
                                    clicked_fn=lambda: self._on_select_target_cube(
                                        "yellow"
                                    ),
                                )
                                ui.Button(
                                    "Blue",
                                    clicked_fn=lambda: self._on_select_target_cube(
                                        "blue"
                                    ),
                                )
                            self.target_cube_label = ui.Label("", height=38)
                            ui.Label("Grasp position offset from cube (m)", height=22)
                            for index, label in enumerate(["dX", "dY", "dZ"]):
                                model = self._slider_row(
                                    label,
                                    float(self.runtime.auto_position_offset_m[index]),
                                    -0.30,
                                    0.30,
                                    0.0005 if index == 2 else 0.002,
                                )
                                model.add_value_changed_fn(
                                    lambda value_model, axis=index: self._set_auto_position(
                                        axis, value_model.as_float
                                    )
                                )
                                self.auto_position_models.append(model)

                            ui.Label("Grasp RPY offset from cube (degrees)", height=22)
                            for index, label in enumerate(["dRX", "dRY", "dRZ"]):
                                model = self._slider_row(
                                    label,
                                    float(self.runtime.auto_rpy_offset_deg[index]),
                                    -180.0,
                                    180.0,
                                    0.5,
                                )
                                model.add_value_changed_fn(
                                    lambda value_model, axis=index: self._set_auto_rpy(
                                        axis, value_model.as_float
                                    )
                                )
                                self.auto_rpy_models.append(model)

                            self.pregrasp_model = self._slider_row(
                                "Pre Z", self.runtime.pregrasp_height_m, 0.05, 0.40, 0.005
                            )
                            self.pregrasp_model.add_value_changed_fn(
                                lambda model: setattr(
                                    self.runtime, "pregrasp_height_m", float(model.as_float)
                                )
                            )
                            self.lift_model = self._slider_row(
                                "Lift Z", self.runtime.lift_height_m, 0.05, 0.50, 0.005
                            )
                            self.lift_model.add_value_changed_fn(
                                lambda model: setattr(
                                    self.runtime, "lift_height_m", float(model.as_float)
                                )
                            )
                            ui.Button(
                                "Refresh extracted 6DoF targets",
                                height=30,
                                clicked_fn=self.refresh_target_text,
                            )
                            self.target_label = ui.Label("", height=140, word_wrap=True)

                    with ui.CollapsableFrame(
                        "Automated dataset collection",
                        collapsed=False,
                    ):
                        with ui.VStack(spacing=5):
                            with ui.HStack(height=28, spacing=5):
                                ui.Label("Episodes", width=76)
                                ui.IntField(
                                    model=self.collection_episode_model,
                                    width=92,
                                )
                                ui.Label("Seed", width=48)
                                ui.IntField(
                                    model=self.collection_seed_model,
                                    width=112,
                                )
                            ui.Label(
                                "Randomized cube center bounds (world meters)",
                                height=22,
                            )
                            with ui.HStack(height=28, spacing=5):
                                ui.Label("X min", width=48)
                                ui.FloatField(
                                    model=self.collection_x_min_model,
                                    width=82,
                                )
                                ui.Label("X max", width=48)
                                ui.FloatField(
                                    model=self.collection_x_max_model,
                                    width=82,
                                )
                            with ui.HStack(height=28, spacing=5):
                                ui.Label("Y min", width=48)
                                ui.FloatField(
                                    model=self.collection_y_min_model,
                                    width=82,
                                )
                                ui.Label("Y max", width=48)
                                ui.FloatField(
                                    model=self.collection_y_max_model,
                                    width=82,
                                )
                            with ui.HStack(height=28, spacing=5):
                                ui.Label("Min gap", width=66)
                                ui.FloatField(
                                    model=self.collection_spacing_model,
                                    width=82,
                                )
                                ui.Label("Settle s", width=62)
                                ui.FloatField(
                                    model=self.collection_settle_seconds_model,
                                    width=82,
                                )
                            with ui.HStack(height=26, spacing=6):
                                ui.CheckBox(
                                    model=self.workspace_overlay_enabled_model,
                                    width=22,
                                )
                                ui.Label(
                                    "Show workspace overlay in Viewport",
                                    height=24,
                                )
                            with ui.HStack(height=32, spacing=6):
                                ui.Button(
                                    "Start Collection",
                                    clicked_fn=self._on_start_collection,
                                )
                                ui.Button(
                                    "Stop Collection",
                                    clicked_fn=self._on_stop_collection,
                                )
                            self.collection_status_label = ui.Label(
                                "Collection idle",
                                height=88,
                                word_wrap=True,
                            )

                    with ui.CollapsableFrame("Recorder", collapsed=False):
                        with ui.VStack(spacing=4):
                            ui.Label(
                                (
                                    "RGB + state + target + 7D delta action"
                                    if self.runtime.cameras
                                    else "State + target + 7D delta action; images are deferred"
                                ),
                                height=22,
                            )
                            ui.Label("Recording output directory", height=22)
                            with ui.HStack(height=30, spacing=5):
                                ui.StringField(model=self.output_path_model)
                                ui.Button(
                                    "Browse...",
                                    width=84,
                                    clicked_fn=self._on_browse_recording_path,
                                    tooltip="Select recording output directory",
                                )
                            ui.Label("Language instruction", height=22)
                            ui.StringField(
                                model=self.instruction_model,
                                height=28,
                            )
                            ui.Button(
                                "Apply Recorder Settings",
                                height=30,
                                clicked_fn=self._on_apply_recorder_settings,
                            )
        self.refresh_target_text()

    def update(self) -> None:
        recorder_status = self.runtime.recorder.status
        plan = self.runtime.last_plan_stats or {}
        self.status_label.text = (
            f"Mode: {self.runtime.mode}/{self.runtime.manual_source} | "
            f"Phase: {self.runtime.phase} | Speed: {self.runtime.motion_speed_scale:.2f}x\n"
            f"{self.runtime.status_message}\n"
            f"Saved: {recorder_status['written']} | Queue: {recorder_status['queue_depth']} | "
            f"Dropped: {recorder_status['dropped']} | Plan actions: {plan.get('trajectory_actions', '-')}"
        )
        if self.collection_status_label is not None:
            collection = self.runtime.collection_status
            self.collection_status_label.text = (
                f"Phase: {collection['phase']} | "
                f"Episode: {collection['completed']}/{collection['requested']} | "
                f"Target: {collection['current_target_color'] or '-'}\n"
                f"Success: {collection['successes']} | "
                f"Failure: {collection['failures']} | "
                f"Rejected layouts: {collection['layout_rejections']}\n"
                f"Manifest: {collection['manifest_path'] or '-'}"
            )
        if self.runtime.collection_active:
            self.instruction_model.set_value(self.runtime.instruction)

    def refresh_target_text(self) -> None:
        if self.target_label is None:
            return
        if self.target_cube_label is not None:
            self.target_cube_label.text = (
                f"Selected: {self.runtime.target_cube_color.upper()}\n"
                f"{self.runtime.target_cube_prim_path}"
            )
        targets = self.runtime.extract_cube_grasp_targets()
        lines = [
            f"target: {self.runtime.target_cube_color} | "
            f'instruction: "{self.runtime.instruction}"'
        ]
        for name in ["pregrasp", "grasp", "lift"]:
            target = targets[name]
            pose = np.concatenate([target["position_m"], target["rpy_deg"]])
            lines.append(f"{name}: " + ", ".join(f"{value:.3f}" for value in pose))
        ik = self.runtime.validate_auto_targets()
        lines.append("IK: " + ", ".join(f"{name}={ok}" for name, ok in ik.items()))
        cube_width = self.runtime._cube_grasp_width_m()
        if cube_width is not None:
            lines.append(
                "Grasp width: "
                f"cube={cube_width:.3f} m, "
                f"gripper={self.runtime.max_gripper_opening_m:.3f} m, "
                f"compatible={self.runtime._grasp_geometry_compatible()}"
            )
        self.target_label.text = "\n".join(lines)

    def close(self) -> None:
        if self._folder_picker is not None:
            self._folder_picker.destroy()
            self._folder_picker = None
        if self._dock_task is not None and not self._dock_task.done():
            self._dock_task.cancel()
        self._dock_task = None
        if self._workspace_draw is not None:
            self._workspace_draw.clear_lines()
            self._workspace_draw = None
        self.window.visible = False

    def _redraw_workspace_overlay(self) -> None:
        if self._workspace_draw is None:
            from isaacsim.util.debug_draw import _debug_draw

            self._workspace_draw = (
                _debug_draw.acquire_debug_draw_interface()
            )
        self._workspace_draw.clear_lines()
        if not self.workspace_overlay_enabled_model.as_bool:
            print("A0509_WORKSPACE_OVERLAY visible=false", flush=True)
            return

        x_min = float(self.collection_x_min_model.as_float)
        x_max = float(self.collection_x_max_model.as_float)
        y_min = float(self.collection_y_min_model.as_float)
        y_max = float(self.collection_y_max_model.as_float)
        if x_min >= x_max or y_min >= y_max:
            print(
                "A0509_WORKSPACE_OVERLAY skipped=invalid_bounds "
                f"x=({x_min},{x_max}) y=({y_min},{y_max})",
                flush=True,
            )
            return

        z = TABLE_SURFACE_Z_M + 0.003
        starts: list[tuple[float, float, float]] = []
        ends: list[tuple[float, float, float]] = []
        colors: list[tuple[float, float, float, float]] = []
        sizes: list[float] = []

        def add_line(
            start: tuple[float, float, float],
            end: tuple[float, float, float],
            color: tuple[float, float, float, float],
            size: float,
        ) -> None:
            starts.append(start)
            ends.append(end)
            colors.append(color)
            sizes.append(size)

        boundary_color = (0.05, 0.88, 1.0, 1.0)
        grid_color = (0.10, 0.55, 0.95, 0.28)
        center_color = (1.0, 0.82, 0.10, 0.9)
        corners = (
            (x_min, y_min, z),
            (x_max, y_min, z),
            (x_max, y_max, z),
            (x_min, y_max, z),
        )
        for index in range(len(corners)):
            add_line(
                corners[index],
                corners[(index + 1) % len(corners)],
                boundary_color,
                4.0,
            )

        for index in range(1, 6):
            fraction = index / 6.0
            x = x_min + (x_max - x_min) * fraction
            y = y_min + (y_max - y_min) * fraction
            add_line(
                (x, y_min, z),
                (x, y_max, z),
                grid_color,
                1.0,
            )
            add_line(
                (x_min, y, z),
                (x_max, y, z),
                grid_color,
                1.0,
            )

        center_x = (x_min + x_max) / 2.0
        center_y = (y_min + y_max) / 2.0
        add_line(
            (center_x, y_min, z),
            (center_x, y_max, z),
            center_color,
            2.0,
        )
        add_line(
            (x_min, center_y, z),
            (x_max, center_y, z),
            center_color,
            2.0,
        )
        self._workspace_draw.draw_lines(starts, ends, colors, sizes)
        print(
            "A0509_WORKSPACE_OVERLAY "
            f"visible=true x=({x_min:.4f},{x_max:.4f}) "
            f"y=({y_min:.4f},{y_max:.4f}) z={z:.4f} "
            f"lines={len(starts)}",
            flush=True,
        )

    def _slider_row(
        self,
        label: str,
        value: float,
        minimum: float,
        maximum: float,
        step: float,
    ) -> ui.SimpleFloatModel:
        model = ui.SimpleFloatModel(float(value))
        with ui.HStack(height=24, spacing=5):
            ui.Label(label, width=54)
            ui.FloatSlider(
                model=model,
                min=float(minimum),
                max=float(maximum),
                step=float(step),
            )
            ui.FloatField(model=model, width=82)
        return model

    def _on_manual(self) -> None:
        self.runtime.set_manual_mode()
        self._sync_from_robot()
        print(
            "A0509_UI_CONTROL mode=manual "
            f"source={self.runtime.manual_source}",
            flush=True,
        )

    def _on_auto(self) -> None:
        if self._on_apply_recorder_settings():
            self.runtime.start_auto()
        self.refresh_target_text()

    def _on_start_manual_recording(self) -> None:
        if self._on_apply_recorder_settings():
            self.runtime.start_manual_recording()

    def _on_start_collection(self) -> None:
        if not self._on_apply_recorder_settings():
            return
        physics_dt = float(self.runtime.stage_clock.get_physics_dt())
        settle_steps = max(
            1,
            int(
                round(
                    max(
                        0.0,
                        self.collection_settle_seconds_model.as_float,
                    )
                    / physics_dt
                )
            ),
        )
        config = CollectionConfig(
            episode_count=self.collection_episode_model.as_int,
            seed=self.collection_seed_model.as_int,
            x_min_m=self.collection_x_min_model.as_float,
            x_max_m=self.collection_x_max_model.as_float,
            y_min_m=self.collection_y_min_model.as_float,
            y_max_m=self.collection_y_max_model.as_float,
            min_spacing_m=self.collection_spacing_model.as_float,
            settle_steps=settle_steps,
        )
        self.runtime.start_automated_collection(config)
        self.update()

    def _on_stop_collection(self) -> None:
        self.runtime.stop_automated_collection("user_stop")
        self.update()

    def _on_select_target_cube(self, color: str) -> None:
        if self.runtime.select_target_cube(color):
            self.instruction_model.set_value(self.runtime.instruction)
        self.refresh_target_text()

    def _on_open_gripper(self) -> None:
        self.runtime.open_gripper()
        if self.gripper_model is not None:
            self.gripper_model.set_value(0.0)

    def _on_apply_recorder_settings(self) -> bool:
        if not self.runtime.set_recording_output_root(
            self.output_path_model.as_string
        ):
            return False
        self.output_path_model.set_value(str(self.runtime.recorder.output_root))
        if not self.runtime.set_language_instruction(
            self.instruction_model.as_string
        ):
            return False
        self.instruction_model.set_value(self.runtime.instruction)
        self.runtime.status_message = (
            f'Recorder ready: "{self.runtime.instruction}"'
        )
        return True

    def _on_browse_recording_path(self) -> None:
        from omni.kit.window.filepicker import FilePickerDialog

        if (
            self.runtime.collection_active
            or self.runtime.recorder.is_recording
        ):
            self.runtime.status_message = (
                "Stop automated collection and recording before changing "
                "the output directory"
            )
            return
        if self._folder_picker is None:
            self._folder_picker = FilePickerDialog(
                "Select recording output directory",
                allow_multi_selection=False,
                apply_button_label="Select Folder",
                click_apply_handler=self._on_folder_selected,
                click_cancel_handler=self._on_folder_picker_canceled,
                item_filter_fn=lambda item: item.is_folder,
                enable_versioning_pane=False,
            )
        self._folder_picker.show(str(self.runtime.recorder.output_root))

    def _on_folder_selected(self, filename: str, directory: str) -> None:
        selected_path = Path(directory)
        if filename:
            selected_path /= filename
        self.output_path_model.set_value(str(selected_path))
        self._on_apply_recorder_settings()
        if self._folder_picker is not None:
            self._folder_picker.hide()

    def _on_folder_picker_canceled(self, _filename: str, _directory: str) -> None:
        if self._folder_picker is not None:
            self._folder_picker.hide()

    def _on_set_current_home(self) -> None:
        if self.runtime.set_home_from_current():
            self._sync_home_models()

    def _on_go_home(self) -> None:
        self.runtime.start_home_motion()

    def _set_home_joint_value(self, index: int, value_degrees: float) -> None:
        self.runtime.home_joint_positions_rad[index] = np.deg2rad(value_degrees)

    def _sync_home_models(self) -> None:
        for model, value in zip(
            self.home_joint_models,
            np.rad2deg(self.runtime.home_joint_positions_rad),
        ):
            model.set_value(float(value))
        if self.home_gripper_model is not None:
            self.home_gripper_model.set_value(
                float(self.runtime.home_gripper_closedness)
            )

    def _on_joint_source(self) -> None:
        self.runtime.set_manual_source("joint")
        self._sync_from_robot()
        print("A0509_UI_CONTROL source=joint", flush=True)

    def _on_cartesian_source(self) -> None:
        self.runtime.set_manual_source("cartesian")
        self._sync_from_robot()
        print("A0509_UI_CONTROL source=cartesian", flush=True)

    def _on_steamvr_source(self) -> None:
        self.runtime.set_manual_source("steamvr")
        self._sync_from_robot()
        print("A0509_UI_CONTROL source=steamvr", flush=True)

    def _on_zero_steamvr(self) -> None:
        ok = self.runtime.zero_steamvr_tracker()
        print(f"A0509_UI_STEAMVR_ZERO success={ok}", flush=True)

    def _sync_from_robot(self) -> None:
        self.runtime.sync_manual_targets_from_robot()
        for model, value in zip(
            self.joint_models, np.rad2deg(self.runtime.joint_target_rad)
        ):
            model.set_value(float(value))
        cartesian = np.concatenate(
            [
                self.runtime.cartesian_target_position_m,
                self.runtime.cartesian_target_rpy_deg,
            ]
        )
        for model, value in zip(self.cartesian_models, cartesian):
            model.set_value(float(value))
        if self.gripper_model is not None:
            self.gripper_model.set_value(self.runtime.manual_gripper_closedness)

    def _set_joint_value(self, index: int, value_deg: float) -> None:
        self.runtime.joint_target_rad[index] = np.deg2rad(value_deg)
        print(
            "A0509_UI_JOINT_TARGET "
            f"joint={self.runtime.ARM_JOINT_NAMES[index]} "
            f"target_deg={value_deg:.3f}",
            flush=True,
        )

    def _set_cartesian_value(self, index: int, value: float) -> None:
        if index < 3:
            self.runtime.cartesian_target_position_m[index] = value
        else:
            self.runtime.cartesian_target_rpy_deg[index - 3] = value
        axis_names = ("x", "y", "z", "rx", "ry", "rz")
        print(
            "A0509_UI_CARTESIAN_TARGET "
            f"axis={axis_names[index]} target={value:.4f}",
            flush=True,
        )

    def _set_auto_position(self, index: int, value: float) -> None:
        self.runtime.auto_position_offset_m[index] = value

    def _set_auto_rpy(self, index: int, value: float) -> None:
        self.runtime.auto_rpy_offset_deg[index] = value


def print_smoke_report(report: Mapping[str, Any]) -> None:
    print("A0509_CONTROL_SMOKE_REPORT=" + json.dumps(report, indent=2), flush=True)

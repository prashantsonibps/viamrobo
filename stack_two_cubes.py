"""Detect two cubes and stack them at a rotated destination.

The two highest-confidence, spatially distinct block detections are projected
onto the calibrated tabletop plane. Their midpoint is rotated counterclockwise
around the arm/world origin to produce one fixed stack position.

Motion is disabled by default:

    python stack_two_cubes.py

After checking the printed pick and place poses:

    VIAM_EXECUTE=1 python stack_two_cubes.py
"""

import asyncio
import math
import os

from viam.components.arm import Arm
from viam.components.camera import Camera
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.common import Pose
from viam.robot.client import RobotClient
from viam.services.vision import VisionClient

from detect_and_pick import (
    CAMERA_NAME,
    MIN_CONFIDENCE,
    TARGET_CLASS,
    VISION_NAME,
    transform_camera_point,
    with_retries,
)
from pick_and_place import (
    ARM_NAME,
    GRASP,
    GRIPPER_TIMEOUT_SECONDS,
    GRIPPER_NAME,
    MACHINE_ADDRESS,
    PICK_POSE,
    connect_options,
    execute_pick_place,
    move_to,
)

LOGGER = getLogger(__name__)

STACK_COUNT = 2
STACK_ROTATION_DEG = float(os.environ.get("VIAM_STACK_ROTATION_DEG", "60"))
BLOCK_HEIGHT_MM = float(os.environ.get("VIAM_BLOCK_HEIGHT_MM", "30"))
PICK_LOWERING_MM = float(os.environ.get("VIAM_PICK_LOWERING_MM", "32"))
EXECUTE_MOTION = os.environ.get("VIAM_EXECUTE", "0") == "1"

# Multiple detector boxes can describe the same cube. Centers closer than this
# are treated as one physical cube.
DEDUPE_DISTANCE_MM = float(os.environ.get("VIAM_DEDUPE_DISTANCE_MM", "15"))

# Guardrails for this calibrated tabletop workspace.
MIN_STACK_CLEARANCE_MM = 100.0
MAX_HORIZONTAL_RADIUS_MM = 700.0
BETWEEN_CUBES_SETTLE_SECONDS = 1.0
OBSERVATION_SETTLE_SECONDS = 1.0

# A known reachable pose from which the camera calibration previously located
# both source cubes correctly. Move here before every live detection so wrist-
# mounted camera geometry is repeatable across demo rounds.
OBSERVATION_POSE = Pose(
    x=float(os.environ.get("VIAM_OBSERVATION_X_MM", "554.58")),
    y=float(os.environ.get("VIAM_OBSERVATION_Y_MM", "80.54")),
    z=float(os.environ.get("VIAM_OBSERVATION_Z_MM", "412.48")),
    **GRASP,
)


def planar_distance(a: Pose, b: Pose) -> float:
    """Return XY distance between two poses in millimeters."""
    return math.hypot(a.x - b.x, a.y - b.y)


async def detect_distinct_cubes(machine, camera: Camera, vision: VisionClient):
    """Return the strongest spatially distinct cube detections and pick poses."""
    detections = await with_retries(
        lambda: vision.get_detections_from_camera(CAMERA_NAME, timeout=25),
        "get_detections_from_camera",
    )
    candidates = [
        detection
        for detection in detections
        if detection.confidence >= MIN_CONFIDENCE
        and (not TARGET_CLASS or detection.class_name == TARGET_CLASS)
    ]
    candidates.sort(key=lambda detection: detection.confidence, reverse=True)

    props = await with_retries(lambda: camera.get_properties(), "get_properties")
    intr = props.intrinsic_parameters
    origin = await transform_camera_point(machine, 0.0, 0.0, 0.0)

    distinct = []
    for detection in candidates:
        u = (detection.x_min + detection.x_max) / 2
        v = (detection.y_min + detection.y_max) / 2
        ray_x = (u - intr.center_x_px) / intr.focal_x_px
        ray_y = (v - intr.center_y_px) / intr.focal_y_px
        ray_point = await transform_camera_point(
            machine, ray_x * 1000.0, ray_y * 1000.0, 1000.0
        )

        dz = ray_point.z - origin.z
        if abs(dz) < 1e-6:
            continue
        scale = (PICK_POSE.z - origin.z) / dz
        pose = Pose(
            x=origin.x + scale * (ray_point.x - origin.x),
            y=origin.y + scale * (ray_point.y - origin.y),
            # Keep the calibrated projection plane for XY, but lower the actual
            # gripper command to account for the observed vertical offset.
            z=PICK_POSE.z - PICK_LOWERING_MM,
            **GRASP,
        )

        if any(planar_distance(pose, existing_pose) < DEDUPE_DISTANCE_MM
               for _, existing_pose in distinct):
            continue

        distinct.append((detection, pose))
        if len(distinct) == STACK_COUNT:
            break

    return distinct


def stack_base_from_midpoint(cubes) -> Pose:
    """Rotate the midpoint of the detected cubes around the arm/world origin."""
    center_x = sum(pose.x for _, pose in cubes) / len(cubes)
    center_y = sum(pose.y for _, pose in cubes) / len(cubes)
    angle = math.radians(STACK_ROTATION_DEG)
    return Pose(
        x=center_x * math.cos(angle) - center_y * math.sin(angle),
        y=center_x * math.sin(angle) + center_y * math.cos(angle),
        z=PICK_POSE.z - PICK_LOWERING_MM,
        **GRASP,
    )


def validate_plan(cubes, stack_base: Pose) -> None:
    """Reject an incomplete or obviously unsafe stacking plan."""
    if len(cubes) != STACK_COUNT:
        raise RuntimeError(
            f"Need {STACK_COUNT} distinct cubes, but found {len(cubes)}. "
            "Separate both cubes and keep them fully visible."
        )

    radius = math.hypot(stack_base.x, stack_base.y)
    if radius > MAX_HORIZONTAL_RADIUS_MM:
        raise RuntimeError(
            f"Stack target radius {radius:.1f} mm exceeds the configured "
            f"{MAX_HORIZONTAL_RADIUS_MM:.1f} mm workspace limit"
        )

    nearest_pick = min(planar_distance(stack_base, pose) for _, pose in cubes)
    if nearest_pick < MIN_STACK_CLEARANCE_MM:
        raise RuntimeError(
            f"Stack target is only {nearest_pick:.1f} mm from a source cube"
        )


async def main() -> None:
    machine = await RobotClient.at_address(MACHINE_ADDRESS, connect_options())
    try:
        camera = Camera.from_robot(machine, CAMERA_NAME)
        vision = VisionClient.from_robot(machine, VISION_NAME)
        arm = None
        gripper = None
        if EXECUTE_MOTION:
            arm = Arm.from_robot(machine, ARM_NAME)
            gripper = Gripper.from_robot(machine, GRIPPER_NAME)
            await gripper.open(timeout=GRIPPER_TIMEOUT_SECONDS)
            await move_to(arm, OBSERVATION_POSE, "CAMERA OBSERVATION")
            await asyncio.sleep(OBSERVATION_SETTLE_SECONDS)

        cubes = await detect_distinct_cubes(machine, camera, vision)
        if len(cubes) != STACK_COUNT:
            validate_plan(cubes, PICK_POSE)

        stack_base = stack_base_from_midpoint(cubes)
        validate_plan(cubes, stack_base)

        for index, (detection, pick_pose) in enumerate(cubes, start=1):
            place_z = stack_base.z + (index - 1) * BLOCK_HEIGHT_MM
            LOGGER.info(
                "CUBE %d: class='%s' conf=%.2f PICK=(%.1f, %.1f, %.1f) "
                "PLACE=(%.1f, %.1f, %.1f)",
                index,
                detection.class_name,
                detection.confidence,
                pick_pose.x,
                pick_pose.y,
                pick_pose.z,
                stack_base.x,
                stack_base.y,
                place_z,
            )

        LOGGER.info(
            "Stack target is %.1f degrees counterclockwise around the arm base; "
            "cube height %.1f mm; grasp lowered %.1f mm",
            STACK_ROTATION_DEG,
            BLOCK_HEIGHT_MM,
            PICK_LOWERING_MM,
        )

        if not EXECUTE_MOTION:
            LOGGER.info(
                "PREVIEW ONLY (no motion). Rerun with VIAM_EXECUTE=1 after "
                "confirming both pick poses and the stack target."
            )
            return

        assert arm is not None and gripper is not None
        for index, (_, pick_pose) in enumerate(cubes):
            place_pose = Pose(
                x=stack_base.x,
                y=stack_base.y,
                z=stack_base.z + index * BLOCK_HEIGHT_MM,
                **GRASP,
            )
            LOGGER.info("STACKING CUBE %d/%d", index + 1, STACK_COUNT)
            await execute_pick_place(
                arm,
                gripper,
                pick_pose,
                place_pose,
                require_grab=True,
            )
            if index + 1 < STACK_COUNT:
                await asyncio.sleep(BETWEEN_CUBES_SETTLE_SECONDS)

        LOGGER.info("TWO-CUBE STACK COMPLETE")
    finally:
        await machine.close()


if __name__ == "__main__":
    asyncio.run(main())

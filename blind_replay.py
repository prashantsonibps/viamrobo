"""Camera-free two-cube unstack/restack demo.

This replays coordinates captured from a successful vision-guided round:

1. Unstack the top cube to source slot B.
2. Unstack the base cube to source slot A.
3. Raise the arm to a one-foot flourish pose.
4. Move source A to the tower base.
5. Move source B onto the tower.
6. Raise the arm and repeat.

Set VIAM_REPLAY_CYCLES=0 to repeat until interrupted with Ctrl+C.
"""

import asyncio
import os

from viam.components.arm import Arm
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.common import Pose
from viam.robot.client import RobotClient

from pick_and_place import (
    ARM_NAME,
    GRASP,
    GRIPPER_NAME,
    MACHINE_ADDRESS,
    connect_options,
    execute_pick_place,
    move_to,
)

LOGGER = getLogger(__name__)

BLOCK_HEIGHT_MM = 30.0
TABLE_GRASP_Z_MM = 180.7491

# Saved source slots from the successful camera-guided demo.
SOURCE_A = Pose(x=626.9, y=116.3, z=TABLE_GRASP_Z_MM, **GRASP)
SOURCE_B = Pose(x=590.4, y=198.6, z=TABLE_GRASP_Z_MM, **GRASP)

# New tower position: 400 mm inward along Y from the original Y=605.8.
NEW_TOWER_BASE = Pose(x=168.0, y=205.8, z=TABLE_GRASP_Z_MM, **GRASP)

# Verified reachable and approximately one foot above the tabletop grasp level.
SHOW_POSE = Pose(x=350.0, y=250.0, z=485.55, **GRASP)

TRANSFER_SETTLE_SECONDS = 0.5
SHOW_PAUSE_SECONDS = 1.0
CONNECT_RETRY_SECONDS = 5.0


def tower_top(base: Pose) -> Pose:
    """Return the grasp pose for the upper cube."""
    return Pose(
        x=base.x,
        y=base.y,
        z=base.z + BLOCK_HEIGHT_MM,
        o_x=base.o_x,
        o_y=base.o_y,
        o_z=base.o_z,
        theta=base.theta,
    )


async def transfer(
    arm: Arm,
    gripper: Gripper,
    source: Pose,
    destination: Pose,
    label: str,
) -> None:
    """Move one cube between fixed poses and require grasp confirmation."""
    LOGGER.info(
        "%s: (%.1f, %.1f, %.1f) -> (%.1f, %.1f, %.1f)",
        label,
        source.x,
        source.y,
        source.z,
        destination.x,
        destination.y,
        destination.z,
    )
    await execute_pick_place(
        arm,
        gripper,
        source,
        destination,
        require_grab=True,
    )
    await asyncio.sleep(TRANSFER_SETTLE_SECONDS)


async def run_cycle(
    arm: Arm,
    gripper: Gripper,
    current_tower_base: Pose,
    cycle_number: int,
) -> None:
    """Unstack the current tower and rebuild it at NEW_TOWER_BASE."""
    LOGGER.info("=== REPLAY CYCLE %d: UNSTACK ===", cycle_number)
    await transfer(
        arm,
        gripper,
        tower_top(current_tower_base),
        SOURCE_B,
        "TOP -> SOURCE B",
    )
    await transfer(
        arm,
        gripper,
        current_tower_base,
        SOURCE_A,
        "BASE -> SOURCE A",
    )

    await move_to(arm, SHOW_POSE, "HIGH FLOURISH")
    await asyncio.sleep(SHOW_PAUSE_SECONDS)

    LOGGER.info("=== REPLAY CYCLE %d: RESTACK ===", cycle_number)
    await transfer(
        arm,
        gripper,
        SOURCE_A,
        NEW_TOWER_BASE,
        "SOURCE A -> BASE",
    )
    await transfer(
        arm,
        gripper,
        SOURCE_B,
        tower_top(NEW_TOWER_BASE),
        "SOURCE B -> TOP",
    )

    await move_to(arm, SHOW_POSE, "HIGH FLOURISH")
    await asyncio.sleep(SHOW_PAUSE_SECONDS)
    LOGGER.info("=== REPLAY CYCLE %d COMPLETE ===", cycle_number)


async def connect_with_retry() -> RobotClient:
    """Wait for the machine before a cycle, without retrying physical steps."""
    while True:
        try:
            return await RobotClient.at_address(MACHINE_ADDRESS, connect_options())
        except Exception as exc:  # noqa: BLE001 - retry connection only
            LOGGER.warning(
                "Machine unavailable (%s); retrying connection in %.1fs",
                type(exc).__name__,
                CONNECT_RETRY_SECONDS,
            )
            await asyncio.sleep(CONNECT_RETRY_SECONDS)


async def main() -> None:
    cycles = int(os.environ.get("VIAM_REPLAY_CYCLES", "1"))
    initial_tower = Pose(
        x=float(os.environ.get("VIAM_INITIAL_TOWER_X_MM", str(NEW_TOWER_BASE.x))),
        y=float(os.environ.get("VIAM_INITIAL_TOWER_Y_MM", str(NEW_TOWER_BASE.y))),
        z=TABLE_GRASP_Z_MM,
        **GRASP,
    )

    current_tower = initial_tower
    cycle_number = 1
    while cycles == 0 or cycle_number <= cycles:
        machine = await connect_with_retry()
        try:
            arm = Arm.from_robot(machine, ARM_NAME)
            gripper = Gripper.from_robot(machine, GRIPPER_NAME)
            await run_cycle(arm, gripper, current_tower, cycle_number)
        finally:
            await machine.close()
        current_tower = NEW_TOWER_BASE
        cycle_number += 1


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        LOGGER.info("Replay stopped by user")

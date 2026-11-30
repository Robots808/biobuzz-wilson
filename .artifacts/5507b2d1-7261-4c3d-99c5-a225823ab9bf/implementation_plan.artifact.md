# Implementation Plan - Fix Auto-Align Inconsistency

The robot's auto-align is inconsistent because the Yaw correction sign is currently inverted, and the movement is "Robot-Centric," which causes errors to "mix" when the robot is at an angle. This plan fixes the logic and provides instructions for calibrating the Limelight's physical offset.

## User Review Required

> [!IMPORTANT]
> **Limelight Web UI Settings**: For this code to work accurately, you must update the Limelight's internal 3D settings via its web dashboard:
> 1. **Mounting Pitch**: Set to **11.97**.
> 2. **Camera Transform**: You must enter the `X`, `Y`, and `Z` offsets of the camera relative to the **center of your robot**. If the camera is not at the exact center, the robot will always stop with an offset.

## Proposed Changes

### [TeleopIntake.java](file:///C:/Users/Espor/StudioProjects/FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TeleopIntake.java)

#### [MODIFY] [TeleopIntake.java](file:///C:/Users/Espor/StudioProjects/FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TeleopIntake.java)
- **Fix Yaw Sign**: Flip the sign of `rx` to properly turn toward parallel.
- **Improve Logic**:
    - Adjust the strafe gain to be more stable.
    - Add a "straighten first" bias so the robot reaches a parallel heading before finalizing lateral alignment, which reduces the "starting position" inconsistency.

## Verification Plan

### Manual Verification
1. Deploy the code.
2. Place the robot at various angles (e.g., 30 degrees left/right) relative to AprilTag 24.
3. Hold the Align button and verify:
    - The robot turns toward parallel (not away).
    - The robot centers itself on the tag consistently regardless of starting angle.
    - The robot stops 50 inches away.

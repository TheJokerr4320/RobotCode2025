# RobotCode2025: Team 4320 The Joker

Swerve drivetrain code for our 2025 robot, rebuilt from scratch. Only the swerve is left on the robot, so only the swerve is in the code.

## Hardware this code expects

| Part | What |
|---|---|
| Swerve modules | REV MAXSwerve (x4) |
| Drive motors | NEO + SPARK MAX (x4) |
| Turning motors | NEO + SPARK MAX (x4) |
| Absolute encoders | REV Through Bore, plugged into each **turning** SPARK MAX |
| Gyro | navX on the roboRIO MXP port |
| Controller | Xbox controller, Driver Station USB port 0 |

Software: WPILib 2026.2.1, REVLib 2026.0.5, Studica (navX) 2026.0.0.

## Before the first drive

All of these values are in [`Constants.java`](src/main/java/frc/robot/Constants.java) and marked `TODO`.

1. **CAN IDs.** Set the 8 SPARK MAX IDs in `DriveConstants`.
2. **Driving pinion.** Set `kDrivingMotorPinionTeeth` (12, 13 or 14).
3. **Chassis size.** Set `kTrackWidth` (left wheel to right wheel) and `kWheelBase` (front wheel to back wheel), measured between wheel centers.
4. **Encoder zeroing.** Each module's Through Bore encoder must be zeroed with REV's MAXSwerve calibration (REV Hardware Client, or the calibration jig). After that, the chassis offsets in `DriveConstants` are already correct.
5. **Through Bore V1 or V2.** The code assumes V1. If you have the V2 encoder, change the preset in [`Configs.java`](src/main/java/frc/robot/Configs.java).

## Controls (driver Xbox, port 0)

| Input | Action |
|---|---|
| Left stick | Drive (field-relative) |
| Right stick left/right | Rotate |
| D-pad up / down | Drive forward / backward (30% speed) |
| D-pad right / left | Drive right / left (30% speed) |
| Hold left bumper | Robot-relative driving |
| Hold right bumper | Slow mode (40%) |
| Hold X | Lock wheels in an X |
| Start | Set "forward" to where the robot faces now |

## Checking it on the dashboard

The code publishes these values to SmartDashboard / Elastic under `Swerve/`:

- Each module's raw absolute encoder angle and current angle.
- The robot heading.
- Whether the gyro is connected.

Module states are also published to `Swerve/MeasuredStates` and `Swerve/DesiredStates`, which AdvantageScope's swerve view can read.

## Build and deploy

Open the folder in **WPILib VS Code 2026** and use *WPILib: Deploy Robot Code*, or run this from a terminal:

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2026\jdk"
.\gradlew.bat deploy
```

The roboRIO must be imaged for 2026.

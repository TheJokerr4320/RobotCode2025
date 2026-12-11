// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * All the numbers that describe our robot live here.
 *
 * <p>Robot: Team 4320 "The Joker" 2025 swerve drivetrain. REV MAXSwerve modules, each with a NEO
 * driving motor, a NEO turning motor, two SPARK MAX controllers, and a REV Through Bore encoder
 * plugged into the turning SPARK MAX. Gyro: navX on the roboRIO MXP port.
 *
 * <p>Anything marked "TODO" still needs the real value from the robot.
 */
public final class Constants {
  public static final class DriveConstants {
    // ------------------------------------------------------------------
    //  SPARK MAX CAN IDs  (TODO: replace with the real IDs from the robot)
    // ------------------------------------------------------------------
    public static final int kFrontLeftDrivingCanId = 11;
    public static final int kFrontLeftTurningCanId = 10;

    public static final int kFrontRightDrivingCanId = 15;
    public static final int kFrontRightTurningCanId = 14;

    public static final int kRearLeftDrivingCanId = 13;
    public static final int kRearLeftTurningCanId = 12;

    public static final int kRearRightDrivingCanId = 17;
    public static final int kRearRightTurningCanId = 16;

    // ------------------------------------------------------------------
    //  Speed limits. These are the speeds we ALLOW, not the robot's true maximum.
    // ------------------------------------------------------------------
    public static final double kMaxSpeedMetersPerSecond = 4.8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // ------------------------------------------------------------------
    //  Chassis size (TODO: measure). Distances are between the CENTERS of the wheels.
    // ------------------------------------------------------------------
    // Left wheel to right wheel
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    // Front wheel to back wheel
    public static final double kWheelBase = Units.inchesToMeters(26.5);

    // Module order everywhere in this code: front-left, front-right, rear-left, rear-right.
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // How each module is rotated relative to the chassis, in radians. These are REV's standard
    // MAXSwerve values and are correct if every module's absolute encoder was zeroed with the
    // REV calibration tool (or REV Hardware Client) with the module in REV's reference position.
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kRearLeftChassisAngularOffset = Math.PI;
    public static final double kRearRightChassisAngularOffset = Math.PI / 2;

    // Set to true if the robot turns the wrong way / field-relative driving is mirrored.
    public static final boolean kGyroReversed = false;

    // Joystick multiplier while the "slow mode" button is held.
    public static final double kSlowModeScale = 0.4;
  }

  public static final class ModuleConstants {
    // The MAXSwerve driving pinion: 12T, 13T or 14T (TODO: check on the robot).
    // More teeth = faster robot.
    public static final int kDrivingMotorPinionTeeth = 14;

    // Calculations for the driving motor's conversion factors and feedforward.
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = Units.inchesToMeters(3);
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear,
    // 15 teeth on the bevel pinion.
    public static final double kDrivingMotorReduction =
        (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    // Wheel free speed in meters per second.
    public static final double kDriveWheelFreeSpeedMetersPerSecond =
        (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters) / kDrivingMotorReduction;

    public static final int kDrivingMotorCurrentLimit = 50; // amps
    public static final int kTurningMotorCurrentLimit = 20; // amps
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }
}

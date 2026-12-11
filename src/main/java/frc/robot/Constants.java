// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

// all the numbers for the robot go here
// 4320 the joker 2025 swerve: 4 rev maxswerve modules (neo + spark max for driving, neo + spark max
// for turning, through bore encoder plugged into the turning spark max), navx on the mxp port
// anything with a TODO still needs the real value from the robot
public final class Constants {
  public static final class DriveConstants {
    // spark max can ids (TODO: put in the real ids from the robot)
    public static final int kFrontLeftDrivingCanId = 11;
    public static final int kFrontLeftTurningCanId = 10;

    public static final int kFrontRightDrivingCanId = 15;
    public static final int kFrontRightTurningCanId = 14;

    public static final int kRearLeftDrivingCanId = 13;
    public static final int kRearLeftTurningCanId = 12;

    public static final int kRearRightDrivingCanId = 17;
    public static final int kRearRightTurningCanId = 16;

    // the speeds we allow, not the real top speed of the robot
    public static final double kMaxSpeedMetersPerSecond = 4.8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // chassis size (TODO: measure it). measured between the centers of the wheels
    // left wheel to right wheel
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    // front wheel to back wheel
    public static final double kWheelBase = Units.inchesToMeters(26.5);

    // module order everywhere in the code: front left, front right, rear left, rear right
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // how each module is turned compared to the chassis, in radians. these are the normal rev
    // maxswerve values, they're right as long as every encoder was zeroed with rev's calibration
    // tool (or the rev hardware client)
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kRearLeftChassisAngularOffset = Math.PI;
    public static final double kRearRightChassisAngularOffset = Math.PI / 2;

    // set to true if the robot turns the wrong way or field relative is mirrored
    public static final boolean kGyroReversed = false;

    // speed multiplier while holding slow mode
    public static final double kSlowModeScale = 0.4;

    // d-pad driving speed, 0.3 = 30% of kMaxSpeedMetersPerSecond
    public static final double kDpadSpeed = 0.3;
  }

  public static final class ModuleConstants {
    // driving pinion, 12, 13 or 14 teeth (TODO: check on the robot). more teeth = faster
    public static final int kDrivingMotorPinionTeeth = 14;

    // math for the driving motor conversion factors and feedforward
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = Units.inchesToMeters(3);
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 tooth bevel gear on the wheel, 22 tooth spur gear, 15 tooth bevel pinion
    public static final double kDrivingMotorReduction =
        (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    // wheel free speed in meters per second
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

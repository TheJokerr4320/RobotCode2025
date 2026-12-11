// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.ModuleConstants;

/** SPARK MAX settings for the swerve modules. They are sent to every SPARK MAX on startup. */
public final class Configs {
  public static final class MAXSwerveModule {
    public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
    public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

    static {
      // Conversion factors and feedforward come from the module constants.
      double drivingFactor =
          ModuleConstants.kWheelDiameterMeters * Math.PI / ModuleConstants.kDrivingMotorReduction;
      double turningFactor = 2 * Math.PI;
      double nominalVoltage = 12.0;
      double drivingVelocityFeedForward =
          nominalVoltage / ModuleConstants.kDriveWheelFreeSpeedMetersPerSecond;

      // ---------------- Driving NEO ----------------
      drivingConfig
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(ModuleConstants.kDrivingMotorCurrentLimit);
      drivingConfig
          .encoder
          .positionConversionFactor(drivingFactor) // meters
          .velocityConversionFactor(drivingFactor / 60.0); // meters per second
      drivingConfig
          .closedLoop
          .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
          // Starting gains from REV. Tune on the real robot if needed.
          .pid(0.04, 0, 0)
          .outputRange(-1, 1)
          .feedForward
          .kV(drivingVelocityFeedForward);

      // ---------------- Turning NEO ----------------
      turningConfig
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(ModuleConstants.kTurningMotorCurrentLimit);
      turningConfig
          .absoluteEncoder
          // The MAXSwerve output shaft spins the opposite way to the turning motor.
          .inverted(true)
          .positionConversionFactor(turningFactor) // radians
          .velocityConversionFactor(turningFactor / 60.0) // radians per second
          // Through Bore Encoder V1 (the black one). For the newer V2 encoder, use
          // AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2 instead.
          .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoder);
      turningConfig
          .closedLoop
          .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
          // Starting gains from REV. Tune on the real robot if needed.
          .pid(1, 0, 0)
          .outputRange(-1, 1)
          // Let the PID go "through" 0 so it takes the short way around
          // (350 deg -> 10 deg turns 20 deg, not 340 deg).
          .positionWrappingEnabled(true)
          .positionWrappingInputRange(0, turningFactor);
    }
  }
}

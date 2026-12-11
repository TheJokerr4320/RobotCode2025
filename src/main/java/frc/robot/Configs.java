// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.ModuleConstants;

// spark max settings for the swerve modules, sent to every spark max when the robot starts
public final class Configs {
  public static final class MAXSwerveModule {
    public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
    public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

    static {
      // conversion factors and feedforward come from the module constants
      double drivingFactor =
          ModuleConstants.kWheelDiameterMeters * Math.PI / ModuleConstants.kDrivingMotorReduction;
      double turningFactor = 2 * Math.PI;
      double nominalVoltage = 12.0;
      double drivingVelocityFeedForward =
          nominalVoltage / ModuleConstants.kDriveWheelFreeSpeedMetersPerSecond;

      // driving neo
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
          // rev's starting gains, tune on the robot if needed
          .pid(0.04, 0, 0)
          .outputRange(-1, 1)
          .feedForward
          .kV(drivingVelocityFeedForward);

      // turning neo
      turningConfig
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(ModuleConstants.kTurningMotorCurrentLimit);
      turningConfig
          .absoluteEncoder
          // the maxswerve output shaft spins the opposite way from the turning motor
          .inverted(true)
          .positionConversionFactor(turningFactor) // radians
          .velocityConversionFactor(turningFactor / 60.0) // radians per second
          // through bore encoder v1 (the black one). if we have the newer v2, use
          // AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2 instead
          .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoder);
      turningConfig
          .closedLoop
          .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
          // rev's starting gains, tune on the robot if needed
          .pid(1, 0, 0)
          .outputRange(-1, 1)
          // lets the pid wrap around 0 so it takes the short way
          // (350 deg to 10 deg turns 20 deg, not 340 deg)
          .positionWrappingEnabled(true)
          .positionWrappingInputRange(0, turningFactor);
    }
  }
}

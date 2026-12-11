// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Configs;

/**
 * One REV MAXSwerve module: a NEO + SPARK MAX for driving, a NEO + SPARK MAX for turning, and a
 * Through Bore absolute encoder plugged into the turning SPARK MAX.
 */
public class MAXSwerveModule {
  private final SparkMax m_drivingSpark;
  private final SparkMax m_turningSpark;

  private final RelativeEncoder m_drivingEncoder;
  private final AbsoluteEncoder m_turningEncoder;

  private final SparkClosedLoopController m_drivingClosedLoopController;
  private final SparkClosedLoopController m_turningClosedLoopController;

  private final double m_chassisAngularOffset;
  private SwerveModuleState m_desiredState = new SwerveModuleState(0.0, new Rotation2d());

  /**
   * Creates the module and sends its configuration to both SPARK MAX controllers.
   *
   * @param drivingCANId CAN ID of the driving SPARK MAX
   * @param turningCANId CAN ID of the turning SPARK MAX
   * @param chassisAngularOffset how this module is rotated relative to the chassis, in radians
   */
  public MAXSwerveModule(int drivingCANId, int turningCANId, double chassisAngularOffset) {
    m_drivingSpark = new SparkMax(drivingCANId, MotorType.kBrushless);
    m_turningSpark = new SparkMax(turningCANId, MotorType.kBrushless);

    m_drivingEncoder = m_drivingSpark.getEncoder();
    m_turningEncoder = m_turningSpark.getAbsoluteEncoder();

    m_drivingClosedLoopController = m_drivingSpark.getClosedLoopController();
    m_turningClosedLoopController = m_turningSpark.getClosedLoopController();

    // Reset each SPARK to a known state, apply our config, and save it so it survives a power
    // cycle.
    m_drivingSpark.configure(
        Configs.MAXSwerveModule.drivingConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    m_turningSpark.configure(
        Configs.MAXSwerveModule.turningConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    m_chassisAngularOffset = chassisAngularOffset;
    m_desiredState.angle = new Rotation2d(m_turningEncoder.getPosition());
    m_drivingEncoder.setPosition(0);
  }

  /** Current speed (m/s) and angle of the module, relative to the chassis. */
  public SwerveModuleState getState() {
    return new SwerveModuleState(
        m_drivingEncoder.getVelocity(),
        new Rotation2d(m_turningEncoder.getPosition() - m_chassisAngularOffset));
  }

  /** Distance driven (m) and angle of the module, relative to the chassis. */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        m_drivingEncoder.getPosition(),
        new Rotation2d(m_turningEncoder.getPosition() - m_chassisAngularOffset));
  }

  /** The last state we asked this module to go to (relative to the chassis). */
  public SwerveModuleState getDesiredState() {
    return m_desiredState;
  }

  /**
   * Raw absolute encoder reading in radians (0 to 2*pi), before the chassis offset. Shown on the
   * dashboard to help check encoder calibration.
   */
  public double getRawTurningPosition() {
    return m_turningEncoder.getPosition();
  }

  /**
   * Tell the module where to point and how fast to drive.
   *
   * @param desiredState desired speed (m/s) and angle, relative to the chassis
   */
  public void setDesiredState(SwerveModuleState desiredState) {
    // Convert from "relative to chassis" to "relative to this module's encoder".
    SwerveModuleState correctedDesiredState = new SwerveModuleState();
    correctedDesiredState.speedMetersPerSecond = desiredState.speedMetersPerSecond;
    correctedDesiredState.angle =
        desiredState.angle.plus(Rotation2d.fromRadians(m_chassisAngularOffset));

    // Never turn more than 90 degrees: flip the wheel direction instead.
    correctedDesiredState.optimize(new Rotation2d(m_turningEncoder.getPosition()));

    m_drivingClosedLoopController.setSetpoint(
        correctedDesiredState.speedMetersPerSecond, ControlType.kVelocity);
    m_turningClosedLoopController.setSetpoint(
        correctedDesiredState.angle.getRadians(), ControlType.kPosition);

    m_desiredState = desiredState;
  }

  /** Zero the driving encoder (distance driven). */
  public void resetEncoders() {
    m_drivingEncoder.setPosition(0);
  }
}

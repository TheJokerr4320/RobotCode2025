// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** The swerve drivetrain: four MAXSwerve modules and a navX gyro. */
public class DriveSubsystem extends SubsystemBase {
  private final MAXSwerveModule m_frontLeft =
      new MAXSwerveModule(
          DriveConstants.kFrontLeftDrivingCanId,
          DriveConstants.kFrontLeftTurningCanId,
          DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight =
      new MAXSwerveModule(
          DriveConstants.kFrontRightDrivingCanId,
          DriveConstants.kFrontRightTurningCanId,
          DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft =
      new MAXSwerveModule(
          DriveConstants.kRearLeftDrivingCanId,
          DriveConstants.kRearLeftTurningCanId,
          DriveConstants.kRearLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight =
      new MAXSwerveModule(
          DriveConstants.kRearRightDrivingCanId,
          DriveConstants.kRearRightTurningCanId,
          DriveConstants.kRearRightChassisAngularOffset);

  // Same order as the kinematics in Constants: FL, FR, RL, RR.
  private final MAXSwerveModule[] m_modules = {m_frontLeft, m_frontRight, m_rearLeft, m_rearRight};
  private static final String[] kModuleNames = {"FrontLeft", "FrontRight", "RearLeft", "RearRight"};

  // navX plugged into the roboRIO's MXP port.
  private final AHRS m_gyro = new AHRS(NavXComType.kMXP_SPI);

  private final SwerveDriveOdometry m_odometry;
  private final Field2d m_field = new Field2d();

  // Module states for AdvantageScope's swerve view.
  private final StructArrayPublisher<SwerveModuleState> m_measuredStatesPublisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve/MeasuredStates", SwerveModuleState.struct)
          .publish();
  private final StructArrayPublisher<SwerveModuleState> m_desiredStatesPublisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve/DesiredStates", SwerveModuleState.struct)
          .publish();

  public DriveSubsystem() {
    m_odometry =
        new SwerveDriveOdometry(
            DriveConstants.kDriveKinematics, getGyroRotation(), getModulePositions());
    SmartDashboard.putData("Field", m_field);
  }

  @Override
  public void periodic() {
    m_odometry.update(getGyroRotation(), getModulePositions());
    m_field.setRobotPose(getPose());

    m_measuredStatesPublisher.set(getModuleStates());
    m_desiredStatesPublisher.set(getDesiredModuleStates());

    SmartDashboard.putNumber("Swerve/Heading (deg)", getHeading().getDegrees());
    SmartDashboard.putBoolean("Swerve/Gyro Connected", m_gyro.isConnected());
    for (int i = 0; i < m_modules.length; i++) {
      String prefix = "Swerve/" + kModuleNames[i] + "/";
      SmartDashboard.putNumber(
          prefix + "Absolute Encoder (deg)", Math.toDegrees(m_modules[i].getRawTurningPosition()));
      SmartDashboard.putNumber(prefix + "Angle (deg)", m_modules[i].getState().angle.getDegrees());
      SmartDashboard.putNumber(
          prefix + "Speed (m per s)", m_modules[i].getState().speedMetersPerSecond);
    }
  }

  // ------------------------------------------------------------------
  //  Driving
  // ------------------------------------------------------------------

  /**
   * Drive the robot.
   *
   * @param xSpeed forward speed, -1 to 1 (positive = forward)
   * @param ySpeed sideways speed, -1 to 1 (positive = left)
   * @param rot rotation speed, -1 to 1 (positive = counter-clockwise)
   * @param fieldRelative true = speeds are relative to the field, false = relative to the robot
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    double xSpeedMetersPerSecond = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedMetersPerSecond = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotRadiansPerSecond = rot * DriveConstants.kMaxAngularSpeed;

    ChassisSpeeds speeds =
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeedMetersPerSecond, ySpeedMetersPerSecond, rotRadiansPerSecond, getHeading())
            : new ChassisSpeeds(
                xSpeedMetersPerSecond, ySpeedMetersPerSecond, rotRadiansPerSecond);

    // Correct for drift when driving and turning at the same time.
    speeds = ChassisSpeeds.discretize(speeds, 0.02);

    SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);
    setModuleStates(states);
  }

  /** Point the wheels in an X so the robot is hard to push. */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /** Send a state to each module, in the order FL, FR, RL, RR. */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    for (int i = 0; i < m_modules.length; i++) {
      m_modules[i].setDesiredState(desiredStates[i]);
    }
  }

  // ------------------------------------------------------------------
  //  Position / heading
  // ------------------------------------------------------------------

  /** Where the robot thinks it is on the field. */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /** Tell the robot where it is on the field. */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(getGyroRotation(), getModulePositions(), pose);
  }

  /** The robot's heading on the field (counter-clockwise positive). */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /**
   * Make the direction the robot is facing right now "forward" for field-relative driving. This
   * resets the odometry heading in software instead of resetting the navX, so it takes effect
   * immediately.
   */
  public void zeroHeading() {
    resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.kZero));
  }

  /** Zero the driving encoders on all modules. */
  public void resetEncoders() {
    for (MAXSwerveModule module : m_modules) {
      module.resetEncoders();
    }
  }

  private Rotation2d getGyroRotation() {
    // getRotation2d() is counter-clockwise positive, which is what WPILib expects.
    Rotation2d rotation = m_gyro.getRotation2d();
    return DriveConstants.kGyroReversed ? rotation.unaryMinus() : rotation;
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[m_modules.length];
    for (int i = 0; i < m_modules.length; i++) {
      positions[i] = m_modules[i].getPosition();
    }
    return positions;
  }

  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[m_modules.length];
    for (int i = 0; i < m_modules.length; i++) {
      states[i] = m_modules[i].getState();
    }
    return states;
  }

  private SwerveModuleState[] getDesiredModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[m_modules.length];
    for (int i = 0; i < m_modules.length; i++) {
      states[i] = m_modules[i].getDesiredState();
    }
    return states;
  }

  // ------------------------------------------------------------------
  //  Commands
  // ------------------------------------------------------------------

  /** Drive with joystick values (-1 to 1) until interrupted. */
  public Command driveCommand(
      DoubleSupplier xSpeed,
      DoubleSupplier ySpeed,
      DoubleSupplier rot,
      BooleanSupplier fieldRelative) {
    return run(
            () ->
                drive(
                    xSpeed.getAsDouble(),
                    ySpeed.getAsDouble(),
                    rot.getAsDouble(),
                    fieldRelative.getAsBoolean()))
        .withName("Drive");
  }

  /** Hold the wheels in an X while this command runs. */
  public Command setXCommand() {
    return run(this::setX).withName("X Lock");
  }

  /** Make the current direction "forward". Works while disabled too. */
  public Command zeroHeadingCommand() {
    return runOnce(this::zeroHeading).ignoringDisable(true).withName("Zero Heading");
  }
}

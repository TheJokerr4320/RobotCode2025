// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystem;

/**
 * Connects the controller to the robot.
 *
 * <p>Driver controller (Xbox, USB port 0 in the Driver Station):
 *
 * <ul>
 *   <li>Left stick: drive (field-relative)
 *   <li>Right stick left/right: rotate
 *   <li>Hold left bumper: robot-relative driving
 *   <li>Hold right bumper: slow mode
 *   <li>Hold X: lock the wheels in an X
 *   <li>Start: make the direction the robot faces right now "forward" (zero heading)
 * </ul>
 */
public class RobotContainer {
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();

  private final CommandXboxController m_driverController =
      new CommandXboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {
    configureBindings();

    // Joysticks: up on the stick is negative, so negate to make "up" = forward.
    // Left on a stick is negative, so negate to make "left" = +Y and counter-clockwise rotation.
    m_robotDrive.setDefaultCommand(
        m_robotDrive.driveCommand(
            () -> -applyDeadband(m_driverController.getLeftY()) * speedScale(),
            () -> -applyDeadband(m_driverController.getLeftX()) * speedScale(),
            () -> -applyDeadband(m_driverController.getRightX()) * speedScale(),
            () -> !m_driverController.getHID().getLeftBumperButton()));
  }

  private void configureBindings() {
    m_driverController.x().whileTrue(m_robotDrive.setXCommand());
    m_driverController.start().onTrue(m_robotDrive.zeroHeadingCommand());
  }

  private static double applyDeadband(double value) {
    return MathUtil.applyDeadband(value, OIConstants.kDriveDeadband);
  }

  private double speedScale() {
    return m_driverController.getHID().getRightBumperButton()
        ? DriveConstants.kSlowModeScale
        : 1.0;
  }

  /** The command to run in autonomous. Swerve-only robot, so nothing for now. */
  public Command getAutonomousCommand() {
    return Commands.none();
  }
}

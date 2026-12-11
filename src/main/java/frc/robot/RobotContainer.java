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

// hooks the controller up to the robot
//
// driver controller (xbox, usb port 0 in the driver station):
//   left stick - drive (field relative)
//   right stick left/right - rotate
//   d-pad up/down/right/left - drive forward/backward/right/left at a set speed
//   hold left bumper - robot relative driving
//   hold right bumper - slow mode
//   hold x - lock the wheels in an x
//   start - whatever way the robot is facing right now becomes "forward" (zeroes the heading)
public class RobotContainer {
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();

  private final CommandXboxController m_driverController =
      new CommandXboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {
    configureBindings();

    // pushing a stick up gives a negative number, so we flip it so up = forward.
    // same with left, so left = +y and counter clockwise rotation
    m_robotDrive.setDefaultCommand(
        m_robotDrive.driveCommand(
            () -> -applyDeadband(m_driverController.getLeftY()) * speedScale(),
            () -> -applyDeadband(m_driverController.getLeftX()) * speedScale(),
            this::rotationInput,
            this::isFieldRelative));
  }

  private void configureBindings() {
    // d-pad drives one direction at a set speed while you hold it.
    // x is +1 forward / -1 backward, y is +1 left / -1 right
    m_driverController.povUp().whileTrue(dpadDriveCommand(1, 0));
    m_driverController.povDown().whileTrue(dpadDriveCommand(-1, 0));
    m_driverController.povRight().whileTrue(dpadDriveCommand(0, -1));
    m_driverController.povLeft().whileTrue(dpadDriveCommand(0, 1));

    m_driverController.x().whileTrue(m_robotDrive.setXCommand());
    m_driverController.start().onTrue(m_robotDrive.zeroHeadingCommand());
  }

  // drives one direction at the d-pad speed. the right stick still rotates and the bumpers
  // still work (robot relative / slow mode)
  private Command dpadDriveCommand(double x, double y) {
    return m_robotDrive
        .driveCommand(
            () -> x * DriveConstants.kDpadSpeed * speedScale(),
            () -> y * DriveConstants.kDpadSpeed * speedScale(),
            this::rotationInput,
            this::isFieldRelative)
        .withName("D-pad Drive");
  }

  // right stick left/right with the deadband and slow mode. positive = counter clockwise
  private double rotationInput() {
    return -applyDeadband(m_driverController.getRightX()) * speedScale();
  }

  // field relative unless the left bumper is held
  private boolean isFieldRelative() {
    return !m_driverController.getHID().getLeftBumperButton();
  }

  private static double applyDeadband(double value) {
    return MathUtil.applyDeadband(value, OIConstants.kDriveDeadband);
  }

  private double speedScale() {
    return m_driverController.getHID().getRightBumperButton()
        ? DriveConstants.kSlowModeScale
        : 1.0;
  }

  // the auto command. it's just the swerve right now so there's no auto yet
  public Command getAutonomousCommand() {
    return Commands.none();
  }
}

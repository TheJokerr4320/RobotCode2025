// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

// the methods here get called automatically for each mode (see the TimedRobot docs).
// if you rename this class or the package, update Main.java too
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  // runs once when the robot turns on
  public Robot() {
    // makes the robot container, which sets up all the controller buttons
    m_robotContainer = new RobotContainer();
  }

  // runs every 20 ms in every mode. runs the command scheduler, which checks the buttons, runs
  // the commands and calls every subsystem's periodic()
  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  // runs once every time the robot gets disabled
  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  // starts the auto command from RobotContainer
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  // runs every 20 ms during auto
  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    // stop auto when teleop starts
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  // runs every 20 ms during teleop
  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    // cancel everything when test mode starts
    CommandScheduler.getInstance().cancelAll();
  }

  // runs every 20 ms during test mode
  @Override
  public void testPeriodic() {}

  // runs once when the simulation starts
  @Override
  public void simulationInit() {}

  // runs every 20 ms in simulation
  @Override
  public void simulationPeriodic() {}
}

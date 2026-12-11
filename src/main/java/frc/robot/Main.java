// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

// don't add static variables or any setup code here. the only thing to change in this file is
// the class passed to startRobot, if the robot class ever gets renamed
public final class Main {
  private Main() {}

  // starts the robot. don't put setup code here
  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}

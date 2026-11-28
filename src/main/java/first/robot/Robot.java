// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import first.robot.constants.Constants;
import first.robot.mechanisms.Drivetrain;
import first.robot.modules.ModuleRobot;

public class Robot extends ModuleRobot {
  final CommandGamepad controller =
      new CommandGamepad(Constants.getInstance().driver.driverControllerPort());
  final Drivetrain drivetrain = modules.register(new Drivetrain());

  public Robot() {
    super(0.01);
  }

  @Override
  protected void periodic() {
    Scheduler.getDefault().run();
  }
}

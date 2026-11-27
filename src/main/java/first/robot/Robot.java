// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.Constants;
import first.robot.mechanisms.Drivetrain;

public class Robot extends OpModeRobot {
  final CommandGamepad controller =
      new CommandGamepad(Constants.getInstance().driver.driverControllerPort.get());
  Drivetrain drivetrain = new Drivetrain();

  public Robot() {}

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }
}

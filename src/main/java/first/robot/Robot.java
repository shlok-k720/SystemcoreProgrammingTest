// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.framework.OpModeRobot;

/**
 * Logged with Epilogue: annotated fields and getters, down through {@link RobotContainer}, are
 * published under {@code Robot/} every loop.
 */
@Logged
public class Robot extends OpModeRobot {
  final RobotContainer container = new RobotContainer();

  public Robot() {
    super(0.01);
  }

  @NotLogged // already logged through the field
  public RobotContainer getContainer() {
    return container;
  }

  @Override
  public void robotPeriodic() {
    container.localizer.update(); // before commands, so they see this loop's pose
    Scheduler.getDefault().run();
    Epilogue.update(this);
    container.modules.log();
  }

  /** Runs right after an opmode ends on disable, so every mechanism is left in a safe state. */
  @Override
  public void disabledInit() {
    container.modules.stopAll();
  }
}

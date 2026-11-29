// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.constants.Constants;
import first.robot.localization.IMU;
import first.robot.localization.Localizer;
import first.robot.localization.MecanumLocalizer;
import first.robot.localization.OctoQuadLocalizer;
import first.robot.localization.PinpointLocalizer;
import first.robot.localization.TwoDeadWheelLocalizer;
import first.robot.mechanisms.Drivetrain;
import first.robot.modules.ModuleManager;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.framework.OpModeRobot;

/**
 * Owns the mechanisms and controllers shared by every opmode, and runs the robot loop. Bindings
 * and default commands belong in opmodes, where command3 scopes them to the opmode's lifetime.
 *
 * <p>Logged with Epilogue: annotated fields and getters are published under {@code Robot/} every
 * loop.
 */
@Logged
public class Robot extends OpModeRobot {
  @NotLogged
  public final ModuleManager modules = new ModuleManager();

  @NotLogged
  public final CommandGamepad driver =
      new CommandGamepad(Constants.getInstance().driver.driverControllerPort());

  /** Yaw source for field-centric driving, chosen by {@code Constants.imu}. */
  @NotLogged
  public final IMU imu = IMU.create(Constants.getInstance().imu, () -> this.localizer);

  public final Drivetrain drivetrain = modules.register(new Drivetrain(imu));

  /** Logged by {@link Localizer#log} under {@code Modules/}. Updated each loop. */
  @NotLogged
  public final Localizer localizer = modules.register(createLocalizer());

  public Robot() {
    super(0.01);
  }

  /** Swap the odometry hardware here; each option reads its config from {@code Constants}. */
  protected Localizer createLocalizer() {
    Constants constants = Constants.getInstance();
    // return new PinpointLocalizer(constants.pinpoint);
    // return new OctoQuadLocalizer(constants.octoQuad);
    // return TwoDeadWheelLocalizer.create(constants.twoDeadWheel, constants.imu.mountOrientation());
    return MecanumLocalizer.create(constants.mecanumOdometry, drivetrain, constants.imu.mountOrientation());
  }

  @Override
  public void robotPeriodic() {
    localizer.update(); // before commands, so they see this loop's pose
    Scheduler.getDefault().run();
    Epilogue.update(this);
    modules.log();
  }

  /** Runs right after an opmode ends on disable, so every mechanism is left in a safe state. */
  @Override
  public void disabledInit() {
    modules.stopAll();
  }
}

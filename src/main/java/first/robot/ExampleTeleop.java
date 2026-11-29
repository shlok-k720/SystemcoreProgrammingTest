// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.opmodes.EnhancedOpMode;
import first.robot.opmodes.utilities.custom.RumbleAlertUtility;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Teleop;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Gamepad mecanum driving, built on {@link EnhancedOpMode}.
 *
 * <ul>
 *   <li>Left stick: translate. Right stick X: rotate.
 *   <li>Right bumper (hold): drive without the configured speed scaling.
 *   <li>Start: reset the gyro yaw (re-zero field-centric "forward").
 *   <li>The controller rumbles {@value #ENDGAME_WARNING_SECONDS} seconds after enabling.
 * </ul>
 */
@Teleop
public class ExampleTeleop extends EnhancedOpMode {
    /** Seconds after enable at which to warn the driver. Adjust for your game's teleop length. */
    static final double ENDGAME_WARNING_SECONDS = 110.0;

    private final Robot robot;
    private final TelemetryTable telemetry = Telemetry.getTable("Teleop");
    private final Command drive;

    public ExampleTeleop(Robot robot) {
        super(robot);
        this.robot = robot;
        drive = robot.drivetrain.drive(robot.driver);
        register(new RumbleAlertUtility(robot.driver, ENDGAME_WARNING_SECONDS, 1.5));
    }

    @Override
    protected void init() {
        // Triggers bound while this opmode is selected only live as long as it does.
        robot.driver.start().onTrue(robot.drivetrain.resetYaw());
        robot.driver.rightBumper().whileTrue(robot.drivetrain.driveNoScaling(robot.driver));
    }

    @Override
    protected void onStart() {
        // As the default command, driving resumes on its own after anything else (e.g. reset yaw)
        // briefly takes the drivetrain. Set inside the opmode, so command3 restores the previous
        // default when it ends.
        robot.drivetrain.setDefaultCommand(drive);
    }

    @Override
    protected void loop() {
        telemetry.log("forward", -robot.driver.getLeftY());
        telemetry.log("strafe", robot.driver.getLeftX());
        telemetry.log("rotation", robot.driver.getRightX());
        telemetry.log("timeRemaining", Math.max(0, ENDGAME_WARNING_SECONDS - clock.getTime()));
    }
}

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.opmodes.EnhancedOpMode;
import first.robot.opmodes.utilities.ClockUtility;
import first.robot.opmodes.utilities.OpModeUtility;
import first.util.context.OpModeContext;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.GenericHID.RumbleType;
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

    private final RobotContainer container;
    private final TelemetryTable telemetry = Telemetry.getTable("Teleop");
    private final Command drive;

    public ExampleTeleop(Robot robot) {
        super(robot);
        container = robot.getContainer();
        drive = container.drivetrain.drive(container.driver);
        register(new RumbleAlert(container.driver, ENDGAME_WARNING_SECONDS, 1.5));
    }

    @Override
    protected void init() {
        // Triggers bound while this opmode is selected only live as long as it does.
        container.driver.start().onTrue(container.drivetrain.resetYaw());
        container.driver.rightBumper().whileTrue(container.drivetrain.driveNoScaling(container.driver));
    }

    @Override
    protected void onStart() {
        // As the default command, driving resumes on its own after anything else (e.g. reset yaw)
        // briefly takes the drivetrain. Set inside the opmode, so command3 restores the previous
        // default when it ends.
        container.drivetrain.setDefaultCommand(drive);
    }

    @Override
    protected void loop() {
        long section = profiler.enterSection();
        telemetry.log("forward", -container.driver.getLeftY());
        telemetry.log("strafe", container.driver.getLeftX());
        telemetry.log("rotation", container.driver.getRightX());
        profiler.leaveSection("telemetry.inputs", section);

        telemetry.log("timeRemaining", Math.max(0, ENDGAME_WARNING_SECONDS - clock.getTime()));
        profiler.mark("telemetry");
    }

    /** Rumbles a controller for a while, starting a set time after the opmode is enabled. */
    static final class RumbleAlert implements OpModeUtility {
        private final CommandGamepad controller;
        private final double atSeconds;
        private final double durationSeconds;
        private ClockUtility clock;
        private boolean rumbling;

        RumbleAlert(CommandGamepad controller, double atSeconds, double durationSeconds) {
            this.controller = controller;
            this.atSeconds = atSeconds;
            this.durationSeconds = durationSeconds;
        }

        @Override
        public void onRegister(OpModeContext context) {
            clock = context.requireUtility(ClockUtility.class);
        }

        @Override
        public void postPeriodic() {
            setRumbling(clock.hasElapsed(atSeconds) && !clock.hasElapsed(atSeconds + durationSeconds));
        }

        @Override
        public void end() {
            setRumbling(false);
        }

        @Override
        public void log(TelemetryTable table) {
            table.log("rumbling", rumbling);
        }

        private void setRumbling(boolean on) {
            if (on == rumbling) {
                return;
            }
            rumbling = on;
            double value = on ? 1.0 : 0.0;
            controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, value);
            controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, value);
        }
    }
}

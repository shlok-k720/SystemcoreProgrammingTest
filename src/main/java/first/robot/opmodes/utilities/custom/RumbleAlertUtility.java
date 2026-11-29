package first.robot.opmodes.utilities.custom;

import java.util.Objects;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.telemetry.TelemetryTable;

import first.robot.opmodes.utilities.ClockUtility;
import first.robot.opmodes.utilities.OpModeUtility;
import first.util.context.OpModeContext;

/** Rumbles a controller for a while, starting a set time after the opmode is enabled. */
public final class RumbleAlertUtility implements OpModeUtility {
    private final CommandGamepad controller;
    private final double atSeconds;
    private final double durationSeconds;
    private ClockUtility clock;
    private boolean rumbling;

    public RumbleAlertUtility(CommandGamepad controller, double atSeconds, double durationSeconds) {
        this.controller = Objects.requireNonNull(controller, "controller");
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

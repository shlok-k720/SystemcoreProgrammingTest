package first.robot.opmodes.utilities;

import first.util.context.OpModeContext;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Logs robot and match status: opmode, alliance, station, match time, voltage and brownout.
 * Registered automatically on every {@link first.robot.opmodes.EnhancedOpMode}.
 */
public class StatusUtility implements OpModeUtility {
    private String opModeName;

    @Override
    public void onRegister(OpModeContext context) {
        opModeName = context.opModeName();
    }

    @Override
    public int priority() {
        return PRIORITY_LAST;
    }

    public double getVoltage() {
        return RobotController.getBatteryVoltage();
    }

    @Override
    public void log(TelemetryTable table) {
        table.log("opMode", opModeName);
        table.log("enabled", RobotState.isEnabled());
        table.log("dsAttached", RobotState.isDSAttached());
        table.log("fmsAttached", RobotState.isFMSAttached());
        table.log("alliance", MatchState.getAlliance().map(Object::toString).orElse("Unknown"));
        table.log("station", MatchState.getLocation().orElse(0));
        table.log("matchTime", MatchState.getMatchTime());
        table.log("voltage", getVoltage());
        table.log("brownedOut", RobotController.isBrownedOut());
    }
}

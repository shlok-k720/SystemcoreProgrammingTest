package first.robot.opmodes.utilities;

import first.robot.modules.ModuleHost;
import first.robot.modules.ModuleManager;
import first.util.context.OpModeContext;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Logs robot and match status: opmode, phase, alliance, station, match time, voltage and brownout.
 * Registered automatically on every {@link first.robot.opmodes.EnhancedOpMode}.
 */
public class StatusUtility implements OpModeUtility {
    private String opModeName;
    private ModuleManager modules;

    @Override
    public void onRegister(OpModeContext context) {
        opModeName = context.opModeName();
        modules = context.robot() instanceof ModuleHost host ? host.getModuleManager() : null;
    }

    @Override
    public int priority() {
        return PRIORITY_LAST;
    }

    /** Battery voltage, from the module manager's sample if available. */
    public double getVoltage() {
        return modules != null ? modules.getVoltage() : RobotController.getBatteryVoltage();
    }

    @Override
    public void log(TelemetryTable table) {
        table.log("opMode", opModeName);
        if (modules != null) {
            table.log("phase", modules.getPhase().name());
        }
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

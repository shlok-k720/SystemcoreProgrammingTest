package first.util.context;

import java.util.Objects;
import java.util.Optional;
import first.robot.modules.Module;
import first.robot.modules.ModuleManager;
import first.robot.modules.RobotPhase;
import first.robot.opmodes.EnhancedOpMode;
import org.wpilib.framework.OpModeRobot;

/**
 * Handed once to every {@link Module} in {@link Module#init}. The accessors are live views of the
 * manager, so modules can keep the context and read current values every loop.
 *
 * @param robot The robot that owns the module.
 * @param manager The manager running the module.
 */
public record ModuleContext(OpModeRobot robot, ModuleManager manager) {
    public ModuleContext {
        Objects.requireNonNull(robot, "robot");
        Objects.requireNonNull(manager, "manager");
    }

    /** Returns the robot cast to a specific type, e.g. {@code context.robot(Robot.class)}. */
    public <R extends OpModeRobot> R robot(Class<R> type) {
        return type.cast(robot);
    }

    public RobotPhase phase() {
        return manager.getPhase();
    }

    public boolean isEnabled() {
        return manager.getPhase() == RobotPhase.ENABLED;
    }

    /** The selected {@link EnhancedOpMode}, if any. */
    public Optional<EnhancedOpMode> activeOpMode() {
        return manager.getActiveOpMode();
    }

    /** Battery voltage, sampled every few loops. */
    public double voltage() {
        return manager.getVoltage();
    }

    /** Start of the current robot loop, in seconds, in the monotonic time base. */
    public double timestamp() {
        return manager.getTimestamp();
    }

    /** Seconds between the start of the previous robot loop and this one. */
    public double dt() {
        return manager.getDt();
    }
}

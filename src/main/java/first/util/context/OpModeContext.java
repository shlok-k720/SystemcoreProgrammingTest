package first.util.context;

import java.util.Objects;
import java.util.Optional;
import first.robot.opmodes.EnhancedOpMode;
import first.robot.opmodes.utilities.OpModeUtility;
import org.wpilib.framework.OpModeRobot;

/**
 * Information about the running {@link EnhancedOpMode}, handed to every {@link OpModeUtility} when it
 * is registered.
 *
 * @param robot The robot that constructed the opmode.
 * @param opMode The opmode the utility is registered on.
 */
public record OpModeContext(OpModeRobot robot, EnhancedOpMode opMode) {
    public OpModeContext {
        Objects.requireNonNull(robot, "robot");
        Objects.requireNonNull(opMode, "opMode");
    }

    /** The nominal period of the opmode's main periodic loop, in seconds. */
    public double period() {
        return robot.getPeriod();
    }

    /** Returns the robot cast to a specific type, e.g. {@code context.robot(Robot.class)}. */
    public <R extends OpModeRobot> R robot(Class<R> type) {
        return type.cast(robot);
    }

    /** Returns the name of the opmode class. */
    public String opModeName() {
        return opMode.getClass().getSimpleName();
    }

    /** Looks up another utility registered on the same opmode. */
    public <T extends OpModeUtility> Optional<T> utility(Class<T> type) {
        return opMode.getUtility(type);
    }

    /** Looks up another utility registered on the same opmode, throwing if it is absent. */
    public <T extends OpModeUtility> T requireUtility(Class<T> type) {
        return utility(type).orElseThrow(() -> new IllegalStateException(
            type.getSimpleName() + " is not registered on " + opModeName()));
    }
}

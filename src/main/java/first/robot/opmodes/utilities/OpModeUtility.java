package first.robot.opmodes.utilities;

import first.robot.opmodes.EnhancedOpMode;
import first.util.context.OpModeContext;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Classes implementing this interface and registered in an {@link EnhancedOpMode} (via
 * {@link EnhancedOpMode#register}) will get run in the background, following the opmode's lifecycle.
 *
 * <p>Lifecycle, in order:
 *
 * <ul>
 *   <li>{@link #onRegister} once, when registered
 *   <li>{@link #disabledPeriodic} while the opmode is selected and the robot is disabled
 *   <li>{@link #start} once when the opmode is enabled (immediately if registered while running)
 *   <li>every loop while enabled: {@link #prePeriodic} before the opmode's own periodic code, then
 *       {@link #postPeriodic} after it
 *   <li>{@link #log} at the end of every loop, enabled or disabled, after all other callbacks
 *   <li>{@link #end} when the opmode stops running (only if it was started)
 *   <li>{@link #close} when the opmode is discarded
 * </ul>
 *
 * <p>Utilities run in ascending {@link #priority()} order for {@code onRegister}, {@code start},
 * {@code disabledPeriodic}, {@code prePeriodic} and {@code log}, and in descending order for {@code postPeriodic},
 * {@code end} and {@code close}, so that lower priority utilities wrap higher ones.
 */
public interface OpModeUtility {
    /** Priority for utilities that everything else depends on, such as {@link ClockUtility}. */
    int PRIORITY_FIRST = Integer.MIN_VALUE;
    int PRIORITY_DEFAULT = 0;
    int PRIORITY_LAST = Integer.MAX_VALUE;

    /** Called once when the utility is registered on an opmode. */
    default void onRegister(OpModeContext context) {}

    /** Called periodically while the opmode is selected and the robot is disabled. */
    default void disabledPeriodic() {}

    /** Called once when the opmode becomes enabled. */
    default void start() {}

    /** Called every enabled loop, before the opmode's periodic code. */
    default void prePeriodic() {}

    /** Called every enabled loop, after the opmode's periodic code. */
    default void postPeriodic() {}

    /** Called once when a started opmode stops running. */
    default void end() {}

    /** Called once when the opmode is discarded. Release resources here. */
    default void close() {}

    /**
     * Publishes this utility's telemetry. Called at the end of every loop with the table
     * {@code Utilities/<name()>}. Keep this cheap; it runs every loop.
     */
    default void log(TelemetryTable table) {}

    /** Name of this utility, used for its telemetry table. Defaults to the class name. */
    default String name() {
        String simple = getClass().getSimpleName();
        return simple.isEmpty() ? getClass().getName() : simple;
    }

    /** Ordering of this utility relative to others; lower runs first. */
    default int priority() {
        return PRIORITY_DEFAULT;
    }
}

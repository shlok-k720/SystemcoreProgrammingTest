package first.robot.modules;

import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.TelemetryTable;

/**
 * A {@link Mechanism} that publishes its own telemetry. Register it in a {@link ModuleManager}, which
 * calls {@link #log(TelemetryTable)} every loop with the table {@code Modules/<getName()>}.
 */
public interface Module extends Mechanism {
    /** Publishes telemetry. Called every loop after the scheduler runs. */
    default void log(TelemetryTable table) {}
}

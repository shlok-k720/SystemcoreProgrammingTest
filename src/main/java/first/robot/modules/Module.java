package first.robot.modules;

import first.util.context.ModuleContext;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.TelemetryTable;

/**
 * A {@link Mechanism} with a hardware read/write cycle, owned by the robot and registered in its
 * {@link ModuleManager}.
 *
 * <p>Each robot loop runs every module's {@link #read()}, then the command scheduler, then every
 * module's {@link #write()}. Commands should therefore work with values cached by {@code read()}
 * and set targets that {@code write()} applies, rather than touching hardware directly.
 *
 * <p>Whether {@code read()}/{@code write()} run depends on the {@link RobotPhase}: both always run
 * while enabled, and while disabled they follow {@link #readDuringInit()}/{@link #writeDuringInit()}
 * (which the selected opmode may override). Modules never write while no opmode is selected.
 */
public interface Module extends Mechanism {
    /** Called once when registered. Keep the context; its values update every loop. */
    default void init(ModuleContext context) {}

    /** Reads and caches sensor values. */
    default void read() {}

    /** Applies the targets set by commands to hardware. */
    default void write() {}

    /**
     * Puts hardware in a safe state, directly (no later {@code write()} is guaranteed). Called when
     * an opmode ends and when the robot disables. Must be safe to call repeatedly.
     */
    default void stop() {}

    /** A command scheduled whenever an {@link first.robot.opmodes.EnhancedOpMode} starts, or null. */
    default Command startupCommand() {
        return null;
    }

    /** Whether {@link #read()} runs while disabled. */
    default boolean readDuringInit() {
        return true;
    }

    /** Whether {@link #write()} runs while disabled with an opmode selected (after a short delay). */
    default boolean writeDuringInit() {
        return false;
    }

    /** Publishes telemetry to {@code Modules/<getName()>}. Called every loop. */
    default void log(TelemetryTable table) {}
}

package first.robot.modules;

/**
 * Something that can put its hardware in a safe state, e.g. motors at zero output.
 *
 * <p>Unlike {@link AutoCloseable#close()}, stopping is temporary: the object stays usable and may be
 * driven again on the next enable. {@link #stop()} must set hardware directly (no command or later
 * loop is guaranteed to run) and be safe to call repeatedly.
 *
 * <p>Modules registered in a {@link ModuleManager} that implement this are stopped by
 * {@link ModuleManager#stopAll()}, which the robot calls whenever it disables.
 */
@FunctionalInterface
public interface Stoppable {
    void stop();
}

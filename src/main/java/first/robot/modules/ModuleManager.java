package first.robot.modules;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.concurrent.CopyOnWriteArrayList;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Holds the robot's {@link Module}s and logs each one under {@value #TELEMETRY_ROOT}{@code /<name>}.
 * Call {@link #log()} once per loop, after the scheduler runs, and {@link #stopAll()} when the robot
 * disables.
 */
public final class ModuleManager {
    public static final String TELEMETRY_ROOT = "Modules";

    private static final class Entry {
        final Module module;
        // Cleared if log() throws, so one bad module can't spam errors every loop.
        TelemetryTable table;

        Entry(Module module) {
            this.module = module;
            table = Telemetry.getTable(TELEMETRY_ROOT).getTable(module.getName());
        }
    }

    private final List<Entry> entries = new CopyOnWriteArrayList<>();
    private boolean loggingEnabled = true;

    /** Registers a module and returns it. Modules are logged in registration order. */
    public <T extends Module> T register(T module) {
        Objects.requireNonNull(module, "module");
        for (Entry entry : entries) {
            if (entry.module == module) {
                throw new IllegalArgumentException(module.getName() + " is already registered");
            }
        }
        entries.add(new Entry(module));
        return module;
    }

    /** Logs every module. A module whose {@code log} throws is reported once and skipped afterwards. */
    public void log() {
        if (!loggingEnabled) {
            return;
        }
        for (Entry entry : entries) {
            if (entry.table == null) {
                continue;
            }
            try {
                entry.module.log(entry.table);
            } catch (RuntimeException e) {
                entry.table = null;
                DriverStationErrors.reportError(
                    "Logging disabled for " + entry.module.getName() + " after exception: " + e, e.getStackTrace());
            }
        }
    }

    /**
     * Calls {@link Stoppable#stop()} on every module that implements it, in registration order, even
     * if some throw. The first exception is rethrown afterwards with the others suppressed.
     */
    public void stopAll() {
        RuntimeException failure = null;
        for (Entry entry : entries) {
            if (entry.module instanceof Stoppable stoppable) {
                try {
                    stoppable.stop();
                } catch (RuntimeException e) {
                    if (failure == null) {
                        failure = e;
                    } else {
                        failure.addSuppressed(e);
                    }
                }
            }
        }
        if (failure != null) {
            throw failure;
        }
    }

    public void setLoggingEnabled(boolean enabled) {
        loggingEnabled = enabled;
    }

    public List<Module> getModules() {
        List<Module> out = new ArrayList<>(entries.size());
        for (Entry entry : entries) {
            out.add(entry.module);
        }
        return List.copyOf(out);
    }

    /** Returns the first registered module of the given type, if any. */
    public <T extends Module> Optional<T> getModule(Class<T> type) {
        for (Entry entry : entries) {
            if (type.isInstance(entry.module)) {
                return Optional.of(type.cast(entry.module));
            }
        }
        return Optional.empty();
    }
}

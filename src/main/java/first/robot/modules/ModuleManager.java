package first.robot.modules;

import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;
import first.robot.opmodes.EnhancedOpMode;
import first.robot.opmodes.LoopProfiler;
import first.util.context.ModuleContext;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Owns the robot's {@link Module}s and runs their read/write cycle. Lives in the robot class, shared
 * by every opmode. Drive it from {@code robotPeriodic()}:
 *
 * <pre>{@code
 * public void robotPeriodic() {
 *     modules.read();
 *     Scheduler.getDefault().run();
 *     modules.write();
 * }
 * }</pre>
 *
 * <p>Also samples battery voltage, tracks robot loop timing, profiles the loop (under
 * {@value #PROFILER_TABLE}) and stops all modules when the robot disables.
 */
public final class ModuleManager {
    public static final String TELEMETRY_ROOT = "Modules";
    public static final String PROFILER_TABLE = "ModuleLoop";
    private static final double NANOS_PER_SECOND = 1e9;

    private static final class Entry {
        final Module module;
        final String readSection;
        final String writeSection;
        // Cleared if log() throws, so one bad module can't spam errors every loop.
        TelemetryTable table;

        Entry(Module module) {
            this.module = module;
            String name = module.getName();
            readSection = "read." + name;
            writeSection = "write." + name;
            table = Telemetry.getTable(TELEMETRY_ROOT).getTable(name);
        }
    }

    private final OpModeRobot robot;
    private final LongSupplier timeSourceNanos;
    private final ModuleContext context;
    // Copy-on-write so modules may be registered from inside callbacks.
    private final List<Entry> entries = new CopyOnWriteArrayList<>();
    private final LoopProfiler profiler = new LoopProfiler();
    private final TelemetryTable profilerTable = Telemetry.getTable(PROFILER_TABLE);

    private EnhancedOpMode opMode;
    private long opModeAttachedNanos;
    private RobotPhase phase = RobotPhase.NO_OPMODE;
    private boolean lastEnabled;
    private boolean stopped = true;

    private long nowNanos;
    private long lastNanos;
    private double dt;

    private DoubleSupplier voltageSource = RobotController::getBatteryVoltage;
    private int voltageReadInterval = 5;
    private int voltageCounter;
    private double voltage = 12.0;

    /** Uses the robot's loop start time as the time source. */
    public ModuleManager(OpModeRobot robot) {
        this(robot, robot::getLoopStartTime);
    }

    /** Uses a custom monotonic time source, in nanoseconds. */
    public ModuleManager(OpModeRobot robot, LongSupplier timeSourceNanos) {
        this.robot = Objects.requireNonNull(robot, "robot");
        this.timeSourceNanos = Objects.requireNonNull(timeSourceNanos, "timeSourceNanos");
        context = new ModuleContext(robot, this);
        dt = robot.getPeriod();
    }

    /** Registers a module, calls its {@link Module#init}, and returns it. Modules run in registration order. */
    public <T extends Module> T register(T module) {
        Objects.requireNonNull(module, "module");
        for (Entry entry : entries) {
            if (entry.module == module) {
                throw new IllegalArgumentException(module.getName() + " is already registered");
            }
        }
        entries.add(new Entry(module));
        module.init(context);
        return module;
    }

    /** Registers several modules, in order. */
    public void register(Module... modules) {
        for (Module module : modules) {
            register(module);
        }
    }

    /** Starts a robot loop: updates phase, timing and voltage, then reads modules. */
    public void read() {
        nowNanos = timeSourceNanos.getAsLong();
        if (lastNanos != 0) {
            dt = (nowNanos - lastNanos) / NANOS_PER_SECOND;
        }
        lastNanos = nowNanos;

        boolean enabled = RobotState.isEnabled();
        if (lastEnabled && !enabled && !stopped) {
            // Disabled without an EnhancedOpMode ending (which would have stopped modules already).
            stopAll();
        }
        if (enabled) {
            stopped = false;
        }
        lastEnabled = enabled;
        phase = enabled ? RobotPhase.ENABLED : opMode != null ? RobotPhase.INIT : RobotPhase.NO_OPMODE;

        if (voltageCounter++ % voltageReadInterval == 0) {
            voltage = voltageSource.getAsDouble();
        }

        profiler.beginLoop();
        for (Entry entry : entries) {
            if (shouldRead(entry.module)) {
                long t = profiler.enterSection();
                entry.module.read();
                profiler.leaveSection(entry.readSection, t);
            }
        }
        profiler.mark("read");
    }

    /** Finishes a robot loop: writes modules, then publishes telemetry. */
    public void write() {
        profiler.mark("commands");
        boolean initWriteAllowed = phase == RobotPhase.INIT
            && (nowNanos - opModeAttachedNanos) / NANOS_PER_SECOND >= opMode.initWriteDelaySeconds();
        for (Entry entry : entries) {
            if (shouldWrite(entry.module, initWriteAllowed)) {
                long t = profiler.enterSection();
                entry.module.write();
                profiler.leaveSection(entry.writeSection, t);
            }
        }
        profiler.mark("write");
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
        profiler.mark("log");
        profiler.endLoop();
        profiler.log(profilerTable);
    }

    /**
     * Cancels all commands, then calls {@link Module#stop()} on every module, even if some throw.
     * The first exception is rethrown afterwards.
     */
    public void stopAll() {
        stopped = true;
        Set<Scheduler> schedulers = Collections.newSetFromMap(new IdentityHashMap<>());
        schedulers.add(Scheduler.getDefault());
        for (Entry entry : entries) {
            schedulers.add(entry.module.getRegisteredScheduler());
        }
        RuntimeException failure = null;
        for (Scheduler scheduler : schedulers) {
            try {
                scheduler.cancelAll();
            } catch (RuntimeException e) {
                failure = e;
            }
        }
        for (Entry entry : entries) {
            try {
                entry.module.stop();
            } catch (RuntimeException e) {
                if (failure == null) {
                    failure = e;
                } else {
                    failure.addSuppressed(e);
                }
            }
        }
        if (failure != null) {
            throw failure;
        }
    }

    /** Schedules every module's {@link Module#startupCommand()}. Called when an opmode starts. */
    public void scheduleStartupCommands() {
        for (Entry entry : entries) {
            Command command = entry.module.startupCommand();
            if (command != null) {
                entry.module.getRegisteredScheduler().schedule(command);
            }
        }
    }

    /** Called by an {@link EnhancedOpMode} when it is selected. */
    public void attach(EnhancedOpMode opMode) {
        this.opMode = Objects.requireNonNull(opMode, "opMode");
        opModeAttachedNanos = timeSourceNanos.getAsLong();
    }

    /** Called by an {@link EnhancedOpMode} when it is discarded. */
    public void detach(EnhancedOpMode opMode) {
        if (this.opMode == opMode) {
            this.opMode = null;
        }
    }

    private boolean shouldRead(Module module) {
        return switch (phase) {
            case ENABLED -> true;
            case INIT -> opMode.shouldReadDuringInit(module);
            case NO_OPMODE -> module.readDuringInit();
        };
    }

    private boolean shouldWrite(Module module, boolean initWriteAllowed) {
        return switch (phase) {
            case ENABLED -> true;
            case INIT -> initWriteAllowed && opMode.shouldWriteDuringInit(module);
            case NO_OPMODE -> false;
        };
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

    public RobotPhase getPhase() {
        return phase;
    }

    public Optional<EnhancedOpMode> getActiveOpMode() {
        return Optional.ofNullable(opMode);
    }

    public double getVoltage() {
        return voltage;
    }

    public double getTimestamp() {
        return nowNanos / NANOS_PER_SECOND;
    }

    public double getDt() {
        return dt;
    }

    public LoopProfiler getProfiler() {
        return profiler;
    }

    public ModuleContext getContext() {
        return context;
    }

    /** Reads voltage every {@code loops} loops. Default 5. */
    public ModuleManager setVoltageReadInterval(int loops) {
        if (loops < 1) {
            throw new IllegalArgumentException("interval must be >= 1, got " + loops);
        }
        voltageReadInterval = loops;
        return this;
    }

    /** Replaces the voltage source, e.g. for tests. */
    public ModuleManager setVoltageSource(DoubleSupplier source) {
        voltageSource = Objects.requireNonNull(source, "source");
        return this;
    }
}

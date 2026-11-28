package first.robot.opmodes;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.Consumer;
import first.robot.modules.Module;
import first.robot.modules.ModuleHost;
import first.robot.modules.ModuleManager;
import first.robot.opmodes.utilities.ClockUtility;
import first.robot.opmodes.utilities.OpModeUtility;
import first.robot.opmodes.utilities.StatusUtility;
import first.util.context.OpModeContext;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/**
 * A {@link PeriodicOpMode} that runs registered {@link OpModeUtility utilities} alongside it.
 *
 * <p>Subclasses need a public constructor taking the robot, which they pass to {@code super}. The
 * framework lifecycle methods are final; override the hooks instead:
 *
 * <ul>
 *   <li>{@link #init()} once, after construction and before anything else runs
 *   <li>{@link #initLoop()} while selected and disabled
 *   <li>{@link #onStart()} once when enabled
 *   <li>{@link #loop()} every enabled loop, between the utilities' pre and post periodic calls
 *   <li>{@link #onEnd()} when a started opmode stops
 *   <li>{@link #onClose()} when the opmode is discarded
 * </ul>
 *
 * <p>A {@link ClockUtility} (available through {@link #clock}) and a {@link StatusUtility} are always
 * registered.
 *
 * <p>If the robot is a {@link ModuleHost}, the opmode also drives its {@link ModuleManager}: it
 * attaches while selected (so the manager applies this opmode's init read/write rules), schedules
 * every module's startup command when started, and cancels all commands and stops every module
 * when it ends (before {@link #onEnd()} runs).
 *
 * <p>Every loop (disabled or enabled) is timed by the built-in {@link #profiler}. Each stage is
 * recorded as a top-level mark ({@code utilities.disabled}/{@code initLoop} while disabled;
 * {@code utilities.pre}, {@code loop}, {@code utilities.post} while enabled; then {@code log}), and
 * each utility's callbacks as nested sections such as {@code pre.ClockUtility}. Calling
 * {@code profiler.mark(...)} inside {@link #loop()} subdivides it; the {@code loop} mark then covers
 * only the remainder. Statistics are reset when the opmode starts, and a report is printed when it
 * ends.
 *
 * <p>Each loop ends by calling {@link OpModeUtility#log} on every utility with its table under
 * {@value #TELEMETRY_ROOT}, and logging the profiler under {@value #PROFILER_TABLE}. Toggle this
 * with {@link #setLoggingEnabled}.
 */
public abstract class EnhancedOpMode extends PeriodicOpMode {
    public static final String TELEMETRY_ROOT = "Utilities";
    public static final String PROFILER_TABLE = "Profiler";

    private enum State { CONSTRUCTED, INITIALIZED, RUNNING, ENDED, CLOSED }

    /** A registered utility plus its precomputed telemetry table and profiler section names. */
    private static final class Entry {
        final OpModeUtility utility;
        final String disabledSection;
        final String preSection;
        final String postSection;
        final String logSection;
        // Cleared if log() throws, so one bad utility can't spam errors every loop.
        TelemetryTable table;

        Entry(OpModeUtility utility) {
            this.utility = utility;
            String name = utility.name();
            disabledSection = "disabled." + name;
            preSection = "pre." + name;
            postSection = "post." + name;
            logSection = "log." + name;
            table = Telemetry.getTable(TELEMETRY_ROOT).getTable(name);
        }
    }

    private final OpModeContext context;
    private final ModuleManager modules;
    // Copy-on-write so utilities may be registered from inside lifecycle callbacks.
    private final List<Entry> entries = new CopyOnWriteArrayList<>();
    private final TelemetryTable profilerTable = Telemetry.getTable(PROFILER_TABLE);
    private boolean loggingEnabled = true;
    private State state = State.CONSTRUCTED;

    /** Tracks opmode time and loop dt. Updated before {@link #loop()} runs. */
    protected final ClockUtility clock;

    /** Times every loop. Set {@code profiler.enabled = false} to turn it off. */
    protected final LoopProfiler profiler = new LoopProfiler();

    @SuppressWarnings("this-escape")
    protected EnhancedOpMode(OpModeRobot robot) {
        context = new OpModeContext(robot, this);
        modules = robot instanceof ModuleHost host ? host.getModuleManager() : null;
        if (modules != null) {
            modules.attach(this);
        }
        clock = register(new ClockUtility());
        register(new StatusUtility());
    }

    /** Called once after construction, before the opmode first runs. */
    protected abstract void init();

    /** Called periodically while the opmode is selected and the robot is disabled. */
    protected void initLoop() {}

    /** Called once when the opmode is enabled. */
    protected void onStart() {}

    /** Called every loop while enabled. */
    protected void loop() {}

    /** Called once when a started opmode stops running. */
    protected void onEnd() {}

    /** Called once when the opmode is discarded. */
    protected void onClose() {}

    /** Whether {@code module} reads while this opmode is selected and disabled. Defaults to the module's choice. */
    public boolean shouldReadDuringInit(Module module) {
        return module.readDuringInit();
    }

    /** Whether {@code module} writes while this opmode is selected and disabled. Defaults to the module's choice. */
    public boolean shouldWriteDuringInit(Module module) {
        return module.writeDuringInit();
    }

    /** Seconds after selection before init writes are allowed, so hardware settles first. */
    public double initWriteDelaySeconds() {
        return 0.5;
    }

    /**
     * Registers a utility so it runs with this opmode, and returns it. Utilities registered after the
     * opmode started are started immediately.
     */
    public final <T extends OpModeUtility> T register(T utility) {
        Objects.requireNonNull(utility, "utility");
        if (state == State.ENDED || state == State.CLOSED) {
            throw new IllegalStateException("Cannot register utilities on an opmode that has " + state.name().toLowerCase());
        }
        for (Entry entry : entries) {
            if (entry.utility == utility) {
                throw new IllegalArgumentException(utility.getClass().getSimpleName() + " is already registered");
            }
        }
        // Insert after every utility with priority <= this one, keeping ties in registration order.
        int index = 0;
        while (index < entries.size() && entries.get(index).utility.priority() <= utility.priority()) {
            index++;
        }
        entries.add(index, new Entry(utility));
        utility.onRegister(context);
        if (state == State.RUNNING) {
            utility.start();
        }
        return utility;
    }

    /** Registers several utilities, in order. */
    public final void register(OpModeUtility... utilities) {
        for (OpModeUtility utility : utilities) {
            register(utility);
        }
    }

    /** Returns the first registered utility of the given type, if any. */
    public final <T extends OpModeUtility> Optional<T> getUtility(Class<T> type) {
        for (Entry entry : entries) {
            if (type.isInstance(entry.utility)) {
                return Optional.of(type.cast(entry.utility));
            }
        }
        return Optional.empty();
    }

    /** Returns the registered utilities, in execution order. */
    public final List<OpModeUtility> getUtilities() {
        List<OpModeUtility> out = new ArrayList<>(entries.size());
        for (Entry entry : entries) {
            out.add(entry.utility);
        }
        return List.copyOf(out);
    }

    /** Enables or disables calling {@link OpModeUtility#log} each loop. Enabled by default. */
    public final void setLoggingEnabled(boolean enabled) {
        loggingEnabled = enabled;
    }

    public final boolean isLoggingEnabled() {
        return loggingEnabled;
    }

    /** The robot's module manager, if the robot is a {@link ModuleHost}. */
    public final Optional<ModuleManager> getModuleManager() {
        return Optional.ofNullable(modules);
    }

    public final LoopProfiler getProfiler() {
        return profiler;
    }

    public final OpModeContext getContext() {
        return context;
    }

    public final OpModeRobot getRobot() {
        return context.robot();
    }

    @Override
    public final void disabledPeriodic() {
        ensureInitialized();
        profiler.beginLoop();
        for (Entry entry : entries) {
            long t = profiler.enterSection();
            entry.utility.disabledPeriodic();
            profiler.leaveSection(entry.disabledSection, t);
        }
        profiler.mark("utilities.disabled");
        initLoop();
        profiler.mark("initLoop");
        logAll();
        profiler.mark("log");
        profiler.endLoop();
    }

    @Override
    public final void start() {
        ensureInitialized();
        state = State.RUNNING;
        // Drop init-phase timings so they don't skew the enabled-loop statistics.
        profiler.reset();
        forEach(OpModeUtility::start);
        if (modules != null) {
            modules.scheduleStartupCommands();
        }
        onStart();
    }

    @Override
    public final void periodic() {
        profiler.beginLoop();
        for (Entry entry : entries) {
            long t = profiler.enterSection();
            entry.utility.prePeriodic();
            profiler.leaveSection(entry.preSection, t);
        }
        profiler.mark("utilities.pre");
        loop();
        profiler.mark("loop");
        for (int i = entries.size() - 1; i >= 0; i--) {
            Entry entry = entries.get(i);
            long t = profiler.enterSection();
            entry.utility.postPeriodic();
            profiler.leaveSection(entry.postSection, t);
        }
        profiler.mark("utilities.post");
        logAll();
        profiler.mark("log");
        profiler.endLoop();
    }

    @Override
    public final void end() {
        if (state != State.RUNNING) {
            return;
        }
        state = State.ENDED;
        // Hardware safe state first, so it happens even if user code below throws.
        RuntimeException failure = null;
        if (modules != null) {
            try {
                modules.stopAll();
            } catch (RuntimeException e) {
                failure = e;
            }
        }
        try {
            runAll(this::onEnd, OpModeUtility::end);
        } catch (RuntimeException e) {
            failure = merge(failure, e);
        }
        if (profiler.getLoopCount() > 0) {
            System.out.println("[" + getClass().getSimpleName() + " LoopProfiler] " + profiler.report());
        }
        if (failure != null) {
            throw failure;
        }
    }

    @Override
    public final void close() {
        if (state == State.CLOSED) {
            return;
        }
        state = State.CLOSED;
        try {
            runAll(this::onClose, OpModeUtility::close);
        } finally {
            if (modules != null) {
                modules.detach(this);
            }
        }
    }

    // The framework calls disabledPeriodic() right after construction, but init() is also guarded
    // here so start() works even if that ever changes. It cannot run in the constructor because
    // subclass fields are not yet assigned there.
    private void ensureInitialized() {
        if (state == State.CONSTRUCTED) {
            state = State.INITIALIZED;
            init();
        }
    }

    private void logAll() {
        if (!loggingEnabled) {
            return;
        }
        for (Entry entry : entries) {
            if (entry.table == null) {
                continue;
            }
            long t = profiler.enterSection();
            try {
                entry.utility.log(entry.table);
            } catch (RuntimeException e) {
                entry.table = null;
                DriverStationErrors.reportError(
                    "Logging disabled for " + entry.utility.name() + " after exception: " + e, e.getStackTrace());
            }
            profiler.leaveSection(entry.logSection, t);
        }
        profiler.log(profilerTable);
    }

    private void forEach(Consumer<OpModeUtility> action) {
        for (Entry entry : entries) {
            action.accept(entry.utility);
        }
    }

    // Teardown: run the opmode hook, then every utility in reverse, even if some throw.
    private void runAll(Runnable hook, Consumer<OpModeUtility> action) {
        RuntimeException failure = null;
        try {
            hook.run();
        } catch (RuntimeException e) {
            failure = e;
        }
        List<Entry> snapshot = new ArrayList<>(entries);
        for (int i = snapshot.size() - 1; i >= 0; i--) {
            try {
                action.accept(snapshot.get(i).utility);
            } catch (RuntimeException e) {
                failure = merge(failure, e);
            }
        }
        if (failure != null) {
            throw failure;
        }
    }

    private static RuntimeException merge(RuntimeException failure, RuntimeException e) {
        if (failure == null) {
            return e;
        }
        failure.addSuppressed(e);
        return failure;
    }
}

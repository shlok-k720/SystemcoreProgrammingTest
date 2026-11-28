package first.robot.opmodes;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicLong;
import first.robot.opmodes.utilities.ClockUtility;
import first.robot.opmodes.utilities.LoopProfiler;
import first.robot.opmodes.utilities.OpModeUtility;
import first.util.context.OpModeContext;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

class EnhancedOpModeTest {
    static OpModeRobot robot;
    static MockTelemetryBackend telemetry = new MockTelemetryBackend();

    @BeforeAll
    static void setup() {
        HAL.initialize();
        robot = new OpModeRobot() {};
        TelemetryRegistry.registerBackend("/", telemetry);
    }

    @AfterAll
    static void teardown() {
        robot.close();
        TelemetryRegistry.reset();
    }

    static class Recorder implements OpModeUtility {
        final String name;
        final int priority;
        final List<String> log;
        OpModeContext context;

        Recorder(String name, int priority, List<String> log) {
            this.name = name;
            this.priority = priority;
            this.log = log;
        }

        @Override public void onRegister(OpModeContext context) { this.context = context; log.add(name + ".register"); }
        @Override public void disabledPeriodic() { log.add(name + ".disabled"); }
        @Override public void start() { log.add(name + ".start"); }
        @Override public void prePeriodic() { log.add(name + ".pre"); }
        @Override public void postPeriodic() { log.add(name + ".post"); }
        @Override public void end() { log.add(name + ".end"); }
        @Override public void close() { log.add(name + ".close"); }
        @Override public int priority() { return priority; }
    }

    public static class TestOpMode extends EnhancedOpMode {
        final List<String> log = new ArrayList<>();

        public TestOpMode(OpModeRobot robot) {
            super(robot);
            register(new Recorder("b", 1, log), new Recorder("a", 0, log));
        }

        @Override protected void init() { log.add("init"); }
        @Override protected void initLoop() { log.add("initLoop"); }
        @Override protected void onStart() { log.add("onStart"); }
        @Override protected void loop() { log.add("loop"); }
        @Override protected void onEnd() { log.add("onEnd"); }
        @Override protected void onClose() { log.add("onClose"); }
    }

    @Test
    void lifecycleRunsInPriorityOrder() {
        TestOpMode op = new TestOpMode(robot);
        op.disabledPeriodic();
        op.start();
        op.periodic();
        op.end();
        op.close();
        op.close();
        assertEquals(List.of(
            "b.register", "a.register",
            "init", "a.disabled", "b.disabled", "initLoop",
            "a.start", "b.start", "onStart",
            "a.pre", "b.pre", "loop", "b.post", "a.post",
            "onEnd", "b.end", "a.end",
            "onClose", "b.close", "a.close"), op.log);
        assertInstanceOf(LoopProfiler.class, op.getUtilities().get(0));
        assertInstanceOf(ClockUtility.class, op.getUtilities().get(1));
        assertSame(op.clock, op.getUtility(ClockUtility.class).orElseThrow());
        assertSame(op.getProfiler(), op.getUtility(LoopProfiler.class).orElseThrow());
        Recorder a = op.getUtility(Recorder.class).orElseThrow();
        assertSame(op, a.context.opMode());
        assertSame(robot, a.context.robot());
        assertThrows(IllegalStateException.class, () -> op.register(new Recorder("c", 0, op.log)));
    }

    @Test
    void lateRegistrationStartsImmediately() {
        TestOpMode op = new TestOpMode(robot);
        op.start();
        op.log.clear();
        op.register(new Recorder("late", 0, op.log));
        assertEquals(List.of("late.register", "late.start"), op.log);
    }

    @Test
    void clockTracksTimeAndDt() {
        AtomicLong now = new AtomicLong(1_000_000_000L);
        ClockUtility clock = new ClockUtility(now::get).setOverrunFactor(1.5);
        TestOpMode op = new TestOpMode(robot);
        op.register(clock);
        double period = robot.getPeriod();

        now.addAndGet(500_000_000L);
        op.disabledPeriodic();
        assertEquals(0.5, clock.getTimeSinceSelected(), 1e-9);
        assertEquals(0, clock.getTime());
        assertFalse(clock.hasElapsed(0));

        op.start();
        op.periodic();
        assertTrue(clock.isFirstLoop());
        assertEquals(period, clock.getDt(), 1e-9);

        now.addAndGet(20_000_000L);
        op.periodic();
        assertEquals(0.02, clock.getDt(), 1e-9);
        now.addAndGet(100_000_000L);
        op.periodic();
        assertEquals(0.1, clock.getDt(), 1e-9);
        assertTrue(clock.isOverrunning());
        assertEquals(1, clock.getOverrunCount());
        assertEquals(0.02, clock.getMinDt(), 1e-9);
        assertEquals(0.1, clock.getMaxDt(), 1e-9);
        assertEquals(3, clock.getLoopCount());
        assertEquals(0.12, clock.getTime(), 1e-9);
        assertTrue(clock.hasElapsed(0.1));
        assertTrue(clock.isRunning());

        op.end();
        now.addAndGet(1_000_000_000L);
        assertFalse(clock.isRunning());
        assertEquals(0.12, clock.getTime(), 1e-9);
    }

    static class Counter implements OpModeUtility {
        int logs;
        boolean fail;

        @Override public void log(TelemetryTable table) {
            logs++;
            if (fail) throw new IllegalStateException("boom");
            table.log("logs", logs);
        }
        @Override public String name() { return "Counter"; }
    }

    @Test
    void utilitiesLogToTheirOwnTable() {
        TestOpMode op = new TestOpMode(robot);
        Counter counter = op.register(new Counter());
        op.disabledPeriodic();
        op.start();
        op.periodic();
        assertEquals(2, counter.logs);
        assertEquals(2, telemetry.getLastValue("/Utilities/Counter/logs", Integer.class));
        assertEquals(true, telemetry.getLastValue("/Utilities/ClockUtility/running", Boolean.class));
        assertNotNull(telemetry.getLastValue("/Utilities/StatusUtility/voltage", Double.class));
        assertNotNull(telemetry.getLastAction("/Utilities/StatusUtility/alliance"));

        op.setLoggingEnabled(false);
        op.periodic();
        assertEquals(2, counter.logs);

        op.setLoggingEnabled(true);
        counter.fail = true;
        op.periodic();
        op.periodic();
        assertEquals(3, counter.logs, "a utility whose log throws stops being logged");
    }

    @Test
    void builtInProfilerTimesStagesAndUtilities() {
        EnhancedOpMode op = new EnhancedOpMode(robot) {
            @Override protected void init() {}
            @Override protected void loop() {
                sleep(2);
                profiler.mark("a");
                long t = profiler.enterSection();
                sleep(1);
                profiler.leaveSection("a.inner", t);
            }
        };
        LoopProfiler profiler = op.getProfiler();
        op.disabledPeriodic();
        assertEquals(1, profiler.getLoopCount());
        assertTrue(profiler.report().contains(" initLoop="), profiler.report());

        op.start();
        assertEquals(0, profiler.getLoopCount(), "init timings are dropped on start");
        op.periodic();
        op.periodic();

        assertEquals(2, profiler.getLoopCount());
        assertTrue(profiler.getLoopAvgMs() >= 3);
        assertEquals("a", profiler.snapshotSortedDesc().get(0).getKey());
        String report = profiler.report();
        assertTrue(report.startsWith("loops=2 "), report);
        for (String part : new String[] {" a.inner*=", " loop=", " utilities.pre=", " utilities.post=", " log=", " pre.ClockUtility*="}) {
            assertTrue(report.contains(part), part + " missing from " + report);
        }
        assertFalse(report.contains("initLoop"), report);
        assertNotNull(telemetry.getLastValue("/Utilities/LoopProfiler/sections/a", Double.class));
        assertNotNull(telemetry.getLastAction("/Utilities/LoopProfiler/report"));

        profiler.enabled = false;
        op.periodic();
        assertEquals(2, profiler.getLoopCount());
        op.end();
    }

    static void sleep(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
    }
}

package first.robot.modules;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicLong;
import first.robot.opmodes.EnhancedOpMode;
import first.util.context.ModuleContext;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class ModuleManagerTest {
    static final AtomicLong now = new AtomicLong(1_000_000_000L);

    static class HostRobot extends OpModeRobot implements ModuleHost {
        final ModuleManager modules = new ModuleManager(this, now::get).setVoltageSource(() -> 11.5);

        @Override
        public ModuleManager getModuleManager() {
            return modules;
        }
    }

    static class TestModule implements Module {
        final String name;
        final List<String> log;
        boolean writeDuringInit;
        Command startup;
        ModuleContext context;

        TestModule(String name, List<String> log) {
            this.name = name;
            this.log = log;
        }

        @Override public void init(ModuleContext context) { this.context = context; log.add(name + ".init"); }
        @Override public void read() { log.add(name + ".read"); }
        @Override public void write() { log.add(name + ".write"); }
        @Override public void stop() { log.add(name + ".stop"); }
        @Override public Command startupCommand() { return startup; }
        @Override public boolean writeDuringInit() { return writeDuringInit; }
        @Override public String getName() { return name; }
    }

    static class TestOpMode extends EnhancedOpMode {
        boolean allowInitWrites = true;

        TestOpMode(OpModeRobot robot) {
            super(robot);
        }

        @Override protected void init() {}

        @Override
        public boolean shouldWriteDuringInit(Module module) {
            return allowInitWrites && super.shouldWriteDuringInit(module);
        }
    }

    @BeforeAll
    static void setup() {
        HAL.initialize();
    }

    @AfterEach
    void disable() {
        setEnabled(false);
        Scheduler.getDefault().cancelAll();
    }

    static void setEnabled(boolean enabled) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    static void loop(ModuleManager modules, List<String> log) {
        modules.read();
        log.add("commands");
        modules.write();
        now.addAndGet(10_000_000L);
    }

    @Test
    void phasesControlReadsAndWrites() {
        List<String> log = new ArrayList<>();
        try (HostRobot robot = new HostRobot()) {
            ModuleManager modules = robot.modules;
            TestModule a = modules.register(new TestModule("a", log));
            TestModule b = modules.register(new TestModule("b", log));
            b.writeDuringInit = true;
            assertSame(modules, a.context.manager());

            log.clear();
            loop(modules, log);
            assertEquals(RobotPhase.NO_OPMODE, a.context.phase());
            assertEquals(List.of("a.read", "b.read", "commands"), log, "no writes without an opmode");
            assertEquals(11.5, a.context.voltage());

            TestOpMode op = new TestOpMode(robot);
            assertSame(op, a.context.activeOpMode().orElseThrow());
            log.clear();
            loop(modules, log);
            assertEquals(RobotPhase.INIT, a.context.phase());
            assertEquals(List.of("a.read", "b.read", "commands"), log, "init writes wait for the delay");

            now.addAndGet(500_000_000L);
            log.clear();
            loop(modules, log);
            assertEquals(List.of("a.read", "b.read", "commands", "b.write"), log);

            op.allowInitWrites = false;
            log.clear();
            loop(modules, log);
            assertEquals(List.of("a.read", "b.read", "commands"), log, "the opmode can veto init writes");

            setEnabled(true);
            log.clear();
            loop(modules, log);
            assertEquals(RobotPhase.ENABLED, a.context.phase());
            assertEquals(List.of("a.read", "b.read", "commands", "a.write", "b.write"), log);
            assertEquals(0.01, a.context.dt(), 1e-9);

            op.close();
            assertTrue(a.context.activeOpMode().isEmpty());
        }
    }

    @Test
    void opModeSchedulesStartupCommandsAndStopsModulesOnEnd() {
        List<String> log = new ArrayList<>();
        try (HostRobot robot = new HostRobot()) {
            TestModule a = robot.modules.register(new TestModule("a", log));
            a.startup = a.run(Coroutine::park).named("Startup");
            TestOpMode op = new TestOpMode(robot);
            setEnabled(true);
            op.disabledPeriodic();
            op.start();
            assertTrue(Scheduler.getDefault().isScheduledOrRunning(a.startup));

            loop(robot.modules, log);

            // As in OpModeRobot: the disable is seen, the opmode ends, then robotPeriodic runs.
            setEnabled(false);
            log.clear();
            op.end();
            assertFalse(Scheduler.getDefault().isScheduledOrRunning(a.startup), "commands are canceled on end");
            assertEquals(List.of("a.stop"), log);
            loop(robot.modules, log);
            assertEquals(1, log.stream().filter("a.stop"::equals).count(), "modules are stopped once");
            op.close();
        }
    }

    @Test
    void disablingWithoutAnOpModeStopsModules() {
        List<String> log = new ArrayList<>();
        try (HostRobot robot = new HostRobot()) {
            robot.modules.register(new TestModule("a", log));
            setEnabled(true);
            loop(robot.modules, log);
            setEnabled(false);
            log.clear();
            loop(robot.modules, log);
            assertEquals("a.stop", log.get(0));
        }
    }

    @Test
    void moduleRobotRunsReadPeriodicSchedulerWrite() {
        List<String> log = new ArrayList<>();
        class TestRobot extends ModuleRobot {
            @Override protected void periodic() { log.add("periodic"); }
        }
        try (TestRobot robot = new TestRobot()) {
            TestModule a = robot.getModuleManager().register(new TestModule("a", log));
            setEnabled(true);
            Scheduler.getDefault().schedule(a.run(c -> log.add("command")).named("Once"));
            log.clear();
            robot.robotPeriodic();
            assertEquals(List.of("a.read", "periodic", "command", "a.write"), log);
        }
    }
}

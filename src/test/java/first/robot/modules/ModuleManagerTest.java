package first.robot.modules;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;

class ModuleManagerTest {
    static final MockTelemetryBackend telemetry = new MockTelemetryBackend();

    @BeforeAll
    static void setup() {
        HAL.initialize();
        TelemetryRegistry.registerBackend("/", telemetry);
    }

    static class TestModule implements Module {
        final String name;
        int logs;
        boolean fail;

        TestModule(String name) {
            this.name = name;
        }

        @Override public String getName() { return name; }

        @Override
        public void log(TelemetryTable table) {
            logs++;
            if (fail) {
                throw new IllegalStateException("boom");
            }
            table.log("logs", logs);
        }
    }

    @Test
    void logsEachModuleToItsOwnTable() {
        ModuleManager modules = new ModuleManager();
        TestModule a = modules.register(new TestModule("ModA"));
        TestModule b = modules.register(new TestModule("ModB"));
        assertThrows(IllegalArgumentException.class, () -> modules.register(a));
        assertSame(a, modules.getModule(TestModule.class).orElseThrow());
        assertEquals(2, modules.getModules().size());

        modules.log();
        assertEquals(1, telemetry.getLastValue("/Modules/ModA/logs", Integer.class));
        assertEquals(1, telemetry.getLastValue("/Modules/ModB/logs", Integer.class));

        modules.setLoggingEnabled(false);
        modules.log();
        assertEquals(1, a.logs);
        modules.setLoggingEnabled(true);

        a.fail = true;
        modules.log();
        modules.log();
        assertEquals(2, a.logs, "a module whose log throws stops being logged");
        assertEquals(3, b.logs);
    }

    static class StoppableModule implements Module, Stoppable {
        final String name;
        final java.util.List<String> log;
        boolean fail;

        StoppableModule(String name, java.util.List<String> log) {
            this.name = name;
            this.log = log;
        }

        @Override public String getName() { return name; }

        @Override
        public void stop() {
            log.add(name);
            if (fail) {
                throw new IllegalStateException(name);
            }
        }
    }

    @Test
    void stopAllStopsEveryStoppableEvenIfOneThrows() {
        java.util.List<String> log = new java.util.ArrayList<>();
        ModuleManager modules = new ModuleManager();
        StoppableModule a = modules.register(new StoppableModule("StopA", log));
        modules.register(new TestModule("NotStoppable"));
        StoppableModule b = modules.register(new StoppableModule("StopB", log));
        a.fail = true;
        b.fail = true;

        IllegalStateException e = assertThrows(IllegalStateException.class, modules::stopAll);
        assertEquals(java.util.List.of("StopA", "StopB"), log);
        assertEquals("StopA", e.getMessage());
        assertEquals(1, e.getSuppressed().length);
    }
}

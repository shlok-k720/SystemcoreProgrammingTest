package first.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;

class RobotLoggingTest {
    @Test
    void epilogueLogsThroughTheContainer() {
        HAL.initialize();
        MockTelemetryBackend telemetry = new MockTelemetryBackend();
        TelemetryRegistry.registerBackend("/Robot", telemetry);
        try (Robot robot = new Robot()) {
            robot.robotPeriodic();
            assertNotNull(telemetry.getLastAction("/Robot/container/drivetrain/action"));
            assertNotNull(telemetry.getLastValue("/Robot/container/drivetrain/yawRadians", Double.class));

            robot.disabledInit();
            robot.robotPeriodic();
            assertTrue(telemetry.getLastAction("/Robot/container/drivetrain/action").toString().contains("Stopped"),
                telemetry.getLastAction("/Robot/container/drivetrain/action").toString());
        }
    }
}

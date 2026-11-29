package first.util.a301;

import static org.junit.jupiter.api.Assertions.*;

import java.util.EnumMap;
import java.util.Map;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;

import first.util.a301.MecanumWheelVelocityController.Wheel;
import first.util.a301.MecanumWheelVelocityController.WheelIO;

class MecanumWheelVelocityControllerTest {
    private final Map<Wheel, Double> commands = new EnumMap<>(Wheel.class);
    private int stops;
    private Wheel failed;
    private Wheel invalidFeedback;
    private Wheel throwingWheel;
    private final WheelIO io = new WheelIO() {
        @Override public String checkFeedback(Wheel wheel) {
            return wheel == invalidFeedback ? "stale encoder" : null;
        }
        @Override public String setVelocity(Wheel wheel, double rpm) {
            if (wheel == throwingWheel) throw new IllegalStateException("I/O failure");
            commands.put(wheel, rpm);
            return wheel == failed ? "CAN_ERROR" : null;
        }
        @Override public void stop() { stops++; }
    };
    private final MecanumDriveKinematics kinematics = new MecanumDriveKinematics(
        new Translation2d(0.15, 0.15), new Translation2d(0.15, -0.15),
        new Translation2d(-0.15, 0.15), new Translation2d(-0.15, -0.15));
    private final MecanumWheelVelocityController controller =
        new MecanumWheelVelocityController(kinematics, 2, 0.1, io);

    @BeforeAll static void initialize() { HAL.initialize(); }

    @Test
    void convertsAndDesaturatesWheelSetpointsInRpm() {
        controller.accept(new ChassisVelocities(2, 2, 0));
        assertEquals(0, commands.get(Wheel.FRONT_LEFT), 1e-8);
        assertEquals(1200, commands.get(Wheel.FRONT_RIGHT), 1e-8);
        assertEquals(1200, commands.get(Wheel.BACK_LEFT), 1e-8);
        assertEquals(0, commands.get(Wheel.BACK_RIGHT), 1e-8);
        controller.accept(new ChassisVelocities(0, 0, 1));
        assertEquals(-180, commands.get(Wheel.FRONT_LEFT), 1e-8);
        assertEquals(180, commands.get(Wheel.FRONT_RIGHT), 1e-8);
        assertEquals(-180, commands.get(Wheel.BACK_LEFT), 1e-8);
        assertEquals(180, commands.get(Wheel.BACK_RIGHT), 1e-8);
    }

    @Test
    void zeroAndFaultStopEveryWheel() {
        controller.accept(new ChassisVelocities());
        assertEquals(1, stops);
        failed = Wheel.FRONT_RIGHT;
        assertThrows(IllegalStateException.class, () -> controller.accept(new ChassisVelocities(1, 0, 0)));
        assertEquals(2, stops);
        assertFalse(commands.containsKey(Wheel.BACK_LEFT));
        assertThrows(IllegalArgumentException.class,
            () -> controller.accept(new ChassisVelocities(Double.NaN, 0, 0)));
        assertEquals(3, stops);
    }

    @Test
    void rejectsInvalidLimits() {
        assertThrows(IllegalArgumentException.class,
            () -> new MecanumWheelVelocityController(kinematics, 0, 0.1, io));
        assertThrows(IllegalArgumentException.class,
            () -> new MecanumWheelVelocityController(kinematics, 1, 0, io));
    }

    @Test
    void checksAllFeedbackBeforeCommandingAnyMotor() {
        invalidFeedback = Wheel.BACK_RIGHT;
        assertThrows(IllegalStateException.class, () -> controller.accept(new ChassisVelocities(1, 0, 0)));
        assertEquals(1, stops);
        assertTrue(commands.isEmpty());
    }

    @Test
    void stopsIfMotorCallThrowsAfterEarlierSetpoint() {
        throwingWheel = Wheel.FRONT_RIGHT;
        assertThrows(IllegalStateException.class, () -> controller.accept(new ChassisVelocities(1, 0, 0)));
        assertTrue(commands.containsKey(Wheel.FRONT_LEFT));
        assertEquals(1, stops);
    }
}

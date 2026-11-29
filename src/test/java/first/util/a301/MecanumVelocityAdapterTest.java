package first.util.a301;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;

class MecanumVelocityAdapterTest {
    private final MecanumDriveKinematics kinematics = new MecanumDriveKinematics(
        new Translation2d(0.15, 0.15), new Translation2d(0.15, -0.15),
        new Translation2d(-0.15, 0.15), new Translation2d(-0.15, -0.15));
    private final MecanumVelocityAdapter adapter = new MecanumVelocityAdapter(kinematics, 2);

    @Test
    void convertsWpilibAxesAndDesaturates() {
        assertArrayEquals(new double[] {0.5, 0.5, 0.5, 0.5},
            adapter.throttles(new ChassisVelocities(1, 0, 0)), 1e-9);
        assertArrayEquals(new double[] {-0.5, 0.5, 0.5, -0.5},
            adapter.throttles(new ChassisVelocities(0, 1, 0)), 1e-9);
        assertArrayEquals(new double[] {-0.15, 0.15, -0.15, 0.15},
            adapter.throttles(new ChassisVelocities(0, 0, 1)), 1e-9);
        assertArrayEquals(new double[] {0, 1, 1, 0},
            adapter.throttles(new ChassisVelocities(2, 2, 0)), 1e-9);
    }

    @Test
    void rejectsInvalidInputs() {
        assertThrows(IllegalArgumentException.class, () -> new MecanumVelocityAdapter(kinematics, 0));
        assertThrows(IllegalArgumentException.class,
            () -> new MecanumVelocityAdapter(kinematics, Double.NaN));
        assertThrows(IllegalArgumentException.class,
            () -> adapter.throttles(new ChassisVelocities(Double.NaN, 0, 0)));
    }
}

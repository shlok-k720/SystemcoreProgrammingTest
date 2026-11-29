package first.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.concurrent.atomic.AtomicInteger;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;

import first.robot.constants.configurations.IMUConfig;

class IMUTest {
    private double gyroRad;

    private MecanumLocalizer localizer() {
        var kinematics = new MecanumDriveKinematics(new Translation2d(0.15, 0.15), new Translation2d(0.15, -0.15),
            new Translation2d(-0.15, 0.15), new Translation2d(-0.15, -0.15));
        return new MecanumLocalizer(kinematics, () -> new MecanumDriveWheelPositions(0, 0, 0, 0),
            () -> new Rotation2d(gyroRad), () -> 0.0);
    }

    @Test
    void localizerImuReadsAndResetsPoseHeading() {
        var localizer = localizer();
        localizer.setPose(new Pose2d(1, 2, new Rotation2d(0.5)));
        IMU imu = localizer.createIMU();
        assertEquals(0.5, imu.getYawRadians(), 1e-9);

        imu.resetYaw();
        assertEquals(0.0, imu.getYawRadians(), 1e-9);
        assertEquals(1.0, localizer.getPose().getX(), 1e-9);
        assertEquals(2.0, localizer.getPose().getY(), 1e-9);
    }

    @Test
    void lazyCreatesOnFirstUseOnly() {
        var localizer = localizer();
        var created = new AtomicInteger();
        IMU imu = IMU.lazy(() -> {
            created.incrementAndGet();
            return localizer.createIMU();
        });
        assertEquals(0, created.get());
        imu.getYaw();
        imu.resetYaw();
        assertEquals(1, created.get());
    }

    @Test
    void imuConfigRequiresEveryField() {
        assertThrows(NullPointerException.class, () -> IMUConfig.configure(c -> c.source = IMUConfig.Source.ONBOARD));
        var config = IMUConfig.configure(c -> {
            c.source = IMUConfig.Source.LOCALIZER;
            c.mountOrientation = org.wpilib.hardware.imu.OnboardIMU.MountOrientation.FLAT;
        });
        assertEquals(IMUConfig.Source.LOCALIZER, config.source());
    }
}

package first.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;

class OdometryLocalizerTest {
    private double x;
    private double y;
    private double headingRad;
    private double time;
    private double wheels;

    @Test
    void twoDeadWheelTracksStraightLineAndVelocity() {
        var localizer = new TwoDeadWheelLocalizer(0.1, -0.05, () -> x, () -> y,
            () -> new Rotation2d(headingRad), () -> time);
        localizer.update();

        x = 1.0;
        y = 0.5;
        time = 0.5;
        localizer.update();

        assertEquals(1.0, localizer.getPose().getX(), 1e-9);
        assertEquals(0.5, localizer.getPose().getY(), 1e-9);
        assertEquals(2.0, localizer.getRobotRelativeVelocity().vx, 1e-9);
        assertEquals(1.0, localizer.getRobotRelativeVelocity().vy, 1e-9);
    }

    @Test
    void twoDeadWheelCompensatesPureRotation() {
        // Rotating in place by dθ moves the X wheel (at y=+0.1) backward by 0.1·dθ.
        var localizer = new TwoDeadWheelLocalizer(0.1, 0.0, () -> x, () -> y,
            () -> new Rotation2d(headingRad), () -> time);
        headingRad = Math.PI / 2;
        x = -0.1 * Math.PI / 2;
        localizer.update();
        assertEquals(0.0, localizer.getPose().getTranslation().getNorm(), 1e-9);
        assertEquals(Math.PI / 2, localizer.getPose().getRotation().getRadians(), 1e-9);
    }

    @Test
    void setPoseTeleportsWithoutVelocitySpike() {
        var localizer = new TwoDeadWheelLocalizer(0, 0, () -> x, () -> y,
            () -> new Rotation2d(headingRad), () -> time);
        localizer.update();
        localizer.setPose(new Pose2d(3, 4, Rotation2d.CCW_PI_2));
        time = 0.01;
        localizer.update();
        assertEquals(3, localizer.getPose().getX(), 1e-9);
        assertEquals(0, localizer.getRobotRelativeVelocity().vx, 1e-9);

        x = 1; // forward 1 m while facing +y
        time = 0.02;
        localizer.update();
        assertEquals(3, localizer.getPose().getX(), 1e-9);
        assertEquals(5, localizer.getPose().getY(), 1e-9);
    }

    @Test
    void mecanumDrivesForward() {
        var kinematics = new MecanumDriveKinematics(new Translation2d(0.15, 0.15), new Translation2d(0.15, -0.15),
            new Translation2d(-0.15, 0.15), new Translation2d(-0.15, -0.15));
        var localizer = new MecanumLocalizer(kinematics,
            () -> new MecanumDriveWheelPositions(wheels, wheels, wheels, wheels),
            () -> new Rotation2d(headingRad), () -> time);
        wheels = 2.0;
        time = 1.0;
        localizer.update();
        assertEquals(2.0, localizer.getPose().getX(), 1e-9);
        assertEquals(0.0, localizer.getPose().getY(), 1e-9);
    }

    @Test
    void setHeadingKeepsTranslationAndTracksFromNewHeading() {
        var kinematics = new MecanumDriveKinematics(new Translation2d(0.15, 0.15), new Translation2d(0.15, -0.15),
            new Translation2d(-0.15, 0.15), new Translation2d(-0.15, -0.15));
        var localizer = new MecanumLocalizer(kinematics,
            () -> new MecanumDriveWheelPositions(wheels, wheels, wheels, wheels),
            () -> new Rotation2d(headingRad), () -> time);
        wheels = 1.0;
        localizer.update();

        headingRad = 0.7; // gyro drifted; the driver re-zeroes forward
        localizer.setHeading(Rotation2d.ZERO);
        assertEquals(1.0, localizer.getPose().getX(), 1e-9);
        assertEquals(0.0, localizer.getPose().getRotation().getRadians(), 1e-9);

        headingRad = 0.7 + Math.PI / 2;
        localizer.update();
        assertEquals(Math.PI / 2, localizer.getPose().getRotation().getRadians(), 1e-9);
    }
}

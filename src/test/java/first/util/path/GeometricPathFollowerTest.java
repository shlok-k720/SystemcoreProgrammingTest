package first.util.path;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.localization.Localizer;

class GeometricPathFollowerTest {
    private final Scheduler scheduler = Scheduler.createIndependentScheduler();
    private final Mechanism drivetrain = new Mechanism() {
        @Override public Scheduler getRegisteredScheduler() { return scheduler; }
        @Override public boolean controllableDuringDisabled() { return true; }
    };
    private final FakeLocalizer localizer = new FakeLocalizer();
    private final List<ChassisVelocities> outputs = new ArrayList<>();
    private double time;

    private static class FakeLocalizer implements Localizer {
        Pose2d pose = Pose2d.ZERO;
        ChassisVelocities velocity = new ChassisVelocities();
        boolean healthy = true;
        @Override public void update() {}
        @Override public Pose2d getPose() { return pose; }
        @Override public ChassisVelocities getRobotRelativeVelocity() { return velocity; }
        @Override public void setPose(Pose2d value) { pose = value; }
        @Override public boolean isHealthy() { return healthy; }
        @Override public String getStatus() { return healthy ? "OK" : "FAULT"; }
    }

    @BeforeAll static void initialize() { HAL.initialize(); }

    private BezierPath path() {
        return new BezierPath(Pose2d.ZERO, new Translation2d(1, 0), new Translation2d(2, 0),
            new Pose2d(3, 0, Rotation2d.fromDegrees(90)), 100);
    }

    private GeometricPathFollower.Config config() {
        return new GeometricPathFollower.Config(2, 1, 3, 1, 0.5, 2, 0.5, 0.1,
            1, 3, 0.05, 0.05, 0.05, 0.05, 10);
    }

    private GeometricPathFollower follower() {
        return new GeometricPathFollower(path(), localizer, drivetrain, outputs::add, config(), () -> time);
    }

    private ChassisVelocities last() { return outputs.getLast(); }

    @Test
    void projectionCorrectionHeadingAndDampingUseActualPose() {
        localizer.pose = new Pose2d(1, 1, Rotation2d.ZERO);
        localizer.velocity = new ChassisVelocities(0, 0.4, 0.2);
        var command = follower();
        scheduler.schedule(command);
        scheduler.run();
        assertEquals(1, command.getProgressMeters(), 1e-8);
        assertTrue(last().vx > 0);
        assertTrue(last().vy < -1);
        assertEquals(Math.PI / 3 - 0.1, last().omega, 1e-8);
        scheduler.cancel(command);
        assertEquals(GeometricPathFollower.Result.CANCELED, command.getResult());
        assertEquals(0, last().vx, 1e-9);
    }

    @Test
    void slowsNearEndAndRequiresLowVelocityToFinish() {
        var command = follower();
        localizer.pose = new Pose2d(2.9, 0, Rotation2d.fromDegrees(87));
        scheduler.schedule(command);
        scheduler.run();
        assertEquals(Math.sqrt(0.2), last().toFieldRelative(localizer.pose.getRotation()).vx, 1e-6);
        localizer.pose = new Pose2d(3, 0, Rotation2d.fromDegrees(90));
        localizer.velocity = new ChassisVelocities(0.2, 0, 0);
        time = 1;
        scheduler.run();
        assertEquals(GeometricPathFollower.Result.RUNNING, command.getResult());
        localizer.velocity = new ChassisVelocities();
        time = 1.1;
        scheduler.run();
        assertEquals(GeometricPathFollower.Result.SUCCEEDED, command.getResult());
        assertEquals(0, last().vx, 1e-9);
    }

    @Test
    void failsSafelyOnLocalizerFaultAndTimeout() {
        var command = follower();
        scheduler.schedule(command);
        scheduler.run();
        localizer.healthy = false;
        scheduler.run();
        assertEquals(GeometricPathFollower.Result.LOCALIZATION_FAULT, command.getResult());
        assertEquals(0, last().vx, 1e-9);
        localizer.healthy = true;
        scheduler.schedule(command);
        scheduler.run();
        time = 10;
        scheduler.run();
        assertEquals(GeometricPathFollower.Result.TIMED_OUT, command.getResult());
        assertEquals(0, last().vx, 1e-9);
    }

    @Test
    void followsStraightPathInSimpleClosedLoopSimulation() {
        var command = follower();
        scheduler.schedule(command);
        for (int i = 0; i < 950 && command.getResult() != GeometricPathFollower.Result.SUCCEEDED; i++) {
            scheduler.run();
            ChassisVelocities robot = last();
            ChassisVelocities field = robot.toFieldRelative(localizer.pose.getRotation());
            double dt = 0.01;
            localizer.pose = new Pose2d(localizer.pose.getX() + field.vx * dt,
                localizer.pose.getY() + field.vy * dt,
                new Rotation2d(localizer.pose.getRotation().getRadians() + field.omega * dt));
            localizer.velocity = robot;
            time += dt;
        }
        assertEquals(GeometricPathFollower.Result.SUCCEEDED, command.getResult());
        assertTrue(localizer.pose.getTranslation().getDistance(new Translation2d(3, 0)) <= 0.05);
    }

    @Test
    void followsCurveAndRecoversFromDisplacement() {
        var curve = new BezierPath(Pose2d.ZERO, new Translation2d(1, 0), new Translation2d(2, 1),
            new Pose2d(3, 1, Rotation2d.fromDegrees(90)), 200);
        var command = new GeometricPathFollower(curve, localizer, drivetrain, outputs::add, config(), () -> time);
        scheduler.schedule(command);
        for (int i = 0; i < 950 && command.getResult() != GeometricPathFollower.Result.SUCCEEDED; i++) {
            scheduler.run();
            ChassisVelocities robot = last();
            ChassisVelocities field = robot.toFieldRelative(localizer.pose.getRotation());
            double dt = 0.01;
            double disturbance = i == 60 ? 0.35 : 0;
            localizer.pose = new Pose2d(localizer.pose.getX() + field.vx * dt,
                localizer.pose.getY() + field.vy * dt + disturbance,
                new Rotation2d(localizer.pose.getRotation().getRadians() + field.omega * dt));
            localizer.velocity = robot;
            time += dt;
        }
        assertEquals(GeometricPathFollower.Result.SUCCEEDED, command.getResult());
        assertTrue(localizer.pose.getTranslation().getDistance(new Translation2d(3, 1)) <= 0.05);
    }

    @Test
    void rejectsInvalidVelocityAndStops() {
        var command = follower();
        scheduler.schedule(command);
        scheduler.run();
        localizer.velocity = new ChassisVelocities(Double.NaN, 0, 0);
        scheduler.run();
        assertEquals(GeometricPathFollower.Result.INVALID_DATA, command.getResult());
        assertEquals(0, last().vx, 1e-9);
    }

    @Test
    void curvedPathUsesCentripetalCorrectionAndCancellationStops() {
        var curve = new BezierPath(Pose2d.ZERO, new Translation2d(1, 0),
            new Translation2d(2, 1), new Pose2d(3, 1, Rotation2d.ZERO), 100);
        localizer.velocity = new ChassisVelocities(1, 0, 0);
        var command = new GeometricPathFollower(curve, localizer, drivetrain, outputs::add, config(), () -> time);
        scheduler.schedule(command);
        scheduler.run();
        assertTrue(curve.atDistance(0).curvature() > 0);
        assertTrue(last().vy > 0);
        scheduler.cancel(command);
        assertEquals(GeometricPathFollower.Result.CANCELED, command.getResult());
        assertEquals(0, last().vy, 1e-9);
    }

    @Test
    void bezierProjectionAndValidation() {
        BezierPath straight = path();
        assertEquals(3, straight.length(), 1e-8);
        assertEquals(0.5, straight.project(new Translation2d(2, 1), 0, 0.5).distance(), 1e-8);
        assertEquals(1, straight.project(new Translation2d(1, 1), 0, 3).distance(), 1e-8);
        assertEquals(30, straight.atDistance(1).heading().getDegrees(), 1e-8);
        assertThrows(IllegalArgumentException.class,
            () -> new BezierPath(Pose2d.ZERO, Translation2d.ZERO, Translation2d.ZERO, Pose2d.ZERO, 10));
        assertThrows(IllegalArgumentException.class, () -> straight.project(Translation2d.ZERO, 2, 1));
    }
}

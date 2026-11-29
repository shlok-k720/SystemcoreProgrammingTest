package first.util.path;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectoryGenerator;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.math.trajectory.TrajectoryConfig;

import first.robot.localization.Localizer;
import first.util.path.HolonomicPathFollower.FinishCriteria;
import first.util.path.HolonomicPathFollower.Result;

class HolonomicPathFollowerTest {
    private final Scheduler scheduler = Scheduler.createIndependentScheduler();
    private final Mechanism drivetrain = new Mechanism() {
        @Override public Scheduler getRegisteredScheduler() { return scheduler; }
        @Override public boolean controllableDuringDisabled() { return true; }
    };
    private final FakeLocalizer localizer = new FakeLocalizer();
    private final List<ChassisVelocities> outputs = new ArrayList<>();
    private double time;

    @BeforeAll
    static void initialize() {
        HAL.initialize();
    }

    private static class FakeLocalizer implements Localizer {
        Pose2d pose = Pose2d.ZERO;
        boolean healthy = true;
        @Override public void update() {}
        @Override public Pose2d getPose() { return pose; }
        @Override public ChassisVelocities getRobotRelativeVelocity() { return new ChassisVelocities(); }
        @Override public void setPose(Pose2d pose) { this.pose = pose; }
        @Override public boolean isHealthy() { return healthy; }
        @Override public String getStatus() { return healthy ? "READY" : "FAULT"; }
    }

    private HolonomicTrajectory trajectory(Pose2d start, Pose2d end, ChassisVelocities velocity) {
        return new HolonomicTrajectory(List.of(
            new HolonomicSample(0, start, velocity, new ChassisAccelerations()),
            new HolonomicSample(1, end, velocity, new ChassisAccelerations())));
    }

    private HolonomicPathFollower follower(Trajectory<? extends HolonomicSample> trajectory, FinishCriteria finish) {
        return new HolonomicPathFollower(trajectory, localizer, drivetrain, outputs::add,
            new PIDController(1, 0, 0, 0.01), new PIDController(1, 0, 0, 0.01),
            new PIDController(1, 0, 0, 0.01), finish, () -> time);
    }

    private ChassisVelocities last() {
        return outputs.getLast();
    }

    private void assertStopped() {
        assertEquals(0, last().vx, 1e-9);
        assertEquals(0, last().vy, 1e-9);
        assertEquals(0, last().omega, 1e-9);
    }

    @Test
    void combinesFieldFeedforwardAndFeedbackInRobotFrameAndWrapsHeading() {
        localizer.pose = new Pose2d(0, 0, Rotation2d.fromDegrees(179));
        Pose2d target = new Pose2d(1, 2, Rotation2d.fromDegrees(-179));
        var command = follower(trajectory(target, target, new ChassisVelocities(1, 0, 0.5)),
            new FinishCriteria(0.05, 0.05, 1));
        assertTrue(command.requires(drivetrain));
        scheduler.schedule(command);
        scheduler.run();
        ChassisVelocities expected = new ChassisVelocities(2, 2, 0.5 + Math.toRadians(2))
            .toRobotRelative(localizer.pose.getRotation());
        assertEquals(expected.vx, last().vx, 1e-9);
        assertEquals(expected.vy, last().vy, 1e-9);
        assertEquals(expected.omega, last().omega, 1e-9);
        scheduler.cancel(command);
        assertEquals(Result.CANCELED, command.getResult());
        assertStopped();
    }

    @Test
    void settlesWithoutEndFeedforwardAndSucceeds() {
        Pose2d end = new Pose2d(1, 0, Rotation2d.ZERO);
        var command = follower(trajectory(Pose2d.ZERO, end, new ChassisVelocities(1, 0, 0)),
            new FinishCriteria(0.05, 0.05, 2));
        scheduler.schedule(command);
        scheduler.run();
        time = 1;
        scheduler.run();
        assertEquals(1, last().vx, 1e-9);
        assertEquals(Result.RUNNING, command.getResult());
        localizer.pose = end;
        time = 1.1;
        scheduler.run();
        assertEquals(Result.SUCCEEDED, command.getResult());
        assertStopped();
    }

    @Test
    void followsGeneratedWpilibSplineAtIntermediateTime() {
        Pose2d end = new Pose2d(2, 0, Rotation2d.ZERO);
        var trajectory = DrivetrainSplineTrajectoryGenerator.generate(
            Pose2d.ZERO, List.of(), end, new TrajectoryConfig(1, 1));
        var command = follower(trajectory, new FinishCriteria(0.05, 0.05, 1));
        scheduler.schedule(command);
        scheduler.run();
        time = trajectory.duration() / 2;
        var sample = trajectory.sampleAt(time);
        scheduler.run();
        assertEquals(sample.velocity.vx + sample.pose.getX(), last().vx, 1e-8);
        assertEquals(Result.RUNNING, command.getResult());
        scheduler.cancel(command);
        assertStopped();
    }

    @Test
    void timesOutAndStopsWhenGoalIsNotReached() {
        var command = follower(trajectory(Pose2d.ZERO, new Pose2d(1, 0, Rotation2d.ZERO),
            new ChassisVelocities(1, 0, 0)), new FinishCriteria(0.05, 0.05, 0.5));
        scheduler.schedule(command);
        scheduler.run();
        time = 1.5;
        scheduler.run();
        assertEquals(Result.TIMED_OUT, command.getResult());
        assertStopped();
    }

    @Test
    void unhealthyLocalizationAndInvalidClockStopTheCommand() {
        var trajectory = trajectory(Pose2d.ZERO, new Pose2d(1, 0, Rotation2d.ZERO),
            new ChassisVelocities(1, 0, 0));
        var command = follower(trajectory, new FinishCriteria(0, 0, 1));
        scheduler.schedule(command);
        scheduler.run();
        localizer.healthy = false;
        time = 0.1;
        scheduler.run();
        assertEquals(Result.LOCALIZATION_FAULT, command.getResult());
        assertStopped();

        localizer.healthy = true;
        scheduler.schedule(command);
        scheduler.run();
        time = -1;
        scheduler.run();
        assertEquals(Result.INVALID_DATA, command.getResult());
        assertStopped();
    }

    @Test
    void invalidPoseFailsAndStopsAndCommandCanBeReused() {
        var trajectory = trajectory(Pose2d.ZERO, new Pose2d(1, 0, Rotation2d.ZERO),
            new ChassisVelocities(1, 0, 0));
        var command = follower(trajectory, new FinishCriteria(0.05, 0.05, 1));
        scheduler.schedule(command);
        scheduler.run();
        localizer.pose = new Pose2d(Double.NaN, 0, Rotation2d.ZERO);
        scheduler.run();
        assertEquals(Result.INVALID_DATA, command.getResult());
        assertStopped();

        localizer.pose = Pose2d.ZERO;
        time = 2;
        scheduler.schedule(command);
        scheduler.run();
        assertEquals(Result.RUNNING, command.getResult());
        scheduler.cancel(command);
        assertEquals(Result.CANCELED, command.getResult());
        assertStopped();
    }

    @Test
    void conflictingCommandInterruptsFollowerAndStopsOutput() {
        var command = follower(trajectory(Pose2d.ZERO, new Pose2d(1, 0, Rotation2d.ZERO),
            new ChassisVelocities(1, 0, 0)), new FinishCriteria(0.05, 0.05, 1));
        scheduler.schedule(command);
        scheduler.run();
        assertEquals(1, last().vx, 1e-9);
        var replacement = drivetrain.runRepeatedly(() -> {}).named("Replacement");
        scheduler.schedule(replacement);
        scheduler.run();
        assertEquals(Result.CANCELED, command.getResult());
        assertStopped();
        scheduler.cancel(replacement);
    }

    @Test
    void validatesConfiguration() {
        assertThrows(IllegalArgumentException.class, () -> new FinishCriteria(-1, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> new FinishCriteria(0, Double.NaN, 0));
        var invalid = trajectory(Pose2d.ZERO, Pose2d.ZERO,
            new ChassisVelocities(Double.NaN, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> follower(invalid, new FinishCriteria(0, 0, 0)));
        var invalidAcceleration = new HolonomicTrajectory(List.of(
            new HolonomicSample(0, Pose2d.ZERO, new ChassisVelocities(), null)));
        assertThrows(IllegalArgumentException.class,
            () -> follower(invalidAcceleration, new FinishCriteria(0, 0, 0)));
    }
}

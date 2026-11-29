package first.util.path;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.PathTracker;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.localization.Localizer;

class ForesightCommandTest {
    private final Scheduler scheduler = Scheduler.createIndependentScheduler();
    private final Mechanism mechanism = new Mechanism() {
        @Override public Scheduler getRegisteredScheduler() { return scheduler; }
        @Override public boolean controllableDuringDisabled() { return true; }
    };
    private final FakeLocalizer localizer = new FakeLocalizer();
    private final List<double[]> outputs = new ArrayList<>();
    private final PedroMecanumDrive drive = new PedroMecanumDrive(outputs::add);
    private double time;

    @BeforeAll static void initialize() { HAL.initialize(); }

    private static class FakeLocalizer implements Localizer {
        Pose2d pose = Pose2d.ZERO;
        ChassisVelocities velocity = new ChassisVelocities();
        boolean healthy = true;
        @Override public void update() {}
        @Override public Pose2d getPose() { return pose; }
        @Override public ChassisVelocities getRobotRelativeVelocity() { return velocity; }
        @Override public void setPose(Pose2d pose) { this.pose = pose; }
        @Override public boolean isHealthy() { return healthy; }
        @Override public String getStatus() { return healthy ? "OK" : "FAULT"; }
    }

    private ForesightConfig config() {
        return new ForesightConfig(c -> {
            c.headingFeedback.set(Controller.proportional(0.5));
            c.forwardTranslational.set(Controller.proportional(0.04));
            c.strafeTranslational.set(Controller.proportional(0.04));
            c.brake.set(Controller.proportional(0.02));
            c.coast.set(Controller.proportional(0.02));
            c.linearBrakeCoefficients.set(Matrix.diag(0.03, 0.03));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.005, 0.005));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.02));
            c.maxAchievableForwardVelocity.set(40.0);
            c.maxAchievableStrafeVelocity.set(30.0);
            c.naturalForwardDeceleration.set(30.0);
            c.naturalStrafeDeceleration.set(25.0);
        });
    }

    private ForesightCommand command() {
        var path = Paths.line(new Pose(0, 0, 0), new Pose(40, 0, 0)).constant(0);
        return new ForesightCommand(path, localizer, mechanism, drive, config(),
            new ForesightCommand.FinishCriteria(0.05, 0.05, 0.05, 0.05, 5), () -> time);
    }

    @Test
    void followsPathAndHoldsUntilActuallyStoppedAtEndpoint() {
        var command = command();
        assertTrue(command.requires(mechanism));
        scheduler.schedule(command);
        scheduler.run();
        assertTrue(outputs.getLast()[0] > 0);
        localizer.pose = new Pose2d(40 * 0.0254, 0, Rotation2d.ZERO);
        localizer.velocity = new ChassisVelocities(0.2, 0, 0);
        time = 0.1;
        scheduler.run();
        time = 0.2;
        scheduler.run();
        assertEquals(ForesightCommand.Result.RUNNING, command.getResult());
        localizer.velocity = new ChassisVelocities();
        time = 0.3;
        scheduler.run();
        assertEquals(ForesightCommand.Result.SUCCEEDED, command.getResult());
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);
    }

    @Test
    void faultAndInterruptionStop() {
        var command = command();
        scheduler.schedule(command);
        scheduler.run();
        localizer.healthy = false;
        scheduler.run();
        assertEquals(ForesightCommand.Result.LOCALIZATION_FAULT, command.getResult());
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);
        localizer.healthy = true;
        scheduler.schedule(command);
        scheduler.run();
        scheduler.cancel(command);
        assertEquals(ForesightCommand.Result.CANCELED, command.getResult());
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);
    }

    @Test
    void mecanumMixAndPriorityScalingRespectWheelLimits() {
        drive.drive(new DrivePowers(0.5, 0, 0), false);
        assertArrayEquals(new double[] {0.5, 0.5, 0.5, 0.5}, outputs.getLast(), 1e-9);
        drive.drive(new DrivePowers(0, 0.5, 0), false);
        assertArrayEquals(new double[] {-0.5, 0.5, 0.5, -0.5}, outputs.getLast(), 1e-9);
        drive.drive(new DrivePowers(0, 0, 0.5), false);
        assertArrayEquals(new double[] {-0.5, 0.5, -0.5, 0.5}, outputs.getLast(), 1e-9);
        assertEquals(0.5, drive.maxScaling(new DrivePowers(0.5, 0, 0),
            new DrivePowers(1, 0, 0)), 1e-9);
        drive.drive(new DrivePowers(1, 1, 1), false);
        for (double power : outputs.getLast()) assertTrue(Math.abs(power) <= 1);
        assertEquals(1 / (Math.sqrt(0.5) / 40 + Math.sqrt(0.5) / 30),
            drive.interpolateVelocity(40, 30, Math.PI / 4), 1e-9);
    }

    @Test
    void convertsRobotRelativeVelocityAndPoseBeforeRunningUpstreamForesight() {
        var path = Paths.line(new Pose(0, 0, 0), new Pose(40, 0, 0)).constant(0);
        localizer.pose = new Pose2d(0.254, 0.0508, new Rotation2d(0.4));
        localizer.velocity = new ChassisVelocities(0.254, 0.127, 0.2);
        var reference = new Foresight(config());
        reference.reset();
        DrivePowers expected = reference.calculatePath(drive, new PathTracker(path),
            MotionState.ofTwist(new Pose(10, 2, 0.4), new Twist(10, 5, 0.2)), 0);
        drive.drive(expected, false);
        double[] expectedWheels = outputs.getLast().clone();
        outputs.clear();
        var command = new ForesightCommand(path, localizer, mechanism, drive, config(),
            new ForesightCommand.FinishCriteria(0.05, 0.05, 0.05, 0.05, 5), () -> time);
        scheduler.schedule(command);
        scheduler.run();
        assertArrayEquals(expectedWheels, outputs.getLast(), 1e-9);
        scheduler.cancel(command);
    }

    @Test
    void projectedBrakingAccountsForVelocity() {
        var foresight = new Foresight(config());
        Pose projected = foresight.getBrakeDisplacement(new Twist(10, 0, 0), 0);
        assertEquals(0.03 * 10 + 0.005 * 100, projected.x(), 1e-9);
        assertEquals(0, projected.y(), 1e-9);
    }

    @Test
    void timeoutInvalidDataAndClockRegressionStop() {
        var command = command();
        scheduler.schedule(command);
        scheduler.run();
        time = 5;
        scheduler.run();
        assertEquals(ForesightCommand.Result.TIMED_OUT, command.getResult());
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);

        time = 10;
        scheduler.schedule(command);
        scheduler.run();
        time = 9;
        scheduler.run();
        assertEquals(ForesightCommand.Result.INVALID_DATA, command.getResult());
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);

        localizer.velocity = new ChassisVelocities(Double.NaN, 0, 0);
        scheduler.schedule(command);
        scheduler.run();
        assertEquals(ForesightCommand.Result.INVALID_DATA, command.getResult());
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);
    }

    @Test
    void exceptionStopsAndReleasesPathModifiers() {
        int[] active = {0};
        Modifier modifier = new Modifier() {
            @Override public void apply() { active[0]++; }
            @Override public void revert() { active[0]--; }
        };
        var path = Paths.line(new Pose(0, 0, 0), new Pose(40, 0, 0)).constant(0).with(modifier);
        var failingDrive = new PedroMecanumDrive(powers -> {
            outputs.add(powers);
            if (powers[0] != 0) throw new IllegalStateException("motor output failed");
        });
        var command = new ForesightCommand(path, localizer, mechanism, failingDrive, config(),
            new ForesightCommand.FinishCriteria(0.05, 0.05, 0.05, 0.05, 5), () -> time);
        scheduler.schedule(command);
        assertThrows(IllegalStateException.class, scheduler::run);
        assertEquals(ForesightCommand.Result.ERROR, command.getResult());
        assertEquals(0, active[0]);
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);
    }

    @Test
    void followsMultipleSegmentsAndReleasesModifiersOnCancel() {
        int[] active = {0};
        Modifier modifier = new Modifier() {
            @Override public void apply() { active[0]++; }
            @Override public void revert() { active[0]--; }
        };
        var first = Paths.line(new Pose(0, 0, 0), new Pose(20, 0, 0)).constant(0);
        var second = Paths.line(new Pose(20, 0, 0), new Pose(40, 0, 0)).constant(0);
        var path = Paths.path(first, second).with(modifier);
        var command = new ForesightCommand(path, localizer, mechanism, drive, config(),
            new ForesightCommand.FinishCriteria(0.05, 0.05, 0.05, 0.05, 5), () -> time);
        scheduler.schedule(command);
        scheduler.run();
        assertEquals(1, active[0]);
        localizer.pose = new Pose2d(20 * 0.0254, 0, Rotation2d.ZERO);
        time = 0.1;
        scheduler.run();
        assertEquals(ForesightCommand.Result.RUNNING, command.getResult());
        assertTrue(outputs.getLast()[0] > 0);
        scheduler.cancel(command);
        assertEquals(0, active[0]);
        assertArrayEquals(new double[4], outputs.getLast(), 1e-9);
    }
}

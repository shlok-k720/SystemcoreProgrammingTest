package first.util.path;

import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import first.robot.localization.Localizer;

/**
 * Follows a time-parameterized, field-relative WPILib holonomic trajectory.
 *
 * <p>The output receives robot-relative velocities in meters/second and radians/second. The caller
 * supplies a drivetrain-specific velocity consumer and must tune the three controllers for the
 * scheduler period; do not share controller instances with another active command. This command
 * does not reset localization or update it.
 *
 * <p>Once the trajectory time expires, feedforward is removed and the final pose is held until it
 * is within tolerance or the settle timeout expires. A nonzero end velocity is therefore not
 * preserved for chaining. Completion, interruption and faults all stop the output.
 */
public final class HolonomicPathFollower implements Command {
    public enum Result { NOT_STARTED, RUNNING, SUCCEEDED, TIMED_OUT, LOCALIZATION_FAULT, INVALID_DATA, CANCELED }

    /** Endpoint tolerances and the maximum extra time allowed to settle, in meters, radians and seconds. */
    public record FinishCriteria(double translationMeters, double headingRadians, double settleSeconds) {
        public FinishCriteria {
            if (!Double.isFinite(translationMeters) || translationMeters < 0
                || !Double.isFinite(headingRadians) || headingRadians < 0
                || !Double.isFinite(settleSeconds) || settleSeconds < 0) {
                throw new IllegalArgumentException("Finish criteria must be finite and nonnegative");
            }
        }
    }

    private final Trajectory<? extends HolonomicSample> trajectory;
    private final Localizer localizer;
    private final Consumer<ChassisVelocities> output;
    private final PIDController xController;
    private final PIDController yController;
    private final PIDController headingController;
    private final FinishCriteria finish;
    private final Set<Mechanism> requirements;
    private final DoubleSupplier clock;
    private Result result = Result.NOT_STARTED;

    public HolonomicPathFollower(
        Trajectory<? extends HolonomicSample> trajectory, Localizer localizer, Mechanism drivetrain,
        Consumer<ChassisVelocities> output, PIDController xController, PIDController yController,
        PIDController headingController, FinishCriteria finish
    ) {
        this(trajectory, localizer, drivetrain, output, xController, yController, headingController,
            finish, Timer::getMonotonicTimestamp);
    }

    HolonomicPathFollower(
        Trajectory<? extends HolonomicSample> trajectory, Localizer localizer, Mechanism drivetrain,
        Consumer<ChassisVelocities> output, PIDController xController, PIDController yController,
        PIDController headingController, FinishCriteria finish, DoubleSupplier clock
    ) {
        this.trajectory = Objects.requireNonNull(trajectory, "trajectory");
        this.localizer = Objects.requireNonNull(localizer, "localizer");
        this.requirements = Set.of(Objects.requireNonNull(drivetrain, "drivetrain"));
        this.output = Objects.requireNonNull(output, "output");
        this.xController = Objects.requireNonNull(xController, "xController");
        this.yController = Objects.requireNonNull(yController, "yController");
        this.headingController = Objects.requireNonNull(headingController, "headingController");
        this.finish = Objects.requireNonNull(finish, "finish");
        this.clock = Objects.requireNonNull(clock, "clock");
        if (xController == yController || xController == headingController || yController == headingController) {
            throw new IllegalArgumentException("Each axis must have its own PID controller");
        }
        for (HolonomicSample sample : trajectory.getSamples()) {
            if (!Double.isFinite(sample.time) || !finite(sample.pose) || !finite(sample.velocity)
                || !finite(sample.acceleration)) {
                throw new IllegalArgumentException("Trajectory must contain finite times, poses, velocities and accelerations");
            }
        }
        headingController.enableContinuousInput(-Math.PI, Math.PI);
    }

    public Result getResult() {
        return result;
    }

    @Override
    public String name() {
        return "Follow Holonomic Path";
    }

    @Override
    public Set<Mechanism> requirements() {
        return requirements;
    }

    @Override
    public void run(Coroutine coroutine) {
        result = Result.RUNNING;
        xController.reset();
        yController.reset();
        headingController.reset();
        double start = clock.getAsDouble();
        double previous = start;
        if (!Double.isFinite(start)) {
            fail(Result.INVALID_DATA, "invalid clock");
            return;
        }
        while (result == Result.RUNNING) {
            if (!localizer.isHealthy()) {
                fail(Result.LOCALIZATION_FAULT, "localizer unhealthy: " + localizer.getStatus());
                return;
            }
            Pose2d pose = localizer.getPose();
            double now = clock.getAsDouble();
            if (!finite(pose) || !Double.isFinite(now) || now < previous) {
                fail(Result.INVALID_DATA, "invalid pose or non-monotonic clock");
                return;
            }
            previous = now;
            double elapsed = now - start;
            boolean settling = elapsed >= trajectory.duration();
            HolonomicSample target = settling ? trajectory.end() : trajectory.sampleAt(elapsed);
            if (!finite(target.pose) || !finite(target.velocity)) {
                fail(Result.INVALID_DATA, "invalid trajectory sample");
                return;
            }
            if (settling && atGoal(pose, target.pose)) {
                result = Result.SUCCEEDED;
                return;
            }
            if (settling && elapsed - trajectory.duration() >= finish.settleSeconds()) {
                fail(Result.TIMED_OUT, "final pose not reached before settle timeout");
                return;
            }
            ChassisVelocities feedforward = settling ? new ChassisVelocities() : target.velocity;
            ChassisVelocities fieldVelocity = new ChassisVelocities(
                feedforward.vx + xController.calculate(pose.getX(), target.pose.getX()),
                feedforward.vy + yController.calculate(pose.getY(), target.pose.getY()),
                feedforward.omega + headingController.calculate(
                    pose.getRotation().getRadians(), target.pose.getRotation().getRadians()));
            ChassisVelocities robotVelocity = fieldVelocity.toRobotRelative(pose.getRotation());
            if (!finite(robotVelocity)) {
                fail(Result.INVALID_DATA, "invalid controller output");
                return;
            }
            output.accept(robotVelocity);
            coroutine.yield();
        }
    }

    @Override
    public void onExit() {
        if (result == Result.RUNNING) {
            result = Result.CANCELED;
        }
        output.accept(new ChassisVelocities());
    }

    private boolean atGoal(Pose2d pose, Pose2d target) {
        return pose.getTranslation().getDistance(target.getTranslation()) <= finish.translationMeters()
            && Math.abs(MathUtil.angleModulus(
                target.getRotation().getRadians() - pose.getRotation().getRadians())) <= finish.headingRadians();
    }

    private void fail(Result failure, String message) {
        result = failure;
        DriverStationErrors.reportWarning("Path follower: " + message, false);
    }

    private static boolean finite(Pose2d pose) {
        return pose != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
            && Double.isFinite(pose.getRotation().getRadians());
    }

    private static boolean finite(ChassisVelocities velocity) {
        return velocity != null && Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy)
            && Double.isFinite(velocity.omega);
    }

    private static boolean finite(ChassisAccelerations acceleration) {
        return acceleration != null && Double.isFinite(acceleration.ax) && Double.isFinite(acceleration.ay)
            && Double.isFinite(acceleration.alpha);
    }
}

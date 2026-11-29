package first.util.path;

import java.util.Objects;
import java.util.Set;
import java.util.function.DoubleSupplier;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathTracker;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import first.robot.localization.Localizer;

/**
 * Runs the unmodified Pedro Pathing 3.0.2 Foresight algorithm as a Commands v3 command.
 * Pedro paths and Foresight tuning use inches, seconds and radians; localization uses WPILib SI
 * units. Foresight commands open-loop motor power, not the A301 velocity controller.
 */
public final class ForesightCommand implements Command {
    public enum Result { NOT_STARTED, RUNNING, SUCCEEDED, TIMED_OUT, LOCALIZATION_FAULT, INVALID_DATA, CANCELED, ERROR }

    /** Endpoint tolerances in meters, radians, meters/s and radians/s; timeout in seconds. */
    public record FinishCriteria(double position, double heading, double speed, double angularSpeed, double timeout) {
        public FinishCriteria {
            double[] values = {position, heading, speed, angularSpeed, timeout};
            for (double value : values) {
                if (!Double.isFinite(value) || value < 0) throw new IllegalArgumentException("Invalid finish criteria");
            }
            if (timeout == 0) throw new IllegalArgumentException("Timeout must be positive");
        }
    }

    private static final double INCHES_PER_METER = 1.0 / 0.0254;
    private final Path path;
    private final Localizer localizer;
    private final PedroMecanumDrive drive;
    private final Foresight foresight;
    private final Set<Mechanism> requirements;
    private final FinishCriteria finish;
    private final DoubleSupplier clock;
    private PathTracker tracker;
    private Result result = Result.NOT_STARTED;

    public ForesightCommand(Path path, Localizer localizer, Mechanism mechanism, PedroMecanumDrive drive,
                            ForesightConfig config, FinishCriteria finish) {
        this(path, localizer, mechanism, drive, config, finish, Timer::getMonotonicTimestamp);
    }

    ForesightCommand(Path path, Localizer localizer, Mechanism mechanism, PedroMecanumDrive drive,
                     ForesightConfig config, FinishCriteria finish, DoubleSupplier clock) {
        this.path = Objects.requireNonNull(path, "path");
        this.localizer = Objects.requireNonNull(localizer, "localizer");
        this.drive = Objects.requireNonNull(drive, "drive");
        this.requirements = Set.of(Objects.requireNonNull(mechanism, "mechanism"));
        this.foresight = new Foresight(Objects.requireNonNull(config, "config"));
        this.finish = Objects.requireNonNull(finish, "finish");
        this.clock = Objects.requireNonNull(clock, "clock");
    }

    public Result getResult() { return result; }
    @Override public String name() { return "Foresight Path"; }
    @Override public Set<Mechanism> requirements() { return requirements; }

    @Override
    public void run(Coroutine coroutine) {
        result = Result.RUNNING;
        try {
            follow(coroutine);
        } catch (RuntimeException exception) {
            result = Result.ERROR;
            try {
                onExit();
            } catch (RuntimeException cleanupFailure) {
                exception.addSuppressed(cleanupFailure);
            }
            throw exception;
        }
    }

    private void follow(Coroutine coroutine) {
        tracker = new PathTracker(path);
        foresight.reset();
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
            ChassisVelocities velocity = localizer.getRobotRelativeVelocity();
            double now = clock.getAsDouble();
            if (!finite(pose, velocity) || !Double.isFinite(now) || now < previous) {
                fail(Result.INVALID_DATA, "invalid pose, velocity, or clock");
                return;
            }
            if (now - start >= finish.timeout()) {
                fail(Result.TIMED_OUT, "path timed out");
                return;
            }
            Pose pedroPose = new Pose(pose.getX() * INCHES_PER_METER, pose.getY() * INCHES_PER_METER,
                pose.getRotation().getRadians());
            double vx = velocity.vx * INCHES_PER_METER;
            double vy = velocity.vy * INCHES_PER_METER;
            if (!Double.isFinite(pedroPose.x()) || !Double.isFinite(pedroPose.y())
                || !Double.isFinite(vx) || !Double.isFinite(vy)) {
                fail(Result.INVALID_DATA, "localization exceeds Pedro's numeric range");
                return;
            }
            MotionState state = MotionState.ofTwist(pedroPose, new Twist(vx, vy, velocity.omega));
            double dt = now - previous;
            previous = now;
            DrivePowers powers;
            if (tracker.done()) {
                Pose end = tracker.endPose();
                if (Math.hypot(pose.getX() - end.x() / INCHES_PER_METER,
                    pose.getY() - end.y() / INCHES_PER_METER) <= finish.position()
                    && Math.abs(MathUtil.angleModulus(end.heading() - pose.getRotation().getRadians())) <= finish.heading()
                    && Math.hypot(velocity.vx, velocity.vy) <= finish.speed()
                    && Math.abs(velocity.omega) <= finish.angularSpeed()) {
                    result = Result.SUCCEEDED;
                    return;
                }
                powers = foresight.calculateHold(drive, end, state, false, dt);
            } else {
                powers = foresight.calculatePath(drive, tracker, state, dt);
            }
            if (powers == null || !Double.isFinite(powers.forward()) || !Double.isFinite(powers.strafe())
                || !Double.isFinite(powers.turn())) {
                fail(Result.INVALID_DATA, "Foresight produced invalid power");
                return;
            }
            drive.drive(powers, false);
            coroutine.yield();
        }
    }

    @Override
    public void onExit() {
        if (result == Result.RUNNING) result = Result.CANCELED;
        try {
            drive.stop();
        } finally {
            if (tracker != null) {
                tracker.release();
                tracker = null;
            }
        }
    }

    private void fail(Result failure, String message) {
        result = failure;
        DriverStationErrors.reportWarning("Foresight: " + message, false);
    }

    private static boolean finite(Pose2d pose, ChassisVelocities velocity) {
        return pose != null && velocity != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
            && Double.isFinite(pose.getRotation().getRadians()) && Double.isFinite(velocity.vx)
            && Double.isFinite(velocity.vy) && Double.isFinite(velocity.omega);
    }
}

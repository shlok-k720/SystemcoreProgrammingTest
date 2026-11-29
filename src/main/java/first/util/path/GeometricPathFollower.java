package first.util.path;

import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import first.robot.localization.Localizer;

/**
 * Pedro-inspired geometric follower: bounded closest-point projection, tangential motion,
 * cross-track correction, curvature feedforward, and independently controlled heading.
 * It is not a port of Pedro Pathing or its Foresight algorithm.
 */
public final class GeometricPathFollower implements Command {
    public enum Result { NOT_STARTED, RUNNING, SUCCEEDED, TIMED_OUT, LOCALIZATION_FAULT, INVALID_DATA, CANCELED }

    /**
     * All units are meters, radians and seconds. correctionP produces m/s per meter of error;
     * crossVelocityD is dimensionless, headingP produces rad/s per radian, headingD is
     * dimensionless, and curvatureGain is seconds. Projection windows are arc lengths.
     */
    public record Config(double maxSpeed, double maxDeceleration, double maxAngularSpeed,
                         double correctionP, double crossVelocityD, double headingP, double headingD,
                         double curvatureGain, double projectionBack, double projectionForward,
                         double positionTolerance, double headingTolerance,
                         double velocityTolerance, double angularVelocityTolerance, double timeout) {
        public Config {
            double[] values = {maxSpeed, maxDeceleration, maxAngularSpeed, correctionP, crossVelocityD,
                headingP, headingD, curvatureGain, projectionBack, projectionForward, positionTolerance,
                headingTolerance, velocityTolerance, angularVelocityTolerance, timeout};
            for (double value : values) {
                if (!Double.isFinite(value) || value < 0) throw new IllegalArgumentException("Invalid follower config");
            }
            if (maxSpeed == 0 || maxDeceleration == 0 || maxAngularSpeed == 0
                || projectionForward == 0 || timeout == 0) {
                throw new IllegalArgumentException("Speed, deceleration, forward window and timeout must be positive");
            }
        }
    }

    private final BezierPath path;
    private final Localizer localizer;
    private final Consumer<ChassisVelocities> output;
    private final Set<Mechanism> requirements;
    private final Config config;
    private final DoubleSupplier clock;
    private Result result = Result.NOT_STARTED;
    private double progress;

    public GeometricPathFollower(BezierPath path, Localizer localizer, Mechanism drivetrain,
                                 Consumer<ChassisVelocities> output, Config config) {
        this(path, localizer, drivetrain, output, config, Timer::getMonotonicTimestamp);
    }

    GeometricPathFollower(BezierPath path, Localizer localizer, Mechanism drivetrain,
                          Consumer<ChassisVelocities> output, Config config, DoubleSupplier clock) {
        this.path = Objects.requireNonNull(path, "path");
        this.localizer = Objects.requireNonNull(localizer, "localizer");
        this.output = Objects.requireNonNull(output, "output");
        this.requirements = Set.of(Objects.requireNonNull(drivetrain, "drivetrain"));
        this.config = Objects.requireNonNull(config, "config");
        this.clock = Objects.requireNonNull(clock, "clock");
    }

    public Result getResult() { return result; }
    public double getProgressMeters() { return progress; }
    @Override public String name() { return "Follow Geometric Path"; }
    @Override public Set<Mechanism> requirements() { return requirements; }

    @Override
    public void run(Coroutine coroutine) {
        result = Result.RUNNING;
        progress = 0;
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
            if (!finite(pose) || !finite(velocity) || !Double.isFinite(now) || now < previous) {
                fail(Result.INVALID_DATA, "invalid pose, velocity, or clock");
                return;
            }
            previous = now;
            if (now - start >= config.timeout()) {
                fail(Result.TIMED_OUT, "path timed out");
                return;
            }
            BezierPath.Point closest;
            try {
                closest = path.project(pose.getTranslation(),
                    Math.max(0, progress - config.projectionBack()),
                    Math.min(path.length(), progress + config.projectionForward()));
            } catch (IllegalStateException ex) {
                fail(Result.INVALID_DATA, ex.getMessage());
                return;
            }
            progress = closest.distance();
            BezierPath.Point end = path.atDistance(path.length());
            double headingError = MathUtil.angleModulus(end.heading().getRadians() - pose.getRotation().getRadians());
            if (path.length() - progress <= config.positionTolerance()
                && pose.getTranslation().getDistance(end.position()) <= config.positionTolerance()
                && Math.abs(headingError) <= config.headingTolerance()
                && Math.hypot(velocity.vx, velocity.vy) <= config.velocityTolerance()
                && Math.abs(velocity.omega) <= config.angularVelocityTolerance()) {
                result = Result.SUCCEEDED;
                return;
            }
            ChassisVelocities fieldVelocity = velocity.toFieldRelative(pose.getRotation());
            if (!finite(fieldVelocity)) {
                fail(Result.INVALID_DATA, "invalid field-relative velocity");
                return;
            }
            Translation2d tangent = closest.tangent();
            double tangentialVelocity = fieldVelocity.vx * tangent.getX() + fieldVelocity.vy * tangent.getY();
            Translation2d normalVelocity = new Translation2d(fieldVelocity.vx, fieldVelocity.vy)
                .minus(tangent.times(tangentialVelocity));
            double remaining = path.length() - progress;
            double speed = Math.min(config.maxSpeed(), Math.sqrt(2 * config.maxDeceleration() * remaining));
            Translation2d correction = closest.position().minus(pose.getTranslation()).times(config.correctionP())
                .minus(normalVelocity.times(config.crossVelocityD()));
            Translation2d normal = new Translation2d(-tangent.getY(), tangent.getX());
            Translation2d desired = tangent.times(speed).plus(correction).plus(normal.times(
                config.curvatureGain() * tangentialVelocity * tangentialVelocity * closest.curvature()));
            double desiredNorm = desired.getNorm();
            if (!Double.isFinite(desired.getX()) || !Double.isFinite(desired.getY())
                || !Double.isFinite(desiredNorm)) {
                fail(Result.INVALID_DATA, "invalid controller output");
                return;
            }
            if (desiredNorm > config.maxSpeed()) {
                desired = desired.times(config.maxSpeed() / desiredNorm);
            }
            double turn = MathUtil.angleModulus(closest.heading().getRadians() - pose.getRotation().getRadians())
                * config.headingP() - velocity.omega * config.headingD();
            if (!Double.isFinite(turn)) {
                fail(Result.INVALID_DATA, "invalid heading output");
                return;
            }
            ChassisVelocities command = new ChassisVelocities(desired.getX(), desired.getY(),
                Math.clamp(turn, -config.maxAngularSpeed(), config.maxAngularSpeed()))
                .toRobotRelative(pose.getRotation());
            if (!finite(command)) {
                fail(Result.INVALID_DATA, "invalid controller output");
                return;
            }
            output.accept(command);
            coroutine.yield();
        }
    }

    @Override
    public void onExit() {
        if (result == Result.RUNNING) result = Result.CANCELED;
        output.accept(new ChassisVelocities());
    }

    private void fail(Result failure, String message) {
        result = failure;
        DriverStationErrors.reportWarning("Geometric path follower: " + message, false);
    }

    private static boolean finite(Pose2d pose) {
        return pose != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
            && Double.isFinite(pose.getRotation().getRadians());
    }

    private static boolean finite(ChassisVelocities value) {
        return value != null && Double.isFinite(value.vx) && Double.isFinite(value.vy)
            && Double.isFinite(value.omega);
    }
}

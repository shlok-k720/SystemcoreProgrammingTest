package first.robot.localization;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.rotation.Encoder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.TwoDeadWheelOdometry;
import org.wpilib.system.Timer;

import first.robot.constants.configurations.TwoDeadWheelConfig;

/**
 * Two dead wheels wired directly to Systemcore DIO, plus the onboard IMU for heading, run through
 * WPILib's {@link TwoDeadWheelOdometry}. The last-resort option if no odometry coprocessor is used.
 */
public class TwoDeadWheelLocalizer implements Localizer {
    private final DoubleSupplier xWheelMeters;
    private final DoubleSupplier yWheelMeters;
    private final Supplier<Rotation2d> gyro;
    private final DoubleSupplier clockSeconds;
    private final TwoDeadWheelOdometry odometry;
    private final VelocityEstimator velocity = new VelocityEstimator();

    public static TwoDeadWheelLocalizer create(TwoDeadWheelConfig config,
        OnboardIMU.MountOrientation imuMountOrientation) {
        Encoder x = new Encoder(config.xChannelA(), config.xChannelB(), config.xReversed());
        Encoder y = new Encoder(config.yChannelA(), config.yChannelB(), config.yReversed());
        setResolution(x, config.xPodResolution());
        setResolution(y, config.yPodResolution());
        OnboardIMU imu = new OnboardIMU(imuMountOrientation);
        return new TwoDeadWheelLocalizer(config.xWheelYPositionMeters(), config.yWheelXPositionMeters(),
            x::getDistance, y::getDistance, imu::getRotation2d, Timer::getTimestamp);
    }

    /**
     * @param xWheelYPositionMeters Y position of the forward-facing wheel (positive = left)
     * @param yWheelXPositionMeters X position of the left-facing wheel (positive = forward)
     * @param xWheelMeters distance traveled by the forward-facing wheel
     * @param yWheelMeters distance traveled by the left-facing wheel
     * @param gyro robot heading, CCW positive (need not start at zero)
     * @param clockSeconds monotonic time, for velocity estimation
     */
    public TwoDeadWheelLocalizer(
        double xWheelYPositionMeters,
        double yWheelXPositionMeters,
        DoubleSupplier xWheelMeters,
        DoubleSupplier yWheelMeters,
        Supplier<Rotation2d> gyro,
        DoubleSupplier clockSeconds
    ) {
        this.xWheelMeters = Objects.requireNonNull(xWheelMeters, "xWheelMeters");
        this.yWheelMeters = Objects.requireNonNull(yWheelMeters, "yWheelMeters");
        this.gyro = Objects.requireNonNull(gyro, "gyro");
        this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
        odometry = new TwoDeadWheelOdometry(xWheelYPositionMeters, yWheelXPositionMeters,
            xWheelMeters.getAsDouble(), yWheelMeters.getAsDouble(), gyro.get(), Pose2d.ZERO);
    }

    /**
     * WPILib scales distance per decoded pulse (raw counts x decoding scale factor, e.g. 1/4 for the
     * default 4x decoding), while pod resolutions are in raw quadrature counts.
     */
    private static void setResolution(Encoder encoder, OdometryPodResolution resolution) {
        encoder.setDistancePerPulse(
            1.0 / (resolution.getEncoderTicksPerMeter() * encoder.getDecodingScaleFactor()));
    }

    @Override
    public void update() {
        Pose2d pose = odometry.update(xWheelMeters.getAsDouble(), yWheelMeters.getAsDouble(), gyro.get());
        velocity.update(pose, clockSeconds.getAsDouble());
    }

    @Override
    public Pose2d getPose() {
        return odometry.getPose();
    }

    @Override
    public ChassisVelocities getRobotRelativeVelocity() {
        return velocity.get();
    }

    @Override
    public void setPose(Pose2d pose) {
        odometry.resetPosition(xWheelMeters.getAsDouble(), yWheelMeters.getAsDouble(), gyro.get(), pose);
        velocity.reset();
    }

    @Override
    public boolean isHealthy() {
        return true; // DIO encoders and the onboard IMU have no fault reporting
    }

    @Override
    public String getStatus() {
        return "OK";
    }
}

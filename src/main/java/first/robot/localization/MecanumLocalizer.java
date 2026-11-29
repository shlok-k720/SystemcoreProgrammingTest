package first.robot.localization;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveOdometry;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import org.wpilib.system.Timer;

import first.robot.constants.configurations.MecanumOdometryConfig;
import first.robot.mechanisms.Drivetrain;

/**
 * Mecanum drive-motor encoders plus the onboard IMU, run through WPILib's
 * {@link MecanumDriveOdometry}. Least accurate option: mecanum rollers slip, especially strafing.
 */
public class MecanumLocalizer implements Localizer {
    private final Supplier<MecanumDriveWheelPositions> wheelPositions;
    private final Supplier<Rotation2d> gyro;
    private final DoubleSupplier clockSeconds;
    private final MecanumDriveOdometry odometry;
    private final VelocityEstimator velocity = new VelocityEstimator();

    public static MecanumLocalizer create(MecanumOdometryConfig config, Drivetrain drivetrain,
        OnboardIMU.MountOrientation imuMountOrientation) {
        OnboardIMU imu = new OnboardIMU(imuMountOrientation);
        return new MecanumLocalizer(config.kinematics(), drivetrain::getWheelPositions, imu::getRotation2d,
            Timer::getTimestamp);
    }

    /**
     * @param wheelPositions distance traveled by each wheel, in meters
     * @param gyro robot heading, CCW positive (need not start at zero)
     * @param clockSeconds monotonic time, for velocity estimation
     */
    public MecanumLocalizer(
        MecanumDriveKinematics kinematics,
        Supplier<MecanumDriveWheelPositions> wheelPositions,
        Supplier<Rotation2d> gyro,
        DoubleSupplier clockSeconds
    ) {
        this.wheelPositions = Objects.requireNonNull(wheelPositions, "wheelPositions");
        this.gyro = Objects.requireNonNull(gyro, "gyro");
        this.clockSeconds = Objects.requireNonNull(clockSeconds, "clockSeconds");
        odometry = new MecanumDriveOdometry(kinematics, gyro.get(), wheelPositions.get());
    }

    @Override
    public void update() {
        Pose2d pose = odometry.update(gyro.get(), wheelPositions.get());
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
        odometry.resetPosition(gyro.get(), wheelPositions.get(), pose);
        velocity.reset();
    }

    @Override
    public boolean isHealthy() {
        return true;
    }

    @Override
    public String getStatus() {
        return "OK";
    }
}

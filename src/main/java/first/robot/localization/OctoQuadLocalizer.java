package first.robot.localization;

import java.util.Objects;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.constants.configurations.OctoQuadConfig;
import first.util.octoquad.OctoQuad;

/**
 * OctoQuad running its on-board absolute localizer (two dead wheels + its IMU). The robot must be
 * still at construction while the IMU calibrates; status reads CALIBRATING_IMU until it's RUNNING.
 */
public class OctoQuadLocalizer implements Localizer, AutoCloseable {
    private final OctoQuad octoQuad;
    private Pose2d pose = Pose2d.ZERO;
    private ChassisVelocities robotVelocity = new ChassisVelocities();
    private OctoQuad.LocalizerData lastData;

    public OctoQuadLocalizer(OctoQuadConfig config) {
        this(new OctoQuad(config.port()), config);
    }

    public OctoQuadLocalizer(OctoQuad octoQuad, OctoQuadConfig config) {
        this.octoQuad = Objects.requireNonNull(octoQuad, "octoQuad");
        octoQuad.setEncoderReversed(config.xPodChannel(), config.xPodReversed());
        octoQuad.setEncoderReversed(config.yPodChannel(), config.yPodReversed());
        octoQuad.setLocalizerPorts(config.xPodChannel(), config.yPodChannel());
        octoQuad.setLocalizerTicksPerMm(config.xPodResolution().getEncoderTicksPerMillimeter(),
            config.yPodResolution().getEncoderTicksPerMillimeter());
        octoQuad.setLocalizerTcpOffsetMm(
            config.trackingCenterOffsetXMeters() * 1000.0, config.trackingCenterOffsetYMeters() * 1000.0);
        octoQuad.setLocalizerImuHeadingScalar(config.headingScalar());
        octoQuad.setLocalizerVelocityIntervalMs(config.velocityIntervalMs());
        octoQuad.resetLocalizerAndCalibrateImu();
    }

    @Override
    public void update() {
        lastData = octoQuad.readLocalizerData();
        if (!lastData.isValid()) {
            return; // keep the last good estimate
        }
        pose = new Pose2d(lastData.xMm() / 1000.0, lastData.yMm() / 1000.0, new Rotation2d(lastData.headingRad()));
        // OctoQuad reports velocity in the field frame.
        robotVelocity = new ChassisVelocities(
            lastData.vxMmPerSec() / 1000.0,
            lastData.vyMmPerSec() / 1000.0,
            lastData.headingVelocityRadPerSec()
        ).toRobotRelative(pose.getRotation());
    }

    @Override
    public Pose2d getPose() {
        return pose;
    }

    @Override
    public ChassisVelocities getRobotRelativeVelocity() {
        return robotVelocity;
    }

    @Override
    public void setPose(Pose2d pose) {
        octoQuad.setLocalizerPose(pose.getX() * 1000.0, pose.getY() * 1000.0, pose.getRotation().getRadians());
        this.pose = pose;
    }

    @Override
    public void setHeading(Rotation2d heading) {
        octoQuad.setLocalizerHeading(heading.getRadians());
        pose = new Pose2d(pose.getTranslation(), heading);
    }

    @Override
    public boolean isHealthy() {
        return lastData != null && lastData.isValid();
    }

    @Override
    public String getStatus() {
        if (lastData == null) {
            return "NOT_READ";
        }
        if (!lastData.transferOk()) {
            return "I2C_ERROR";
        }
        if (!lastData.crcOk()) {
            return "CRC_ERROR";
        }
        return lastData.status().name();
    }

    /** Zeroes the pose and recalibrates the IMU. The robot must be still. */
    public void resetAndCalibrate() {
        octoQuad.resetLocalizerAndCalibrateImu();
        pose = Pose2d.ZERO;
    }

    /** The underlying driver, e.g. for {@link OctoQuad#getLocalizerYawAxis()} diagnostics. */
    public OctoQuad getDevice() {
        return octoQuad;
    }

    @Override
    public void close() throws Exception {
        octoQuad.close();
    }
}

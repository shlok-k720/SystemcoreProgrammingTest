package first.robot.localization;

import java.util.Objects;

import org.wpilib.drivers.odometry.GoBildaPinpoint;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.TelemetryTable;

import first.robot.constants.configurations.PinpointConfig;

/**
 * goBILDA Pinpoint: the coprocessor fuses two dead wheels with its own IMU and reports a pose.
 * The robot must be still at construction while the IMU calibrates (~0.25 s).
 */
public class PinpointLocalizer implements Localizer, AutoCloseable {
    private final GoBildaPinpoint pinpoint;
    private Pose2d pose = Pose2d.ZERO;
    private ChassisVelocities robotVelocity = new ChassisVelocities();
    private GoBildaPinpoint.DeviceStatus status = GoBildaPinpoint.DeviceStatus.NOT_READY;

    public PinpointLocalizer(PinpointConfig config) {
        this(new GoBildaPinpoint(config.port()), config);
    }

    public PinpointLocalizer(GoBildaPinpoint pinpoint, PinpointConfig config) {
        this.pinpoint = Objects.requireNonNull(pinpoint, "pinpoint");
        pinpoint.setOffsets(config.xPodOffsetMeters(), config.yPodOffsetMeters());
        pinpoint.setEncoderDirections(config.xPodDirection(), config.yPodDirection());
        pinpoint.setEncoderResolution(config.resolution().getEncoderTicksPerMeter());
        pinpoint.resetPositionAndImu();
    }

    @Override
    public void update() {
        pinpoint.update();
        status = pinpoint.getDeviceStatus();
        if (status != GoBildaPinpoint.DeviceStatus.READY) {
            return; // keep the last good estimate
        }
        pose = pinpoint.getPose();
        // Pinpoint reports velocity in the field frame.
        robotVelocity = new ChassisVelocities(
            pinpoint.getXVelocityMetersPerSecond(),
            pinpoint.getYVelocityMetersPerSecond(),
            pinpoint.getHeadingVelocityRadiansPerSecond()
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
        pinpoint.setPose(pose);
        this.pose = pose;
    }

    @Override
    public boolean isHealthy() {
        return status == GoBildaPinpoint.DeviceStatus.READY;
    }

    @Override
    public String getStatus() {
        return status.name();
    }

    /** Recalibrates the IMU without moving the pose. The robot must be still. */
    public void recalibrateImu() {
        pinpoint.recalibrateImu();
    }

    @Override
    public void log(TelemetryTable table) {
        Localizer.super.log(table);
        table.log("loopHz", pinpoint.getFrequencyHz());
        table.log("failures", pinpoint.getFailureCount());
    }

    @Override
    public void close() {
        pinpoint.close();
    }
}

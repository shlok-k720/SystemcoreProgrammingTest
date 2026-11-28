package first.robot.constants.configurations;

import java.util.Objects;

import org.wpilib.hardware.bus.I2C;

import first.robot.localization.OdometryPodResolution;
import first.util.config.Configurator;

/**
 * DigitalChickenLabs OctoQuad (firmware v3) running its on-board absolute localizer. Per the
 * OctoQuad docs, the most accurate pod resolution is measured by pushing the robot a known distance
 * ({@link OdometryPodResolution#ofTicksPerMeter}). The tracking-center offset moves the reported
 * point (e.g. to the robot center).
 */
public record OctoQuadConfig(
    I2C.Port port,
    int xPodChannel,
    int yPodChannel,
    boolean xPodReversed,
    boolean yPodReversed,
    OdometryPodResolution xPodResolution,
    OdometryPodResolution yPodResolution,
    double trackingCenterOffsetXMeters,
    double trackingCenterOffsetYMeters,
    double headingScalar,
    int velocityIntervalMs
) {
    public static OctoQuadConfig configure(Configurator<Settings> configurator) {
        Settings s = Objects.requireNonNull(configurator, "configurator").configureAndReturn(new Settings());
        return new OctoQuadConfig(
            Objects.requireNonNull(s.port, "port was not explicitly configured"),
            Objects.requireNonNull(s.xPodChannel, "xPodChannel was not explicitly configured"),
            Objects.requireNonNull(s.yPodChannel, "yPodChannel was not explicitly configured"),
            Objects.requireNonNull(s.xPodReversed, "xPodReversed was not explicitly configured"),
            Objects.requireNonNull(s.yPodReversed, "yPodReversed was not explicitly configured"),
            Objects.requireNonNull(s.xPodResolution, "xPodResolution was not explicitly configured"),
            Objects.requireNonNull(s.yPodResolution, "yPodResolution was not explicitly configured"),
            Objects.requireNonNull(s.trackingCenterOffsetXMeters,
                "trackingCenterOffsetXMeters was not explicitly configured"),
            Objects.requireNonNull(s.trackingCenterOffsetYMeters,
                "trackingCenterOffsetYMeters was not explicitly configured"),
            Objects.requireNonNull(s.headingScalar, "headingScalar was not explicitly configured"),
            Objects.requireNonNull(s.velocityIntervalMs, "velocityIntervalMs was not explicitly configured")
        );
    }

    public static final class Settings {
        public I2C.Port port;
        /** OctoQuad encoder channel (0-7) of the forward-facing pod. */
        public Integer xPodChannel;
        /** OctoQuad encoder channel (0-7) of the left-facing pod. */
        public Integer yPodChannel;
        public Boolean xPodReversed;
        public Boolean yPodReversed;
        public OdometryPodResolution xPodResolution;
        public OdometryPodResolution yPodResolution;
        public Double trackingCenterOffsetXMeters;
        public Double trackingCenterOffsetYMeters;
        /** Corrects IMU heading drift; 1.0 means no correction. */
        public Double headingScalar;
        /** Velocity measurement window, 1-255 ms. */
        public Integer velocityIntervalMs;

        private Settings() {}
    }
}

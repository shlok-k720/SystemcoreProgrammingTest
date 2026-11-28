package first.robot.constants.configurations;

import java.util.Objects;

import org.wpilib.drivers.odometry.GoBildaPinpoint;
import org.wpilib.hardware.bus.I2C;

import first.robot.localization.OdometryPodResolution;
import first.util.config.Configurator;

/**
 * goBILDA Pinpoint odometry computer. Offsets follow the Pinpoint convention: the X (forward) pod's
 * offset is how far LEFT of the tracking center it sits; the Y (strafe) pod's offset is how far
 * FORWARD of the tracking center it sits. Both in meters.
 */
public record PinpointConfig(
    I2C.Port port,
    double xPodOffsetMeters,
    double yPodOffsetMeters,
    GoBildaPinpoint.EncoderDirection xPodDirection,
    GoBildaPinpoint.EncoderDirection yPodDirection,
    OdometryPodResolution resolution
) {
    public static PinpointConfig configure(Configurator<Settings> configurator) {
        Settings s = Objects.requireNonNull(configurator, "configurator").configureAndReturn(new Settings());
        return new PinpointConfig(
            Objects.requireNonNull(s.port, "port was not explicitly configured"),
            Objects.requireNonNull(s.xPodOffsetMeters, "xPodOffsetMeters was not explicitly configured"),
            Objects.requireNonNull(s.yPodOffsetMeters, "yPodOffsetMeters was not explicitly configured"),
            Objects.requireNonNull(s.xPodDirection, "xPodDirection was not explicitly configured"),
            Objects.requireNonNull(s.yPodDirection, "yPodDirection was not explicitly configured"),
            Objects.requireNonNull(s.resolution, "resolution was not explicitly configured")
        );
    }

    public static final class Settings {
        public I2C.Port port;
        public Double xPodOffsetMeters;
        public Double yPodOffsetMeters;
        public GoBildaPinpoint.EncoderDirection xPodDirection;
        public GoBildaPinpoint.EncoderDirection yPodDirection;
        /** E.g. {@link OdometryPodResolution#GOBILDA_SWINGARM} or {@link OdometryPodResolution#fromWheel}. */
        public OdometryPodResolution resolution;

        private Settings() {}
    }
}

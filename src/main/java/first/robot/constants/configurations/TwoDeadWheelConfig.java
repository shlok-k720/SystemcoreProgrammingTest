package first.robot.constants.configurations;

import java.util.Objects;

import org.wpilib.hardware.imu.OnboardIMU;

import first.robot.localization.OdometryPodResolution;
import first.util.config.Configurator;

/**
 * Two dead wheels wired straight to Systemcore DIO, with the onboard IMU for heading. Positions are
 * WPILib-style: the forward-facing (X) wheel's Y position and the left-facing (Y) wheel's X
 * position, relative to the robot center, in meters.
 */
public record TwoDeadWheelConfig(
    int xChannelA,
    int xChannelB,
    boolean xReversed,
    int yChannelA,
    int yChannelB,
    boolean yReversed,
    double xWheelYPositionMeters,
    double yWheelXPositionMeters,
    OdometryPodResolution xPodResolution,
    OdometryPodResolution yPodResolution,
    OnboardIMU.MountOrientation imuMountOrientation
) {
    public static TwoDeadWheelConfig configure(Configurator<Settings> configurator) {
        Settings s = Objects.requireNonNull(configurator, "configurator").configureAndReturn(new Settings());
        return new TwoDeadWheelConfig(
            Objects.requireNonNull(s.xChannelA, "xChannelA was not explicitly configured"),
            Objects.requireNonNull(s.xChannelB, "xChannelB was not explicitly configured"),
            Objects.requireNonNull(s.xReversed, "xReversed was not explicitly configured"),
            Objects.requireNonNull(s.yChannelA, "yChannelA was not explicitly configured"),
            Objects.requireNonNull(s.yChannelB, "yChannelB was not explicitly configured"),
            Objects.requireNonNull(s.yReversed, "yReversed was not explicitly configured"),
            Objects.requireNonNull(s.xWheelYPositionMeters, "xWheelYPositionMeters was not explicitly configured"),
            Objects.requireNonNull(s.yWheelXPositionMeters, "yWheelXPositionMeters was not explicitly configured"),
            Objects.requireNonNull(s.xPodResolution, "xPodResolution was not explicitly configured"),
            Objects.requireNonNull(s.yPodResolution, "yPodResolution was not explicitly configured"),
            Objects.requireNonNull(s.imuMountOrientation, "imuMountOrientation was not explicitly configured")
        );
    }

    public static final class Settings {
        public Integer xChannelA;
        public Integer xChannelB;
        public Boolean xReversed;
        public Integer yChannelA;
        public Integer yChannelB;
        public Boolean yReversed;
        /** Y position of the forward-facing wheel; positive is left of center. */
        public Double xWheelYPositionMeters;
        /** X position of the left-facing wheel; positive is forward of center. */
        public Double yWheelXPositionMeters;
        /** In quadrature (4x) counts per meter, e.g. {@link OdometryPodResolution#fromWheel}. */
        public OdometryPodResolution xPodResolution;
        public OdometryPodResolution yPodResolution;
        public OnboardIMU.MountOrientation imuMountOrientation;

        private Settings() {}
    }
}

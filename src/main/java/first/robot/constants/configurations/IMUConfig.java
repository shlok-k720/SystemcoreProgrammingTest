package first.robot.constants.configurations;

import java.util.Objects;

import org.wpilib.hardware.imu.OnboardIMU;

import first.util.config.Configurator;

/** Selects the yaw source for field-centric driving. */
public record IMUConfig(Source source, OnboardIMU.MountOrientation mountOrientation) {
    public enum Source {
        /** The SystemCore's built-in IMU, mounted per {@link #mountOrientation()}. */
        ONBOARD,
        /** The localizer's heading; resetting yaw changes the field pose. */
        LOCALIZER
    }

    public static IMUConfig configure(Configurator<Settings> configurator) {
        Settings settings = Objects.requireNonNull(configurator, "configurator")
            .configureAndReturn(new Settings());
        return new IMUConfig(
            Objects.requireNonNull(settings.source, "source was not explicitly configured"),
            Objects.requireNonNull(settings.mountOrientation, "mountOrientation was not explicitly configured")
        );
    }

    public static final class Settings {
        public Source source;
        public OnboardIMU.MountOrientation mountOrientation;

        private Settings() {}
    }
}

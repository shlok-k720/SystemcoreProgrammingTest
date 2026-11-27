package first.robot.constants.configurations;

import java.util.Objects;

import first.util.config.Configurator;

public record DriverConfig(
    int driverControllerPort,
    boolean doFieldCentric,
    double translationalScaling,
    double rotationalScaling
) {
    public DriverConfig {
        if (driverControllerPort < 0) {
            throw new IllegalArgumentException("driverControllerPort must be nonnegative");
        }
        if (!(translationalScaling > 0.0 && translationalScaling <= 1.0)) {
            throw new IllegalArgumentException("translationalScaling must be in (0, 1]");
        }
        if (!(rotationalScaling > 0.0 && rotationalScaling <= 1.0)) {
            throw new IllegalArgumentException("rotationalScaling must be in (0, 1]");
        }
    }

    public static DriverConfig configure(Configurator<Settings> configurator) {
        Settings settings = Objects.requireNonNull(configurator, "configurator")
            .configureAndReturn(new Settings());
        return new DriverConfig(
            Objects.requireNonNull(settings.driverControllerPort,
                "driverControllerPort was not explicitly configured"),
            Objects.requireNonNull(settings.doFieldCentric,
                "doFieldCentric was not explicitly configured"),
            Objects.requireNonNull(settings.translationalScaling,
                "translationalScaling was not explicitly configured"),
            Objects.requireNonNull(settings.rotationalScaling,
                "rotationalScaling was not explicitly configured")
        );
    }

    public static final class Settings {
        public Integer driverControllerPort;
        public Boolean doFieldCentric;
        public Double translationalScaling;
        public Double rotationalScaling;
    }
}

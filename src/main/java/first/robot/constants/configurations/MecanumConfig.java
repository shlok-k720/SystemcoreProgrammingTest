package first.robot.constants.configurations;

import java.util.Objects;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.imu.OnboardIMU;

import first.util.a301.Direction;
import first.util.config.Configurator;

public record MecanumConfig(
    CANPort frontLeftMotorPort,
    CANPort frontRightMotorPort,
    CANPort backLeftMotorPort,
    CANPort backRightMotorPort,
    Direction frontLeftMotorDirection,
    Direction frontRightMotorDirection,
    Direction backLeftMotorDirection,
    Direction backRightMotorDirection,
    boolean doMaxPowerScaling,
    OnboardIMU.MountOrientation imuMountOrientation
) {
    public static MecanumConfig configure(Configurator<Settings> configurator) {
        Settings settings = Objects.requireNonNull(configurator, "configurator")
            .configureAndReturn(new Settings());
        return new MecanumConfig(
            Objects.requireNonNull(settings.frontLeft.canPort,
                "frontLeft.canPort was not explicitly configured"),
            Objects.requireNonNull(settings.frontRight.canPort,
                "frontRight.canPort was not explicitly configured"),
            Objects.requireNonNull(settings.backLeft.canPort,
                "backLeft.canPort was not explicitly configured"),
            Objects.requireNonNull(settings.backRight.canPort,
                "backRight.canPort was not explicitly configured"),
            Objects.requireNonNull(settings.frontLeft.direction,
                "frontLeft.direction was not explicitly configured"),
            Objects.requireNonNull(settings.frontRight.direction,
                "frontRight.direction was not explicitly configured"),
            Objects.requireNonNull(settings.backLeft.direction,
                "backLeft.direction was not explicitly configured"),
            Objects.requireNonNull(settings.backRight.direction,
                "backRight.direction was not explicitly configured"),
            Objects.requireNonNull(settings.doMaxPowerScaling,
                "doMaxPowerScaling was not explicitly configured"),
            Objects.requireNonNull(settings.imuMountOrientation,
                "imuMountOrientation was not explicitly configured")
        );
    }

    public static final class Settings {
        public final WheelSettings frontLeft = new WheelSettings();
        public final WheelSettings frontRight = new WheelSettings();
        public final WheelSettings backLeft = new WheelSettings();
        public final WheelSettings backRight = new WheelSettings();
        public Boolean doMaxPowerScaling;
        public OnboardIMU.MountOrientation imuMountOrientation;
    }

    public static final class WheelSettings {
        public CANPort canPort;
        public Direction direction;

        private WheelSettings() {}
    }
}

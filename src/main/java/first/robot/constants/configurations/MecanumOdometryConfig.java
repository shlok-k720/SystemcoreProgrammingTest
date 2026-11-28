package first.robot.constants.configurations;

import java.util.Objects;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.MecanumDriveKinematics;

import first.util.config.Configurator;

/**
 * Mecanum drive-encoder odometry (the fallback when no dead wheels are available). Wheel locations
 * are relative to the robot center, in meters (+x forward, +y left).
 */
public record MecanumOdometryConfig(
    Translation2d frontLeftLocation,
    Translation2d frontRightLocation,
    Translation2d backLeftLocation,
    Translation2d backRightLocation,
    double wheelDiameterMeters,
    double motorRotationsPerWheelRotation,
    OnboardIMU.MountOrientation imuMountOrientation
) {
    public static MecanumOdometryConfig configure(Configurator<Settings> configurator) {
        Settings s = Objects.requireNonNull(configurator, "configurator").configureAndReturn(new Settings());
        return new MecanumOdometryConfig(
            Objects.requireNonNull(s.frontLeftLocation, "frontLeftLocation was not explicitly configured"),
            Objects.requireNonNull(s.frontRightLocation, "frontRightLocation was not explicitly configured"),
            Objects.requireNonNull(s.backLeftLocation, "backLeftLocation was not explicitly configured"),
            Objects.requireNonNull(s.backRightLocation, "backRightLocation was not explicitly configured"),
            Objects.requireNonNull(s.wheelDiameterMeters, "wheelDiameterMeters was not explicitly configured"),
            Objects.requireNonNull(s.motorRotationsPerWheelRotation,
                "motorRotationsPerWheelRotation was not explicitly configured"),
            Objects.requireNonNull(s.imuMountOrientation, "imuMountOrientation was not explicitly configured")
        );
    }

    /** Wheel travel per motor (encoder) rotation. */
    public double metersPerMotorRotation() {
        return Math.PI * wheelDiameterMeters / motorRotationsPerWheelRotation;
    }

    public MecanumDriveKinematics kinematics() {
        return new MecanumDriveKinematics(
            frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);
    }

    public static final class Settings {
        public Translation2d frontLeftLocation;
        public Translation2d frontRightLocation;
        public Translation2d backLeftLocation;
        public Translation2d backRightLocation;
        public Double wheelDiameterMeters;
        /** Gear reduction between motor and wheel, e.g. 19.2 for a 19.2:1 gearbox. */
        public Double motorRotationsPerWheelRotation;
        public OnboardIMU.MountOrientation imuMountOrientation;

        private Settings() {}
    }
}

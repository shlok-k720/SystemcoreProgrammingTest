package first.robot.localization;

import java.util.Objects;
import java.util.function.Supplier;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Rotation2d;

import first.robot.constants.configurations.IMUConfig;

/** A source of robot yaw, CCW positive, for field-centric driving. */
public interface IMU {
    /** The robot's yaw, CCW positive. */
    Rotation2d getYaw();

    /** Makes the current direction read as zero yaw. */
    void resetYaw();

    default double getYawRadians() {
        return getYaw().getRadians();
    }

    /**
     * Creates the IMU selected by {@code config}: the onboard IMU (zeroed now), or the localizer's
     * heading. The localizer is only fetched on first use, so it may be created after this IMU.
     */
    static IMU create(IMUConfig config, Supplier<? extends Localizer> localizer) {
        Objects.requireNonNull(localizer, "localizer");
        return switch (config.source()) {
            case ONBOARD -> {
                OnboardIMU onboard = new OnboardIMU(config.mountOrientation());
                onboard.resetYaw();
                yield of(onboard);
            }
            case LOCALIZER -> lazy(() -> localizer.get().createIMU());
        };
    }

    /** Adapts the SystemCore's built-in IMU. */
    static IMU of(OnboardIMU imu) {
        Objects.requireNonNull(imu, "imu");
        return new IMU() {
            @Override
            public Rotation2d getYaw() {
                return imu.getRotation2d();
            }

            @Override
            public void resetYaw() {
                imu.resetYaw();
            }
        };
    }

    /** Defers creating the IMU until first use, e.g. when its source is constructed later. */
    static IMU lazy(Supplier<IMU> factory) {
        Objects.requireNonNull(factory, "factory");
        return new IMU() {
            private IMU imu;

            private IMU get() {
                if (imu == null) {
                    imu = Objects.requireNonNull(factory.get(), "factory returned null");
                }
                return imu;
            }

            @Override
            public Rotation2d getYaw() {
                return get().getYaw();
            }

            @Override
            public void resetYaw() {
                get().resetYaw();
            }
        };
    }
}

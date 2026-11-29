package first.util.a301;

import java.util.Objects;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;

/** Converts robot-relative velocity requests to approximate open-loop wheel throttles. */
public final class MecanumVelocityAdapter {
    private final MecanumDriveKinematics kinematics;
    private final double maxWheelVelocity;

    /** @param maxWheelVelocity measured full-throttle wheel speed in meters per second */
    public MecanumVelocityAdapter(MecanumDriveKinematics kinematics, double maxWheelVelocity) {
        this.kinematics = Objects.requireNonNull(kinematics, "kinematics");
        if (!Double.isFinite(maxWheelVelocity) || maxWheelVelocity <= 0) {
            throw new IllegalArgumentException("maxWheelVelocity must be finite and positive");
        }
        this.maxWheelVelocity = maxWheelVelocity;
    }

    /** Returns FL, FR, BL, BR throttles, ratio-preserving if a wheel request exceeds the maximum. */
    public double[] throttles(ChassisVelocities velocity) {
        Objects.requireNonNull(velocity, "velocity");
        if (!Double.isFinite(velocity.vx) || !Double.isFinite(velocity.vy)
            || !Double.isFinite(velocity.omega)) {
            throw new IllegalArgumentException("velocity must be finite");
        }
        MecanumDriveWheelVelocities wheels = kinematics.toWheelVelocities(velocity)
            .desaturate(maxWheelVelocity);
        if (!Double.isFinite(wheels.frontLeft) || !Double.isFinite(wheels.frontRight)
            || !Double.isFinite(wheels.rearLeft) || !Double.isFinite(wheels.rearRight)) {
            throw new IllegalStateException("mecanum kinematics produced invalid wheel velocities");
        }
        return new double[] {
            wheels.frontLeft / maxWheelVelocity, wheels.frontRight / maxWheelVelocity,
            wheels.rearLeft / maxWheelVelocity, wheels.rearRight / maxWheelVelocity
        };
    }
}

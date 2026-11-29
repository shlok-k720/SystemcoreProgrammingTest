package first.util.a301;

import java.util.Objects;
import java.util.function.Consumer;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;

/**
 * Converts chassis velocity requests to closed-loop A301 motor RPM setpoints.
 * The motor firmware performs the wheel velocity feedback loop.
 */
public final class MecanumWheelVelocityController implements Consumer<ChassisVelocities> {
    public enum Wheel { FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT }

    public interface WheelIO {
        /** Returns null if feedback is healthy, otherwise a description of the fault. */
        String checkFeedback(Wheel wheel);
        /** Returns null on success, otherwise a description of the motor error. */
        String setVelocity(Wheel wheel, double motorRpm);
        void stop();
    }

    private final MecanumDriveKinematics kinematics;
    private final double maxWheelVelocity;
    private final double metersPerMotorRotation;
    private final WheelIO io;

    public MecanumWheelVelocityController(MecanumDriveKinematics kinematics, double maxWheelVelocity,
                                           double metersPerMotorRotation, WheelIO io) {
        this.kinematics = Objects.requireNonNull(kinematics, "kinematics");
        this.io = Objects.requireNonNull(io, "io");
        if (!Double.isFinite(maxWheelVelocity) || maxWheelVelocity <= 0
            || !Double.isFinite(metersPerMotorRotation) || metersPerMotorRotation <= 0
            || !Double.isFinite(maxWheelVelocity / metersPerMotorRotation * 60)
            || maxWheelVelocity / metersPerMotorRotation * 60 > Float.MAX_VALUE) {
            throw new IllegalArgumentException("Invalid wheel speed or encoder conversion");
        }
        this.maxWheelVelocity = maxWheelVelocity;
        this.metersPerMotorRotation = metersPerMotorRotation;
    }

    @Override
    public void accept(ChassisVelocities velocity) {
        Objects.requireNonNull(velocity, "velocity");
        if (!Double.isFinite(velocity.vx) || !Double.isFinite(velocity.vy)
            || !Double.isFinite(velocity.omega)) {
            io.stop();
            throw new IllegalArgumentException("Chassis velocity must be finite");
        }
        if (velocity.vx == 0 && velocity.vy == 0 && velocity.omega == 0) {
            io.stop();
            return;
        }
        MecanumDriveWheelVelocities wheels = kinematics.toWheelVelocities(velocity)
            .desaturate(maxWheelVelocity);
        double[] values = {wheels.frontLeft, wheels.frontRight, wheels.rearLeft, wheels.rearRight};
        for (double value : values) {
            if (!Double.isFinite(value)) {
                io.stop();
                throw new IllegalStateException("Mecanum kinematics produced invalid wheel velocity");
            }
        }
        Wheel[] order = Wheel.values();
        try {
            for (Wheel wheel : order) {
                String error = io.checkFeedback(wheel);
                if (error != null) throw new IllegalStateException("A301 feedback " + wheel + ": " + error);
            }
            for (int i = 0; i < order.length; i++) {
                String error = io.setVelocity(order[i], values[i] / metersPerMotorRotation * 60);
                if (error != null) throw new IllegalStateException("A301 velocity command " + order[i] + ": " + error);
            }
        } catch (RuntimeException error) {
            io.stop();
            DriverStationErrors.reportWarning("Wheel velocity control failed: " + error.getMessage(), false);
            throw error;
        }
    }
}

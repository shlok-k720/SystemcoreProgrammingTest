package first.robot.localization;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.TelemetryTable;

import first.robot.modules.Module;

/**
 * Tracks the robot's pose on the field.
 *
 * <p>Uses WPILib conventions: meters and radians, +x forward, +y left, counter-clockwise positive.
 * {@link first.robot.Robot} calls {@link #update()} once per loop before the scheduler runs, so
 * commands always see this loop's pose.
 */
public interface Localizer extends Module {
    /** Reads the sensors and advances the pose estimate. Call exactly once per loop. */
    void update();

    /** The latest pose estimate. */
    Pose2d getPose();

    /** The latest velocity estimate in the robot's frame (vx forward, vy left, omega CCW). */
    ChassisVelocities getRobotRelativeVelocity();

    /** The latest velocity estimate in the field frame. */
    default ChassisVelocities getFieldRelativeVelocity() {
        return getRobotRelativeVelocity().toFieldRelative(getPose().getRotation());
    }

    /** Teleports the pose estimate, e.g. to an auto's starting pose. */
    void setPose(Pose2d pose);

    /** Teleports only the heading, keeping the current translation. */
    default void setHeading(Rotation2d heading) {
        setPose(new Pose2d(getPose().getTranslation(), heading));
    }

    /** Whether the last {@link #update()} produced a trustworthy pose. */
    boolean isHealthy();

    /** A short human-readable status, e.g. {@code "READY"} or {@code "CRC_ERROR"}. */
    String getStatus();

    default Command resetPose(Pose2d pose) {
        return run(c -> setPose(pose)).named("Reset Pose");
    }

    /**
     * An {@link IMU} backed by this localizer's heading. Its {@link IMU#resetYaw()} sets the pose's
     * heading to zero (keeping translation), so it changes the field pose.
     */
    default IMU createIMU() {
        return new IMU() {
            @Override
            public Rotation2d getYaw() {
                return getPose().getRotation();
            }

            @Override
            public void resetYaw() {
                setHeading(Rotation2d.ZERO);
            }
        };
    }

    @Override
    default void log(TelemetryTable table) {
        table.log("pose", getPose(), Pose2d.struct);
        table.log("robotVelocity", getRobotRelativeVelocity(), ChassisVelocities.struct);
        table.log("healthy", isHealthy());
        table.log("status", getStatus());
    }
}

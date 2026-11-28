package first.robot.localization;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Estimates robot-relative velocity from successive poses (pose delta as a twist, over dt). */
final class VelocityEstimator {
    private Pose2d lastPose;
    private double lastTimeSeconds;
    private ChassisVelocities velocity = new ChassisVelocities();

    ChassisVelocities update(Pose2d pose, double timeSeconds) {
        if (lastPose != null) {
            double dt = timeSeconds - lastTimeSeconds;
            if (dt > 1e-6) {
                Twist2d twist = pose.minus(lastPose).log();
                velocity = new ChassisVelocities(twist.dx / dt, twist.dy / dt, twist.dtheta / dt);
            }
        }
        lastPose = pose;
        lastTimeSeconds = timeSeconds;
        return velocity;
    }

    /** Forgets the previous pose so a teleport doesn't read as a huge velocity. */
    void reset() {
        lastPose = null;
        velocity = new ChassisVelocities();
    }

    ChassisVelocities get() {
        return velocity;
    }
}

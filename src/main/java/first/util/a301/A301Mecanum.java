package first.util.a301;

import com.revrobotics.spark.A301;

import first.util.config.vars.Var;

public class A301Mecanum {

    public final A301 fl, fr, bl, br;
    public final Var<Boolean> doMaxPowerScaling = new Var<>("A301 Mecanum Do Max Power Scaling", true);
    
    public A301Mecanum(
        A301 frontLeft,
        A301 frontRight,
        A301 backLeft,
        A301 backRight,
        boolean doMaxPowerScaling
    ) {
        fl = frontLeft;
        fr = frontRight;
        bl = backLeft;
        br = backRight;
        this.doMaxPowerScaling.set(doMaxPowerScaling);
    }

    public void setMotorSpeeds(double flSpeed, double frSpeed, double blSpeed, double brSpeed) {
        fl.setThrottle(flSpeed);
        fr.setThrottle(frSpeed);
        bl.setThrottle(blSpeed);
        br.setThrottle(brSpeed);
    }

    public void stop() {
        setMotorSpeeds(0, 0, 0, 0);
    }

    public void driveRobotCentric(double forward, double strafe, double rotation) {
        double[] speeds = wheelSpeeds(forward, strafe, rotation, doMaxPowerScaling.get());
        setMotorSpeeds(speeds[0], speeds[1], speeds[2], speeds[3]);
    }

    /**
     * Mixes a robot-centric command into wheel speeds {@code {fl, fr, bl, br}}. Strafe is positive
     * right and rotation positive clockwise.
     *
     * @param scale if true and any speed exceeds 1, divide all by the largest so the ratios (and the
     *     drive direction) are kept instead of clipping
     */
    public static double[] wheelSpeeds(double forward, double strafe, double rotation, boolean scale) {
        double[] speeds = {
            forward + strafe + rotation,
            forward - strafe - rotation,
            forward - strafe + rotation,
            forward + strafe - rotation
        };
        return scale ? maxPowerScaling(speeds) : speeds;
    }

    /** Scales {@code speeds} in place so the largest magnitude is at most 1, and returns it. */
    public static double[] maxPowerScaling(double[] speeds) {
        double max = 0;
        for (double speed : speeds) {
            max = Math.max(max, Math.abs(speed));
        }
        if (max > 1.0) {
            for (int i = 0; i < speeds.length; i++) {
                speeds[i] /= max;
            }
        }
        return speeds;
    }

    public void driveFieldCentric(double forward, double strafe, double rotation, double robotAngleRadians) {
        double newForward = forward * Math.cos(robotAngleRadians) + strafe * Math.sin(robotAngleRadians);
        double newStrafe = -forward * Math.sin(robotAngleRadians) + strafe * Math.cos(robotAngleRadians);
        driveRobotCentric(newForward, newStrafe, rotation);
    }
}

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
        double flSpeed = forward + strafe + rotation;
        double frSpeed = forward - strafe - rotation;
        double blSpeed = forward - strafe + rotation;
        double brSpeed = forward + strafe - rotation;
        if (doMaxPowerScaling.get()) {
            maxPowerScaling(flSpeed, frSpeed, blSpeed, brSpeed);
        }
        setMotorSpeeds(flSpeed, frSpeed, blSpeed, brSpeed);
    }

    public void maxPowerScaling(double flSpeed, double frSpeed, double blSpeed, double brSpeed) {
        double max = Math.max(Math.max(Math.abs(flSpeed), Math.abs(frSpeed)), Math.max(Math.abs(blSpeed), Math.abs(brSpeed)));
        if (max > 1.0) {
            flSpeed /= max;
            frSpeed /= max;
            blSpeed /= max;
            brSpeed /= max;
        }
    }

    public void driveFieldCentric(double forward, double strafe, double rotation, double robotAngleRadians) {
        double newForward = forward * Math.cos(robotAngleRadians) + strafe * Math.sin(robotAngleRadians);
        double newStrafe = -forward * Math.sin(robotAngleRadians) + strafe * Math.cos(robotAngleRadians);
        driveRobotCentric(newForward, newStrafe, rotation);
    }
}

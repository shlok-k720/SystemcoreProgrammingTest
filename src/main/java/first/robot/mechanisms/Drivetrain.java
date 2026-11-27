package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.hardware.imu.OnboardIMU;
import first.robot.constants.Constants;
import first.util.A301Builder;
import first.util.A301Mecanum;

public class Drivetrain implements Mechanism {
    A301Mecanum drive;
    OnboardIMU imu;

    public Drivetrain() {
        drive = new A301Mecanum(
            new A301Builder(Constants.getInstance().mecanum.frontLeftMotorPort()).setDirection(Constants.getInstance().mecanum.frontLeftMotorDirection()).build(),
            new A301Builder(Constants.getInstance().mecanum.frontRightMotorPort()).setDirection(Constants.getInstance().mecanum.frontRightMotorDirection()).build(),
            new A301Builder(Constants.getInstance().mecanum.backLeftMotorPort()).setDirection(Constants.getInstance().mecanum.backLeftMotorDirection()).build(),
            new A301Builder(Constants.getInstance().mecanum.backRightMotorPort()).setDirection(Constants.getInstance().mecanum.backRightMotorDirection()).build(),
            Constants.getInstance().mecanum.doMaxPowerScaling()
        );
        imu = new OnboardIMU(Constants.getInstance().mecanum.imuMountOrientation());
        imu.resetYaw();
        setDefaultCommand(idle);
    }

    public Command idle = run(c -> {
        drive.stop();
    }).named("Idle");

    public Command drive(double forward, double strafe, double rotation) {
        return run(c -> {
            if (Constants.getInstance().driver.doFieldCentric()) {
                drive.driveFieldCentric(forward, strafe, rotation, getYaw());
            } else {
                drive.driveRobotCentric(forward, strafe, rotation);
            }
        }).named("Drive No Scaling");
    }

    public Command drive(CommandGamepad gamepad) {
        return run(c -> {
            double forward = -gamepad.getLeftY() * Constants.getInstance().driver.translationalScaling();
            double strafe = gamepad.getLeftX() * Constants.getInstance().driver.translationalScaling();
            double rotation = gamepad.getRightX() * Constants.getInstance().driver.rotationalScaling();
            if (Constants.getInstance().driver.doFieldCentric()) {
                drive.driveFieldCentric(forward, strafe, rotation, getYaw());
            } else {
                drive.driveRobotCentric(forward, strafe, rotation);
            }
        }).named("Drive With Gamepad/Scaling");
    }

    public Command driveNoScaling(CommandGamepad gamepad) {
        return run(c -> {
            double forward = -gamepad.getLeftY();
            double strafe = gamepad.getLeftX();
            double rotation = gamepad.getRightX();
            if (Constants.getInstance().driver.doFieldCentric()) {
                drive.driveFieldCentric(forward, strafe, rotation, getYaw());
            } else {
                drive.driveRobotCentric(forward, strafe, rotation);
            }
        }).named("Drive With Gamepad/No Scaling");
    }

    public Command setMotorSpeeds(double frontLeft, double frontRight, double backLeft, double backRight) {
        return run(c -> {
            drive.setMotorSpeeds(
                frontLeft,
                frontRight,
                backLeft,
                backRight
            );
        }).named("Set Motor Speeds (No Max Power Scaling)");
    }

    public Command resetYaw() {
        return run(c -> {
            imu.resetYaw();
        }).named("Reset Yaw");
    }

    public double getYaw() {
        return imu.getYawRadians();
    }
}

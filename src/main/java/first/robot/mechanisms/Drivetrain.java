package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import first.robot.constants.Constants;
import first.robot.modules.Module;
import first.robot.modules.Stoppable;
import first.util.a301.A301Builder;
import first.util.a301.A301Mecanum;

/**
 * Mecanum drivetrain. Commands drive the motors directly; the idle default command stops them.
 * Epilogue logs the current action and yaw.
 */
@Logged
public class Drivetrain implements Module, Stoppable {
    @NotLogged
    private final A301Mecanum drive;
    @NotLogged
    private final OnboardIMU imu;
    @Logged(name = "action")
    private String lastAction = "Idle";

    /** Stops the motors every loop. The default command. */
    @NotLogged
    public final Command idle;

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
        idle = runRepeatedly(() -> {
            lastAction = "Idle";
            drive.stop();
        }).named("Idle");
        setDefaultCommand(idle);
    }

    @Override
    public void stop() {
        lastAction = "Stopped";
        drive.stop();
    }

    public Command drive(double forward, double strafe, double rotation) {
        return runRepeatedly(() -> driveOnce(forward, strafe, rotation)).named("Drive No Scaling");
    }

    public Command drive(CommandGamepad gamepad) {
        return runRepeatedly(() -> {
            double translational = Constants.getInstance().driver.translationalScaling();
            double rotational = Constants.getInstance().driver.rotationalScaling();
            driveOnce(-gamepad.getLeftY() * translational, gamepad.getLeftX() * translational,
                gamepad.getRightX() * rotational);
        }).named("Drive With Gamepad/Scaling");
    }

    public Command driveNoScaling(CommandGamepad gamepad) {
        return runRepeatedly(() -> driveOnce(-gamepad.getLeftY(), gamepad.getLeftX(), gamepad.getRightX()))
            .named("Drive With Gamepad/No Scaling");
    }

    public Command setMotorSpeeds(double frontLeft, double frontRight, double backLeft, double backRight) {
        return runRepeatedly(() -> {
            lastAction = "WheelSpeeds";
            drive.setMotorSpeeds(frontLeft, frontRight, backLeft, backRight);
        }).named("Set Motor Speeds (No Max Power Scaling)");
    }

    public Command resetYaw() {
        return run(c -> imu.resetYaw()).named("Reset Yaw");
    }

    @Logged(name = "yawRadians")
    public double getYaw() {
        return imu.getYawRadians();
    }

    /** Distance each wheel has traveled, in meters. Assumes A301 encoder positions are in rotations. */
    @NotLogged
    public MecanumDriveWheelPositions getWheelPositions() {
        double metersPerRotation = Constants.getInstance().mecanumOdometry.metersPerMotorRotation();
        return new MecanumDriveWheelPositions(
            drive.fl.getRelativeEncoderPosition().get() * metersPerRotation,
            drive.fr.getRelativeEncoderPosition().get() * metersPerRotation,
            drive.bl.getRelativeEncoderPosition().get() * metersPerRotation,
            drive.br.getRelativeEncoderPosition().get() * metersPerRotation
        );
    }

    private void driveOnce(double forward, double strafe, double rotation) {
        if (Constants.getInstance().driver.doFieldCentric()) {
            lastAction = "FieldCentric";
            drive.driveFieldCentric(forward, strafe, rotation, getYaw());
        } else {
            lastAction = "RobotCentric";
            drive.driveRobotCentric(forward, strafe, rotation);
        }
    }
}

package first.robot.mechanisms;

import java.util.Objects;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import com.revrobotics.spark.A301;

import first.robot.constants.Constants;
import first.robot.constants.configurations.DriverConfig;
import first.robot.constants.configurations.MecanumConfig;
import first.robot.localization.IMU;
import first.robot.modules.Module;
import first.robot.modules.Stoppable;
import first.util.a301.A301Builder;
import first.util.a301.A301Mecanum;
import first.util.a301.Direction;

/**
 * Mecanum drivetrain. Commands drive the motors directly; the idle default command stops them.
 * Field-centric driving uses the {@link IMU} chosen in {@code Constants.imu}.
 * Epilogue logs the current action and yaw.
 */
@Logged
public class Drivetrain implements Module, Stoppable {
    @NotLogged
    private final A301Mecanum drive;
    @NotLogged
    private final IMU imu;
    @NotLogged
    private final DriverConfig driverConfig = Constants.getInstance().driver;
    @NotLogged
    private final double metersPerMotorRotation = Constants.getInstance().mecanumOdometry.metersPerMotorRotation();
    @Logged(name = "action")
    private String lastAction = "Idle";

    /** Stops the motors every loop. The default command. */
    @NotLogged
    public final Command idle;

    /** @param imu yaw source for field-centric driving */
    public Drivetrain(IMU imu) {
        this.imu = Objects.requireNonNull(imu, "imu");
        drive = createDrive(Constants.getInstance().mecanum);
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
            double translational = driverConfig.translationalScaling();
            double rotational = driverConfig.rotationalScaling();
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
        return new MecanumDriveWheelPositions(
            meters(drive.fl), meters(drive.fr), meters(drive.bl), meters(drive.br));
    }

    private void driveOnce(double forward, double strafe, double rotation) {
        if (driverConfig.doFieldCentric()) {
            lastAction = "FieldCentric";
            // A301Mecanum uses FTC conventions (strafe right, clockwise angle), so negate the CCW heading.
            drive.driveFieldCentric(forward, strafe, rotation, -getYaw());
        } else {
            lastAction = "RobotCentric";
            drive.driveRobotCentric(forward, strafe, rotation);
        }
    }

    private double meters(A301 motor) {
        return motor.getRelativeEncoderPosition().get() * metersPerMotorRotation;
    }

    private static A301Mecanum createDrive(MecanumConfig config) {
        return new A301Mecanum(
            motor(config.frontLeftMotorPort(), config.frontLeftMotorDirection()),
            motor(config.frontRightMotorPort(), config.frontRightMotorDirection()),
            motor(config.backLeftMotorPort(), config.backLeftMotorDirection()),
            motor(config.backRightMotorPort(), config.backRightMotorDirection()),
            config.doMaxPowerScaling());
    }

    private static A301 motor(CANPort port, Direction direction) {
        return new A301Builder(port).setDirection(direction).build();
    }
}

package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.telemetry.TelemetryTable;
import first.robot.constants.Constants;
import first.robot.modules.Module;
import first.util.a301.A301Builder;
import first.util.a301.A301Mecanum;

/**
 * Mecanum drivetrain. Commands set a drive target; {@link #write()} applies it and {@link #read()}
 * caches the gyro yaw.
 */
public class Drivetrain implements Module {
    private enum Mode { STOPPED, ROBOT_CENTRIC, FIELD_CENTRIC, WHEEL_SPEEDS }

    private final A301Mecanum drive;
    private final OnboardIMU imu;

    private double yaw;
    private Mode mode = Mode.STOPPED;
    private double forward, strafe, rotation;
    private double frontLeft, frontRight, backLeft, backRight;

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

    @Override
    public void read() {
        yaw = imu.getYawRadians();
    }

    @Override
    public void write() {
        switch (mode) {
            case STOPPED -> drive.stop();
            case ROBOT_CENTRIC -> drive.driveRobotCentric(forward, strafe, rotation);
            case FIELD_CENTRIC -> drive.driveFieldCentric(forward, strafe, rotation, yaw);
            case WHEEL_SPEEDS -> drive.setMotorSpeeds(frontLeft, frontRight, backLeft, backRight);
        }
    }

    @Override
    public void stop() {
        mode = Mode.STOPPED;
        drive.stop();
    }

    @Override
    public void log(TelemetryTable table) {
        table.log("mode", mode.name());
        table.log("yawRadians", yaw);
    }

    public Command idle = runRepeatedly(() -> mode = Mode.STOPPED).named("Idle");

    public Command drive(double forward, double strafe, double rotation) {
        return runRepeatedly(() -> setTarget(forward, strafe, rotation)).named("Drive No Scaling");
    }

    public Command drive(CommandGamepad gamepad) {
        return runRepeatedly(() -> {
            double translational = Constants.getInstance().driver.translationalScaling();
            double rotational = Constants.getInstance().driver.rotationalScaling();
            setTarget(-gamepad.getLeftY() * translational, gamepad.getLeftX() * translational,
                gamepad.getRightX() * rotational);
        }).named("Drive With Gamepad/Scaling");
    }

    public Command driveNoScaling(CommandGamepad gamepad) {
        return runRepeatedly(() -> setTarget(-gamepad.getLeftY(), gamepad.getLeftX(), gamepad.getRightX()))
            .named("Drive With Gamepad/No Scaling");
    }

    public Command setMotorSpeeds(double frontLeft, double frontRight, double backLeft, double backRight) {
        return runRepeatedly(() -> {
            mode = Mode.WHEEL_SPEEDS;
            this.frontLeft = frontLeft;
            this.frontRight = frontRight;
            this.backLeft = backLeft;
            this.backRight = backRight;
        }).named("Set Motor Speeds (No Max Power Scaling)");
    }

    public Command resetYaw() {
        return run(c -> {
            imu.resetYaw();
            yaw = 0;
        }).named("Reset Yaw");
    }

    /** Gyro yaw in radians, as of the start of this loop. */
    public double getYaw() {
        return yaw;
    }

    private void setTarget(double forward, double strafe, double rotation) {
        mode = Constants.getInstance().driver.doFieldCentric() ? Mode.FIELD_CENTRIC : Mode.ROBOT_CENTRIC;
        this.forward = forward;
        this.strafe = strafe;
        this.rotation = rotation;
    }
}

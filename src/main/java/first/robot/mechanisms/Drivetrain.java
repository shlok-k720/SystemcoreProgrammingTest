package first.robot.mechanisms;

import java.util.Objects;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import org.wpilib.math.kinematics.ChassisVelocities;
import com.revrobotics.spark.A301;
import com.revrobotics.REVLibError;

import first.robot.constants.Constants;
import first.robot.constants.configurations.DriverConfig;
import first.robot.constants.configurations.MecanumConfig;
import first.robot.localization.IMU;
import first.robot.modules.Module;
import first.robot.modules.Stoppable;
import first.util.a301.A301Builder;
import first.util.a301.A301Mecanum;
import first.util.a301.Direction;
import first.util.a301.MecanumVelocityAdapter;
import first.util.a301.MecanumWheelVelocityController;
import first.util.path.PedroMecanumDrive;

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

    /**
     * Applies robot-relative WPILib velocity requests as approximate open-loop throttles. Construct
     * the adapter once using the measured full-throttle wheel speed and calibrated wheel geometry.
     * This is not closed-loop velocity control; actual speed varies with load and battery voltage.
     */
    public void driveRobotRelativeOpenLoop(ChassisVelocities velocity, MecanumVelocityAdapter adapter) {
        double[] speeds = Objects.requireNonNull(adapter, "adapter").throttles(velocity);
        lastAction = "RobotRelativeVelocityOpenLoop";
        drive.setMotorSpeeds(speeds[0], speeds[1], speeds[2], speeds[3]);
    }

    /**
     * Creates a closed-loop velocity output for a path follower. The maximum wheel speed and
     * odometry geometry must be measured; the A301 velocity mode accepts motor RPM.
     */
    public MecanumWheelVelocityController createWheelVelocityController(double maxWheelMetersPerSecond) {
        return new MecanumWheelVelocityController(Constants.getInstance().mecanumOdometry.kinematics(),
            maxWheelMetersPerSecond, metersPerMotorRotation, new MecanumWheelVelocityController.WheelIO() {
                private A301 motor(MecanumWheelVelocityController.Wheel wheel) {
                    return switch (wheel) {
                        case FRONT_LEFT -> drive.fl;
                        case FRONT_RIGHT -> drive.fr;
                        case BACK_LEFT -> drive.bl;
                        case BACK_RIGHT -> drive.br;
                    };
                }

                @Override
                public String checkFeedback(MecanumWheelVelocityController.Wheel wheel) {
                    A301 motor = motor(wheel);
                    var velocity = motor.getEncoderVelocity();
                    if (!velocity.isValid() || !Double.isFinite(velocity.get())) {
                        return "invalid encoder velocity: " + velocity.getError();
                    }
                    var fault = motor.hasActiveFault();
                    if (!fault.isValid()) return "invalid motor fault status: " + fault.getError();
                    return fault.get() ? "motor reports an active fault" : null;
                }

                @Override
                public String setVelocity(MecanumWheelVelocityController.Wheel wheel, double motorRpm) {
                    REVLibError error = motor(wheel).setVelocity(motorRpm);
                    lastAction = "RobotRelativeVelocityClosedLoop";
                    return error == REVLibError.kOk ? null : error.toString();
                }

                @Override
                public void stop() {
                    Drivetrain.this.stop();
                }
            });
    }

    /** Creates Foresight's open-loop motor-power output; it does not use A301 velocity mode. */
    public PedroMecanumDrive createPedroMecanumDrive() {
        return new PedroMecanumDrive(speeds -> {
            lastAction = "ForesightPower";
            drive.setMotorSpeeds(speeds[0], speeds[1], speeds[2], speeds[3]);
        });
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

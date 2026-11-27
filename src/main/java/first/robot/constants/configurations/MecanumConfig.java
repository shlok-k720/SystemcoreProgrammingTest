package first.robot.constants.configurations;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.imu.OnboardIMU;

import first.util.Direction;
import first.util.config.Configuration;
import first.util.config.Configurator;
import first.util.config.vars.Var;


public class MecanumConfig extends Configuration<MecanumConfig> {
    public Var<CANPort> frontLeftMotorPort;
    public Var<CANPort> frontRightMotorPort;
    public Var<CANPort> backLeftMotorPort;
    public Var<CANPort> backRightMotorPort;

    public Var<Direction> frontLeftMotorDirection;
    public Var<Direction> frontRightMotorDirection;
    public Var<Direction> backLeftMotorDirection;
    public Var<Direction> backRightMotorDirection;

    public Var<Boolean> doMaxPowerScaling;

    public Var<OnboardIMU.MountOrientation> imuMountOrientation;

    public MecanumConfig(Configurator<MecanumConfig> configurator) {
        super(configurator);
    }

    @Override
    public void defaults() {
        frontLeftMotorPort = var("frontLeftMotorPort", CANPort.CAN_D10);
        frontRightMotorPort = var("frontRightMotorPort", CANPort.CAN_D11);
        backLeftMotorPort = var("backLeftMotorPort", CANPort.CAN_D12);
        backRightMotorPort = var("backRightMotorPort", CANPort.CAN_D13);

        frontLeftMotorDirection = var("frontLeftMotorDirection", Direction.FORWARD);
        frontRightMotorDirection = var("frontRightMotorDirection", Direction.FORWARD);
        backLeftMotorDirection = var("backLeftMotorDirection", Direction.FORWARD);
        backRightMotorDirection = var("backRightMotorDirection", Direction.FORWARD);

        doMaxPowerScaling = var("doMaxPowerScaling", true);
        imuMountOrientation = var("imuMountOrientation", OnboardIMU.MountOrientation.FLAT);
    }
}

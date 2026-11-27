package first.robot.constants;

import first.robot.constants.configurations.DriverConfig;
import first.robot.constants.configurations.MecanumConfig;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.imu.OnboardIMU;
import first.util.Direction;

public final class Constants {
    private static Constants instance;

    private Constants() {
    }

    public static Constants getInstance() {
        if (instance == null) {
            instance = new Constants();
        }
        return instance;
    }

    public DriverConfig driver = new DriverConfig(c-> {
        c.driverControllerPort.set(1);
        c.doFieldCentric.set(true);

        c.translationalScaling.set(1.0);
        c.rotationalScaling.set(1.0);
    });

    public MecanumConfig mecanum = new MecanumConfig(c-> {
        c.frontLeftMotorPort.set(CANPort.CAN_D10);
        c.frontRightMotorPort.set(CANPort.CAN_D11);
        c.backLeftMotorPort.set(CANPort.CAN_D12);
        c.backRightMotorPort.set(CANPort.CAN_D13);

        c.frontLeftMotorDirection.set(Direction.FORWARD);
        c.frontRightMotorDirection.set(Direction.FORWARD);
        c.backLeftMotorDirection.set(Direction.FORWARD);
        c.backRightMotorDirection.set(Direction.FORWARD);

        c.doMaxPowerScaling.set(true);
        c.imuMountOrientation.set(OnboardIMU.MountOrientation.FLAT);
    });

}

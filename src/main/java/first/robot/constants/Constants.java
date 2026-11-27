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

    public final DriverConfig driver = DriverConfig.configure(c -> {
        c.driverControllerPort = 1;
        c.doFieldCentric = true;
        c.translationalScaling = 1.0;
        c.rotationalScaling = 1.0;
    });

    public final MecanumConfig mecanum = MecanumConfig.configure(c -> {
        c.frontLeft.canPort = CANPort.CAN_D10;
        c.frontLeft.direction = Direction.FORWARD;

        c.frontRight.canPort = CANPort.CAN_D11;
        c.frontRight.direction = Direction.FORWARD;

        c.backLeft.canPort = CANPort.CAN_D12;
        c.backLeft.direction = Direction.FORWARD;

        c.backRight.canPort = CANPort.CAN_D13;
        c.backRight.direction = Direction.FORWARD;

        c.doMaxPowerScaling = true;
        c.imuMountOrientation = OnboardIMU.MountOrientation.FLAT;
    });

}

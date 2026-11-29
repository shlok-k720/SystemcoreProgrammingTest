package first.robot.constants;

import first.robot.constants.configurations.DriverConfig;
import first.robot.constants.configurations.IMUConfig;
import first.robot.constants.configurations.MecanumConfig;
import first.robot.constants.configurations.MecanumOdometryConfig;
import first.robot.constants.configurations.OctoQuadConfig;
import first.robot.constants.configurations.PinpointConfig;
import first.robot.constants.configurations.TwoDeadWheelConfig;
import first.robot.localization.OdometryPodResolution;
import org.wpilib.drivers.odometry.GoBildaPinpoint;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.bus.I2C;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Translation2d;
import first.util.a301.Direction;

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

    public final IMUConfig imu = IMUConfig.configure(c -> {
        c.source = IMUConfig.Source.ONBOARD;
        c.mountOrientation = OnboardIMU.MountOrientation.FLAT;
    });

    public final MecanumConfig mecanum = MecanumConfig.configure(c -> {
        c.frontLeft.canPort = CANPort.CAN_D0;
        c.frontLeft.direction = Direction.FORWARD;

        c.frontRight.canPort = CANPort.CAN_D1;
        c.frontRight.direction = Direction.FORWARD;

        c.backLeft.canPort = CANPort.CAN_D2;
        c.backLeft.direction = Direction.FORWARD;

        c.backRight.canPort = CANPort.CAN_D3;
        c.backRight.direction = Direction.FORWARD;

        c.doMaxPowerScaling = true;
    });

    /*
    public final PinpointConfig pinpoint = PinpointConfig.configure(c -> {
        c.port = I2C.Port.PORT_0;
        c.xPodOffsetMeters = 0.0;
        c.yPodOffsetMeters = 0.0;
        c.xPodDirection = GoBildaPinpoint.EncoderDirection.FORWARD;
        c.yPodDirection = GoBildaPinpoint.EncoderDirection.FORWARD;
        c.resolution = OdometryPodResolution.GOBILDA_SWINGARM;
    });

    public final OctoQuadConfig octoQuad = OctoQuadConfig.configure(c -> {
        c.port = I2C.Port.PORT_0;
        c.xPodChannel = 0;
        c.yPodChannel = 1;
        c.xPodReversed = false;
        c.yPodReversed = false;
        c.xPodResolution = OdometryPodResolution.GOBILDA_SWINGARM; // measure for best accuracy
        c.yPodResolution = OdometryPodResolution.GOBILDA_SWINGARM;
        c.trackingCenterOffsetXMeters = 0.0;
        c.trackingCenterOffsetYMeters = 0.0;
        c.headingScalar = 1.0;
        c.velocityIntervalMs = 25;
    });

    public final TwoDeadWheelConfig twoDeadWheel = TwoDeadWheelConfig.configure(c -> {
        c.xChannelA = 0;
        c.xChannelB = 1;
        c.xReversed = false;
        c.yChannelA = 2;
        c.yChannelB = 3;
        c.yReversed = false;
        c.xWheelYPositionMeters = 0.0;
        c.yWheelXPositionMeters = 0.0;
        c.xPodResolution = OdometryPodResolution.fromWheel(0.032, 2000);
        c.yPodResolution = OdometryPodResolution.fromWheel(0.032, 2000);
    });
     */
    public final MecanumOdometryConfig mecanumOdometry = MecanumOdometryConfig.configure(c -> {
        c.frontLeftLocation = new Translation2d(0.15, 0.15);
        c.frontRightLocation = new Translation2d(0.15, -0.15);
        c.backLeftLocation = new Translation2d(-0.15, 0.15);
        c.backRightLocation = new Translation2d(-0.15, -0.15);
        c.wheelDiameterMeters = 0.104;
        c.motorRotationsPerWheelRotation = 1.0;
    });


}

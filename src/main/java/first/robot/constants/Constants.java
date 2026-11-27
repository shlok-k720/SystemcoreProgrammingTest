package first.robot.constants;

import first.robot.constants.configurations.DriverConfiguration;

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

    public DriverConfiguration driverConfiguration = new DriverConfiguration(c-> {
        c.driverControllerPort.set(1);
    });

}

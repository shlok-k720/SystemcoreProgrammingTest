package first.robot.constants.configurations;

import first.util.config.Configuration;
import first.util.config.Configurator;
import first.util.config.vars.Var;

public class DriverConfiguration extends Configuration<DriverConfiguration> {
    public Var<Integer> driverControllerPort;

    public DriverConfiguration(Configurator<DriverConfiguration> configurator) {
        super(configurator);
    }

    @Override
    public void defaults() {
        driverControllerPort = var("driverControllerPort", 1, i -> i >= 0);
    }
}

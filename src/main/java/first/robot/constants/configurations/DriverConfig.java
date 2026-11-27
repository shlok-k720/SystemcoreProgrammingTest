package first.robot.constants.configurations;

import first.util.config.Configuration;
import first.util.config.Configurator;
import first.util.config.vars.Validator;
import first.util.config.vars.Var;

public class DriverConfig extends Configuration<DriverConfig> {
    public Var<Integer> driverControllerPort;
    public Var<Boolean> doFieldCentric;
    public Var<Double> translationalScaling;
    public Var<Double> rotationalScaling; 

    public DriverConfig(Configurator<DriverConfig> configurator) {
        super(configurator);
    }

    @Override
    public void defaults() {
        driverControllerPort = var("driverControllerPort", 1, i -> i >= 0);
        doFieldCentric = var("doFieldCentric", true);
        translationalScaling = var("translationalScaling", 1.0, Validator.nonZero(), Validator.inRange(0, 1));
        rotationalScaling = var("rotationalScaling", 1.0, Validator.nonZero(), Validator.inRange(0, 1));
    }
}

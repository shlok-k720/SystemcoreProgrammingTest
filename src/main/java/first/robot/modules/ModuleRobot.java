package first.robot.modules;

import org.wpilib.framework.OpModeRobot;

/**
 * An {@link OpModeRobot} that owns a {@link ModuleManager} and runs the module loop every robot
 * period: module reads, then the robot's periodic, then module writes. Commands therefore see
 * fresh sensor values, and their outputs are written in the same loop.
 *
 * <p>Register modules in the subclass, e.g. {@code final Drivetrain drivetrain =
 * modules.register(new Drivetrain());}. Use {@link #periodic()} for any extra per-loop robot code.
 */
public abstract class ModuleRobot extends OpModeRobot implements ModuleHost {
    protected final ModuleManager modules = new ModuleManager(this);

    protected ModuleRobot() {
        super();
    }

    protected ModuleRobot(double period) {
        super(period);
    }

    @Override
    public final ModuleManager getModuleManager() {
        return modules;
    }

    @Override
    public final void robotPeriodic() {
        modules.read();
        modules.write();
        periodic();
    }

    /** Called every robot period after module reads and before the module writes. */
    protected void periodic() {}
}

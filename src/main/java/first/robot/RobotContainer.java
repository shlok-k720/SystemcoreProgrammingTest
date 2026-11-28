package first.robot;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import first.robot.constants.Constants;
import first.robot.mechanisms.Drivetrain;
import first.robot.modules.ModuleManager;

/**
 * Holds the robot's mechanisms and controllers, shared by every opmode. Bindings and default
 * commands belong in opmodes, where command3 scopes them to the opmode's lifetime.
 */
@Logged
public class RobotContainer {
    @NotLogged
    public final ModuleManager modules = new ModuleManager();

    @NotLogged
    public final CommandGamepad driver =
        new CommandGamepad(Constants.getInstance().driver.driverControllerPort());

    public final Drivetrain drivetrain = modules.register(new Drivetrain());
}

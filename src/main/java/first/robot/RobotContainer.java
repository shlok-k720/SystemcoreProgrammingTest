package first.robot;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import first.robot.constants.Constants;
import first.robot.localization.Localizer;
import first.robot.localization.MecanumLocalizer;
import first.robot.localization.OctoQuadLocalizer;
import first.robot.localization.PinpointLocalizer;
import first.robot.localization.TwoDeadWheelLocalizer;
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

    /** Logged by {@link Localizer#log} under {@code Modules/}. Updated by {@link Robot} each loop. */
    @NotLogged
    public final Localizer localizer = modules.register(createLocalizer());

    /** Swap the odometry hardware here; each option reads its config from {@code Constants}. */
    protected Localizer createLocalizer() {
        Constants constants = Constants.getInstance();
        //return new PinpointLocalizer(constants.pinpoint);
        // return new OctoQuadLocalizer(constants.octoQuad);
        // return TwoDeadWheelLocalizer.create(constants.twoDeadWheel);
        return MecanumLocalizer.create(constants.mecanumOdometry, drivetrain);
    }
}

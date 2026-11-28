package first.robot.modules;

/**
 * Implemented by the robot class to share its {@link ModuleManager} with
 * {@link first.robot.opmodes.EnhancedOpMode}s.
 */
public interface ModuleHost {
    ModuleManager getModuleManager();
}

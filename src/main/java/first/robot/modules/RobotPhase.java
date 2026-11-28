package first.robot.modules;

/** What the robot is doing, as far as modules are concerned. */
public enum RobotPhase {
    /** Disabled with no {@link first.robot.opmodes.EnhancedOpMode} selected. */
    NO_OPMODE,
    /** Disabled with an {@link first.robot.opmodes.EnhancedOpMode} selected (its init phase). */
    INIT,
    /** Enabled. */
    ENABLED
}

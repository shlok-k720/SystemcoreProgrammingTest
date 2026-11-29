package first.util.path;

import java.util.Map;
import java.util.Objects;
import java.util.function.Consumer;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import first.util.a301.A301Mecanum;

/**
 * Pedro's normalized robot-frame power interface, using +forward, +left and CCW rotation.
 * The callback receives FL, FR, BL, BR throttle values.
 */
public final class PedroMecanumDrive implements Drivetrain {
    private final Consumer<double[]> output;

    public PedroMecanumDrive(Consumer<double[]> output) {
        this.output = Objects.requireNonNull(output, "output");
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        Objects.requireNonNull(powers, "powers");
        if (!finite(powers)) {
            stop();
            throw new IllegalStateException("Foresight produced non-finite motor power");
        }
        output.accept(wheels(powers, true));
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        if (!finite(current) || !finite(delta)) {
            throw new IllegalArgumentException("Invalid Foresight allocation vector");
        }
        double[] a = wheels(current, false);
        double[] b = wheels(delta, false);
        double max = 1;
        for (int i = 0; i < a.length; i++) {
            if (Math.abs(b[i]) > 1e-9) {
                double upper = (1 - a[i]) / b[i];
                double lower = (-1 - a[i]) / b[i];
                if (upper >= 0) max = Math.min(max, upper);
                if (lower >= 0) max = Math.min(max, lower);
            }
        }
        return Math.clamp(max, 0, 1);
    }

    @Override public void stop() { output.accept(new double[4]); }
    @Override public void stop(boolean brake) { stop(); }
    @Override public Map<String, Object> debug() { return Map.of(); }

    @Override
    public double interpolateVelocity(double forward, double strafe, double angle) {
        if (!Double.isFinite(forward) || forward <= 0 || !Double.isFinite(strafe) || strafe <= 0
            || !Double.isFinite(angle)) {
            throw new IllegalArgumentException("Invalid directional velocity limits");
        }
        return 1 / (Math.abs(Math.cos(angle)) / forward + Math.abs(Math.sin(angle)) / strafe);
    }

    private static double[] wheels(DrivePowers powers, boolean scale) {
        return A301Mecanum.wheelSpeeds(powers.forward(), -powers.strafe(), -powers.turn(), scale);
    }

    private static boolean finite(DrivePowers powers) {
        return powers != null && Double.isFinite(powers.forward()) && Double.isFinite(powers.strafe())
            && Double.isFinite(powers.turn());
    }
}

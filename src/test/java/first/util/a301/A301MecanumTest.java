package first.util.a301;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import org.junit.jupiter.api.Test;

class A301MecanumTest {
    @Test
    void scalingKeepsRatiosWhenSaturated() {
        // Raw speeds are {2, 0, 1, 1}; the front-left wheel saturates, so all are halved.
        assertArrayEquals(new double[] {1.0, 0.0, 0.5, 0.5},
            A301Mecanum.wheelSpeeds(1, 0.5, 0.5, true), 1e-9);
    }

    @Test
    void noScalingBelowOneOrWhenDisabled() {
        assertArrayEquals(new double[] {0.6, 0.2, 0.2, 0.6},
            A301Mecanum.wheelSpeeds(0.4, 0.2, 0, true), 1e-9);
        assertArrayEquals(new double[] {2.0, 0.0, 1.0, 1.0},
            A301Mecanum.wheelSpeeds(1, 0.5, 0.5, false), 1e-9);
    }

    @Test
    void scalingHandlesNegativeMagnitudes() {
        assertArrayEquals(new double[] {-1.0, 0.5, 0.5, -1.0},
            A301Mecanum.maxPowerScaling(new double[] {-2, 1, 1, -2}), 1e-9);
    }
}

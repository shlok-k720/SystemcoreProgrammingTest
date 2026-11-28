package first.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;
import org.wpilib.drivers.odometry.GoBildaPinpoint;

class OdometryPodResolutionTest {
    @Test
    void fromWheelMatchesGoBildaDatasheet() {
        // Both goBILDA pods use a 2000 CPR encoder: 48 mm swingarm wheel, 32 mm 4-bar wheel.
        assertEquals(OdometryPodResolution.GOBILDA_SWINGARM.getEncoderTicksPerMeter(),
            OdometryPodResolution.fromWheel(0.048, 2000).getEncoderTicksPerMeter(), 0.01);
        assertEquals(OdometryPodResolution.GOBILDA_FOUR_BAR.getEncoderTicksPerMeter(),
            OdometryPodResolution.fromWheel(0.032, 2000).getEncoderTicksPerMeter(), 0.01);
    }

    @Test
    void fromPinpointMapsPods() {
        assertEquals(OdometryPodResolution.GOBILDA_FOUR_BAR,
            OdometryPodResolution.fromPinpoint(GoBildaPinpoint.OdometryPod.FOUR_BAR));
    }

    @Test
    void rejectsNonPositive() {
        assertThrows(IllegalArgumentException.class, () -> OdometryPodResolution.ofTicksPerMeter(0));
        assertThrows(IllegalArgumentException.class, () -> OdometryPodResolution.fromWheel(-1, 2000));
    }
}

package first.robot.localization;

import org.wpilib.drivers.odometry.GoBildaPinpoint;

@FunctionalInterface
public interface OdometryPodResolution {
    double getEncoderTicksPerMeter();

    static OdometryPodResolution fromPinpoint(GoBildaPinpoint.OdometryPod pod) {
        return switch (pod) {
            case SWINGARM -> GOBILDA_SWINGARM;
            case FOUR_BAR -> GOBILDA_FOUR_BAR;
        };
    }

    /** A measured or datasheet resolution, in quadrature (4x) counts per meter of travel. */
    static OdometryPodResolution ofTicksPerMeter(double ticksPerMeter) {
        if (!(ticksPerMeter > 0) || !Double.isFinite(ticksPerMeter)) {
            throw new IllegalArgumentException("ticksPerMeter must be positive and finite, got " + ticksPerMeter);
        }
        return () -> ticksPerMeter;
    }

    /**
     * Computes the resolution from wheel geometry.
     *
     * @param wheelDiameterMeters odometry wheel diameter
     * @param countsPerRevolution quadrature (4x) counts per wheel revolution (CPR = 4 x PPR), e.g. 2000 for
     *     the goBILDA 4-Bar pod's encoder or 8192 for a REV Through Bore Encoder
     */
    static OdometryPodResolution fromWheel(double wheelDiameterMeters, double countsPerRevolution) {
        if (!(wheelDiameterMeters > 0) || !(countsPerRevolution > 0)) {
            throw new IllegalArgumentException("wheel diameter and counts per revolution must be positive");
        }
        return ofTicksPerMeter(countsPerRevolution / (Math.PI * wheelDiameterMeters));
    }

    default double getEncoderTicksPerMillimeter() {
        return getEncoderTicksPerMeter() / 1000.0;
    }

    OdometryPodResolution GOBILDA_SWINGARM = ofTicksPerMeter(13262.91192);
    OdometryPodResolution GOBILDA_FOUR_BAR = ofTicksPerMeter(19894.36789);
}

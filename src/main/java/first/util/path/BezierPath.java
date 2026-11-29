package first.util.path;

import java.util.Objects;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/**
 * A cubic Bezier path in field coordinates with independently interpolated robot heading.
 * Arc length and projection are approximated by a fixed-resolution polyline.
 */
public final class BezierPath {
    public record Point(Translation2d position, Rotation2d heading, Translation2d tangent,
                        double curvature, double distance) {}

    private static final double EPSILON = 1e-9;
    private final Translation2d p0, p1, p2, p3;
    private final Rotation2d startHeading, endHeading;
    private final Translation2d[] points;
    private final double[] distances;

    public BezierPath(Pose2d start, Translation2d firstControl, Translation2d secondControl,
                      Pose2d end, int subdivisions) {
        Objects.requireNonNull(start, "start");
        Objects.requireNonNull(end, "end");
        p0 = start.getTranslation();
        p1 = Objects.requireNonNull(firstControl, "firstControl");
        p2 = Objects.requireNonNull(secondControl, "secondControl");
        p3 = end.getTranslation();
        startHeading = start.getRotation();
        endHeading = end.getRotation();
        if (subdivisions < 2 || subdivisions > 10000 || !finite(p0) || !finite(p1)
            || !finite(p2) || !finite(p3) || !Double.isFinite(startHeading.getRadians())
            || !Double.isFinite(endHeading.getRadians())) {
            throw new IllegalArgumentException("Invalid Bezier path or subdivision count");
        }
        points = new Translation2d[subdivisions + 1];
        distances = new double[subdivisions + 1];
        for (int i = 0; i <= subdivisions; i++) {
            double t = (double) i / subdivisions;
            points[i] = position(t);
            double tangentNorm = derivative(t).getNorm();
            if (!finite(points[i]) || !Double.isFinite(tangentNorm) || tangentNorm < EPSILON) {
                throw new IllegalArgumentException("Bezier path must have a finite, nonzero tangent");
            }
            if (i > 0) {
                double length = points[i].getDistance(points[i - 1]);
                if (!Double.isFinite(length) || length < EPSILON) {
                    throw new IllegalArgumentException("Bezier path has a degenerate segment");
                }
                distances[i] = distances[i - 1] + length;
                if (!Double.isFinite(distances[i])) {
                    throw new IllegalArgumentException("Bezier path length is not finite");
                }
            }
        }
    }

    public double length() {
        return distances[distances.length - 1];
    }

    /**
     * Projects onto the polyline inside a bounded arc-length window. Bounding the search prevents
     * jumping to distant branches at crossings; choose the window for expected loop displacement.
     */
    public Point project(Translation2d robot, double minDistance, double maxDistance) {
        if (!finite(robot) || !Double.isFinite(minDistance) || !Double.isFinite(maxDistance)
            || minDistance < 0 || maxDistance < minDistance || maxDistance > length()) {
            throw new IllegalArgumentException("Invalid projection position or window");
        }
        double bestDistance = minDistance;
        double bestSquared = Double.POSITIVE_INFINITY;
        for (int i = 0; i < points.length - 1; i++) {
            double from = distances[i], to = distances[i + 1];
            if (to < minDistance || from > maxDistance) continue;
            Translation2d delta = points[i + 1].minus(points[i]);
            Translation2d offset = robot.minus(points[i]);
            double fraction = (offset.getX() * delta.getX() + offset.getY() * delta.getY())
                / (delta.getNorm() * delta.getNorm());
            fraction = Math.clamp(fraction,
                Math.max(0, (minDistance - from) / (to - from)),
                Math.min(1, (maxDistance - from) / (to - from)));
            double dx = points[i].getX() + fraction * delta.getX() - robot.getX();
            double dy = points[i].getY() + fraction * delta.getY() - robot.getY();
            double squared = dx * dx + dy * dy;
            if (squared < bestSquared) {
                bestSquared = squared;
                bestDistance = from + fraction * (to - from);
            }
        }
        return atDistance(bestDistance);
    }

    public Point atDistance(double distance) {
        if (!Double.isFinite(distance) || distance < 0 || distance > length()) {
            throw new IllegalArgumentException("Distance must be on the path");
        }
        int i = 0;
        while (i < distances.length - 2 && distances[i + 1] < distance) i++;
        double fraction = (distance - distances[i]) / (distances[i + 1] - distances[i]);
        double t = (i + fraction) / (points.length - 1);
        Translation2d first = derivative(t);
        double norm = first.getNorm();
        if (!Double.isFinite(norm) || norm < EPSILON) {
            throw new IllegalStateException("Bezier path tangent is invalid");
        }
        Translation2d second = secondDerivative(t);
        double curvature = (first.getX() * second.getY() - first.getY() * second.getX())
            / (norm * norm * norm);
        if (!Double.isFinite(curvature)) throw new IllegalStateException("Bezier curvature is invalid");
        double heading = startHeading.getRadians() + MathUtil.angleModulus(
            endHeading.getRadians() - startHeading.getRadians()) * distance / length();
        return new Point(position(t), new Rotation2d(heading), first.div(norm), curvature, distance);
    }

    private Translation2d position(double t) {
        double u = 1 - t;
        return p0.times(u * u * u).plus(p1.times(3 * u * u * t))
            .plus(p2.times(3 * u * t * t)).plus(p3.times(t * t * t));
    }

    private Translation2d derivative(double t) {
        double u = 1 - t;
        return p1.minus(p0).times(3 * u * u).plus(p2.minus(p1).times(6 * u * t))
            .plus(p3.minus(p2).times(3 * t * t));
    }

    private Translation2d secondDerivative(double t) {
        return p2.minus(p1.times(2)).plus(p0).times(6 * (1 - t))
            .plus(p3.minus(p2.times(2)).plus(p1).times(6 * t));
    }

    private static boolean finite(Translation2d value) {
        return value != null && Double.isFinite(value.getX()) && Double.isFinite(value.getY());
    }
}

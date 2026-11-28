package first.robot.opmodes.utilities;

import java.util.function.LongSupplier;
import first.util.context.OpModeContext;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Tracks opmode time and loop timing. Registered automatically on every
 * {@link first.robot.opmodes.EnhancedOpMode} and runs before all other utilities, so values are
 * already updated for the current loop when other code reads them.
 *
 * <p>All times are in seconds. By default time comes from the robot's loop start time, so it is
 * stable for the whole loop.
 */
public class ClockUtility implements OpModeUtility {
    private static final double NANOS_PER_SECOND = 1e9;

    private LongSupplier timeSourceNanos;
    private double period;
    private double overrunFactor = 1.5;
    private double smoothing = 0.1;

    private long selectedNanos;
    private long nowNanos;
    private long startNanos;
    private long lastLoopNanos;
    private boolean running;
    private boolean started;

    private double dt;
    private double averageDt;
    private double minDt;
    private double maxDt;
    private long loopCount;
    private long measuredCount;
    private long overrunCount;

    /** Uses the robot's loop start time as the time source. */
    public ClockUtility() {}

    /** Uses a custom monotonic time source, in nanoseconds. */
    public ClockUtility(LongSupplier timeSourceNanos) {
        this.timeSourceNanos = timeSourceNanos;
    }

    @Override
    public void onRegister(OpModeContext context) {
        if (timeSourceNanos == null) {
            timeSourceNanos = context.robot()::getLoopStartTime;
        }
        period = context.period();
        selectedNanos = timeSourceNanos.getAsLong();
        nowNanos = selectedNanos;
        resetStatistics();
    }

    @Override
    public int priority() {
        return PRIORITY_FIRST;
    }

    @Override
    public void disabledPeriodic() {
        nowNanos = timeSourceNanos.getAsLong();
    }

    @Override
    public void start() {
        nowNanos = timeSourceNanos.getAsLong();
        startNanos = nowNanos;
        lastLoopNanos = nowNanos;
        loopCount = 0;
        running = true;
        started = true;
        resetStatistics();
    }

    @Override
    public void prePeriodic() {
        nowNanos = timeSourceNanos.getAsLong();
        loopCount++;
        if (loopCount == 1) {
            // No previous loop to measure against; assume the nominal period.
            dt = period;
        } else {
            dt = (nowNanos - lastLoopNanos) / NANOS_PER_SECOND;
            recordDt(dt);
        }
        lastLoopNanos = nowNanos;
    }

    @Override
    public void end() {
        nowNanos = timeSourceNanos.getAsLong();
        running = false;
    }

    @Override
    public void log(TelemetryTable table) {
        table.log("time", getTime());
        table.log("timeSinceSelected", getTimeSinceSelected());
        table.log("running", running);
        if (running) {
            table.log("dt", dt);
            table.log("averageDt", averageDt);
            table.log("maxDt", maxDt);
            table.log("frequency", getFrequency());
            table.log("loopCount", loopCount);
            table.log("overrunCount", overrunCount);
        }
    }

    private void recordDt(double measured) {
        measuredCount++;
        if (measuredCount == 1) {
            averageDt = measured;
            minDt = measured;
            maxDt = measured;
        } else {
            averageDt += smoothing * (measured - averageDt);
            minDt = Math.min(minDt, measured);
            maxDt = Math.max(maxDt, measured);
        }
        if (measured > period * overrunFactor) {
            overrunCount++;
        }
    }

    /** Clears dt statistics (average, min, max and overrun count). */
    public void resetStatistics() {
        measuredCount = 0;
        averageDt = period;
        minDt = 0;
        maxDt = 0;
        overrunCount = 0;
    }

    /** Seconds since the opmode was enabled. 0 before start; frozen after it ends. */
    public double getTime() {
        return started ? (nowNanos - startNanos) / NANOS_PER_SECOND : 0;
    }

    /** Seconds since the opmode was selected (constructed), including time spent disabled. */
    public double getTimeSinceSelected() {
        return (nowNanos - selectedNanos) / NANOS_PER_SECOND;
    }

    /** The current loop's timestamp, in seconds, in the monotonic time base. */
    public double getTimestamp() {
        return nowNanos / NANOS_PER_SECOND;
    }

    /** Whether at least {@code seconds} have passed since the opmode was enabled. */
    public boolean hasElapsed(double seconds) {
        return started && getTime() >= seconds;
    }

    /** Seconds since {@code timestamp}, which should come from {@link #getTimestamp()}. */
    public double since(double timestamp) {
        return getTimestamp() - timestamp;
    }

    /** Seconds between the start of the previous loop and this one. Equals the nominal period on the first loop. */
    public double getDt() {
        return dt;
    }

    /** Exponentially smoothed loop dt. Equals the nominal period until a loop has been measured. */
    public double getAverageDt() {
        return averageDt;
    }

    /** Smallest measured dt, or 0 if none measured yet. */
    public double getMinDt() {
        return minDt;
    }

    /** Largest measured dt, or 0 if none measured yet. */
    public double getMaxDt() {
        return maxDt;
    }

    /** Average loop rate in Hz. */
    public double getFrequency() {
        return averageDt > 0 ? 1.0 / averageDt : 0;
    }

    /** Number of enabled loops run so far, including the current one. */
    public long getLoopCount() {
        return loopCount;
    }

    /** Whether the current loop is the first enabled loop. */
    public boolean isFirstLoop() {
        return loopCount == 1;
    }

    /** Number of loops whose dt exceeded the period by the overrun factor. */
    public long getOverrunCount() {
        return overrunCount;
    }

    /** Whether the most recent loop overran. */
    public boolean isOverrunning() {
        return loopCount > 1 && dt > period * overrunFactor;
    }

    /** Nominal loop period in seconds. */
    public double getPeriod() {
        return period;
    }

    /** Whether the opmode is currently enabled and running. */
    public boolean isRunning() {
        return running;
    }

    /** Remaining match time from the driver station, in seconds (or -1 if unavailable). */
    public double getMatchTime() {
        return Timer.getMatchTime();
    }

    /** Sets how many periods long a loop must be to count as an overrun. Default 1.5. */
    public ClockUtility setOverrunFactor(double factor) {
        if (!(factor >= 1)) {
            throw new IllegalArgumentException("overrun factor must be >= 1, got " + factor);
        }
        overrunFactor = factor;
        return this;
    }

    /** Sets the weight of new samples in {@link #getAverageDt()}, in (0, 1]. Default 0.1. */
    public ClockUtility setSmoothing(double alpha) {
        if (!(alpha > 0 && alpha <= 1)) {
            throw new IllegalArgumentException("smoothing must be in (0, 1], got " + alpha);
        }
        smoothing = alpha;
        return this;
    }
}

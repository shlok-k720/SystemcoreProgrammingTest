package first.robot.opmodes.utilities;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import first.util.context.OpModeContext;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Measures how long each part of the opmode loop takes. Registered on every
 * {@link first.robot.opmodes.EnhancedOpMode} by default (as its {@code profiler} field), which drives
 * it: {@link #beginLoop()} and {@link #endLoop()} bracket each loop, and the opmode marks its own
 * stages and times each utility.
 *
 * <p>As a utility it resets its statistics when the opmode starts (dropping init-phase timings),
 * prints {@link #report()} when it ends, and logs under {@code Utilities/LoopProfiler}.
 *
 * <p>Two ways to add detail from opmode code:
 *
 * <ul>
 *   <li>{@link #mark(String)}: top-level stages. Each mark records the time since the previous mark
 *       (or the start of the loop), so marks partition the loop.
 *   <li>{@link #enterSection()}/{@link #leaveSection(String, long)}: nested drill-downs, timed
 *       independently and already counted inside some stage.
 * </ul>
 *
 * <pre>{@code
 * protected void loop() {
 *     readSensors();
 *     profiler.mark("read");
 *     long t = profiler.enterSection();
 *     solveKinematics();
 *     profiler.leaveSection("drive.kinematics", t);
 *     drivetrain.update();
 *     profiler.mark("drive");
 * }
 * }</pre>
 */
public final class LoopProfiler implements OpModeUtility {

    private static final int WINDOW = 20;
    private static final double NANOS_PER_MS = 1_000_000.0;
    /** The full report string is ~60 formats and cumulative, so it is only rebuilt this often. */
    private static final int REPORT_LOG_INTERVAL = 25;

    private final LinkedHashMap<String, Bucket> sections = new LinkedHashMap<>();
    private long markAnchorNs;
    private long loopStartNs;

    private long loops;
    private double loopTotalMs;
    private double loopMaxMs;
    private double lastLoopMs;
    private int logCounter;
    private String cachedReport = "";

    public boolean enabled = true;

    private String opModeName = "";

    @Override
    public void onRegister(OpModeContext context) {
        opModeName = context.opModeName();
    }

    @Override
    public int priority() {
        return PRIORITY_FIRST;
    }

    /** Drops init-phase timings so they don't skew the enabled-loop statistics. */
    @Override
    public void start() {
        reset();
    }

    @Override
    public void end() {
        if (loops > 0) {
            System.out.println("[" + opModeName + " LoopProfiler] " + report());
        }
    }

    /** Starts timing a loop. */
    public void beginLoop() {
        if (!enabled) return;
        loopStartNs = System.nanoTime();
        markAnchorNs = loopStartNs;
    }

    /** Finishes timing the loop started by {@link #beginLoop()}. */
    public void endLoop() {
        if (!enabled || loopStartNs == 0L) {
            return;
        }
        lastLoopMs = (System.nanoTime() - loopStartNs) / NANOS_PER_MS;
        loopStartNs = 0L;
        markAnchorNs = 0L;
        loops++;
        loopTotalMs += lastLoopMs;
        if (lastLoopMs > loopMaxMs) {
            loopMaxMs = lastLoopMs;
        }
    }

    /**
     * Publishes the last/average/max loop time, each section's recent average under
     * {@code sections/}, and a periodically refreshed {@link #report()} string.
     */
    @Override
    public void log(TelemetryTable table) {
        if (!enabled || loops == 0) {
            return;
        }
        table.log("loopMs", lastLoopMs);
        table.log("loopAvgMs", getLoopAvgMs());
        table.log("loopMaxMs", loopMaxMs);
        TelemetryTable sectionTable = table.getTable("sections");
        for (Map.Entry<String, Bucket> e : sections.entrySet()) {
            sectionTable.log(e.getKey(), e.getValue().avg());
        }
        if (logCounter++ % REPORT_LOG_INTERVAL == 0) {
            cachedReport = report();
        }
        table.log("report", cachedReport);
    }

    /** Records the time since the previous mark (or loop start) as a top-level stage. */
    public void mark(String section) {
        if (!enabled || markAnchorNs == 0L) return;
        long now = System.nanoTime();
        accumulate(section, (now - markAnchorNs) / NANOS_PER_MS, true);
        markAnchorNs = now;
    }

    /** Tokens are single-use — leaving twice with the same token double-counts the elapsed time. */
    public long enterSection() {
        return enabled ? System.nanoTime() : 0L;
    }

    public void leaveSection(String section, long startTokenNs) {
        if (!enabled || startTokenNs == 0L) return;
        accumulate(section, (System.nanoTime() - startTokenNs) / NANOS_PER_MS, false);
    }

    /** Sections with their recent (last {@value #WINDOW} samples) average in ms, slowest first. */
    public List<Map.Entry<String, Double>> snapshotSortedDesc() {
        List<Map.Entry<String, Double>> out = new ArrayList<>(sections.size());
        for (Map.Entry<String, Bucket> e : sections.entrySet()) {
            out.add(Map.entry(e.getKey(), e.getValue().avg()));
        }
        out.sort((a, b) -> Double.compare(b.getValue(), a.getValue()));
        return out;
    }

    public long getLoopCount() {
        return loops;
    }

    /** Average measured loop duration in ms, since the last reset. */
    public double getLoopAvgMs() {
        return loops == 0 ? 0 : loopTotalMs / loops;
    }

    /** Longest measured loop duration in ms, since the last reset. */
    public double getLoopMaxMs() {
        return loopMaxMs;
    }

    /** Duration of the most recently completed loop in ms. */
    public double getLastLoopMs() {
        return lastLoopMs;
    }

    /** {@link #report(long, double, double)} using this profiler's own loop measurements. */
    public String report() {
        return report(loops, getLoopAvgMs(), loopMaxMs);
    }

    /**
     * One compact, paste-friendly line. Header: loop count, whole-run loop avg/max, the sum of the
     * top-level stage marks, and {@code unprofiled} (loopAvg - sumMarks = time after the last mark,
     * should be ~0 since the opmode marks every stage). Then each section as {@code name=avg/peak/count}
     * sorted by avg desc; {@code *} flags nested drill-downs that are already counted inside a stage
     * — do not add them to the stage total.
     */
    public String report(long loops, double loopAvgMs, double loopMaxMs) {
        List<Map.Entry<String, Bucket>> entries = new ArrayList<>(sections.entrySet());
        double sumMarks = 0;
        for (Map.Entry<String, Bucket> e : entries) {
            if (e.getValue().partition) sumMarks += e.getValue().lifetimeAvg();
        }
        entries.sort((a, b) -> Double.compare(b.getValue().lifetimeAvg(), a.getValue().lifetimeAvg()));
        StringBuilder sb = new StringBuilder(700);
        sb.append("loops=").append(loops)
          .append(" loopAvg=").append(fmt("%.2f", loopAvgMs))
          .append(" loopMax=").append(fmt("%.1f", loopMaxMs))
          .append(" sumMarks=").append(fmt("%.2f", sumMarks))
          .append(" unprofiled=").append(fmt("%.2f", loopAvgMs - sumMarks)).append("ms ||");
        for (Map.Entry<String, Bucket> e : entries) {
            Bucket b = e.getValue();
            sb.append(' ').append(e.getKey()).append(b.partition ? "=" : "*=")
              .append(fmt("%.2f", b.lifetimeAvg())).append('/')
              .append(fmt("%.1f", b.peak)).append('/').append(b.count).append(';');
        }
        return sb.toString();
    }

    /** Clears all sections and loop statistics. */
    public void reset() {
        sections.clear();
        markAnchorNs = 0L;
        loopStartNs = 0L;
        loops = 0;
        loopTotalMs = 0;
        loopMaxMs = 0;
        lastLoopMs = 0;
        logCounter = 0;
        cachedReport = "";
    }

    private static String fmt(String format, double value) {
        return String.format(Locale.ROOT, format, value);
    }

    private void accumulate(String section, double ms, boolean partition) {
        Bucket b = sections.computeIfAbsent(section, k -> new Bucket());
        b.partition = partition;
        b.add(ms);
    }

    private static final class Bucket {
        final double[] window = new double[WINDOW];
        int idx = 0;
        int filled = 0;
        double sum = 0;
        // Lifetime (since reset) stats for the report; the window above drives the live view.
        long count = 0;
        double total = 0;
        double peak = 0;
        // True for a top-level stage (mark()); false for a nested drill-down (leaveSection()).
        boolean partition = false;

        void add(double v) {
            sum -= window[idx];
            window[idx] = v;
            sum += v;
            idx = (idx + 1) % WINDOW;
            if (filled < WINDOW) filled++;
            count++;
            total += v;
            if (v > peak) peak = v;
        }

        double avg() {
            return filled == 0 ? 0 : sum / filled;
        }

        double lifetimeAvg() {
            return count == 0 ? 0 : total / count;
        }
    }
}

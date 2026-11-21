package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems;

import static org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.ShotTableConstants.*;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.LiftConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.ShooterConstants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Distance to the goal (inches) -> lift position (ticks) and flywheel speed (ticks/s), read from
 * the rows in Constants.ShotTableConstants (DISTANCES_IN / LIFT_TICKS / FLYWHEEL_TPS). Nothing is
 * saved to or loaded from the Control Hub: the numbers live in the code.
 *
 * Between two rows the values are linearly interpolated; nearer than the first row or farther than
 * the last, the nearest row's values are used (it never guesses beyond the data). Outputs are
 * clamped to the lift's limits and the flywheel's top speed. With no rows it falls back to
 * ShooterConstants.FIXED_LIFT_TICKS / FIXED_FLYWHEEL_TPS.
 *
 * The Shot Tuner edits an in-memory copy while it runs and prints the finished rows as Java
 * (asJava()) to paste back into ShotTableConstants.
 */
public class ShotTable {
    public static class DataPoint {
        public final double distance, liftTicks, flywheelTps;

        public DataPoint(double distance, double liftTicks, double flywheelTps) {
            this.distance = distance;
            this.liftTicks = liftTicks;
            this.flywheelTps = flywheelTps;
        }
    }

    /** In the order they were added (the tuner's "undo" removes the last one). */
    private final List<DataPoint> points = new ArrayList<>();
    /** The same rows, nearest first. Rebuilt whenever the rows change. */
    private List<DataPoint> sorted = new ArrayList<>();

    /** A table holding the rows in Constants.ShotTableConstants. */
    public static ShotTable fromConstants() {
        ShotTable t = new ShotTable();
        int n = Math.min(DISTANCES_IN.length, Math.min(LIFT_TICKS.length, FLYWHEEL_TPS.length));
        for (int i = 0; i < n; i++) t.points.add(new DataPoint(DISTANCES_IN[i], LIFT_TICKS[i], FLYWHEEL_TPS[i]));
        t.resort();
        return t;
    }

    // ---- rows ------------------------------------------------------------------------------

    public int size() { return points.size(); }

    public DataPoint get(int i) { return points.get(i); }

    public void add(DataPoint p) {
        points.add(p);
        resort();
    }

    public void removeLast() {
        if (points.isEmpty()) return;
        points.remove(points.size() - 1);
        resort();
    }

    private void resort() {
        List<DataPoint> s = new ArrayList<>(points);
        Collections.sort(s, (a, b) -> Double.compare(a.distance, b.distance));
        sorted = s;
    }

    // ---- lookup ----------------------------------------------------------------------------

    public double liftTicks(double distance) {
        if (sorted.isEmpty()) return ShooterConstants.FIXED_LIFT_TICKS;
        return Range.clip(interpolate(distance, true), LiftConstants.LOWEST_TICKS, LiftConstants.HIGHEST_TICKS);
    }

    public double flywheelTps(double distance) {
        if (sorted.isEmpty()) return ShooterConstants.FIXED_FLYWHEEL_TPS;
        return Range.clip(interpolate(distance, false), 0, FlywheelConstants.MAX_TPS);
    }

    private double interpolate(double distance, boolean lift) {
        List<DataPoint> s = sorted; // local copy: the list is replaced, never edited in place
        DataPoint first = s.get(0), last = s.get(s.size() - 1);
        if (distance <= first.distance) return value(first, lift);
        if (distance >= last.distance) return value(last, lift);
        for (int i = 1; i < s.size(); i++) {
            DataPoint hi = s.get(i);
            if (distance <= hi.distance) {
                DataPoint lo = s.get(i - 1);
                double span = hi.distance - lo.distance;
                if (span < 1e-9) return value(hi, lift); // two rows at the same distance
                double t = (distance - lo.distance) / span;
                return value(lo, lift) + t * (value(hi, lift) - value(lo, lift));
            }
        }
        return value(last, lift);
    }

    private static double value(DataPoint p, boolean lift) {
        return lift ? p.liftTicks : p.flywheelTps;
    }

    // ---- output ----------------------------------------------------------------------------

    /** Java lines for Constants.ShotTableConstants, nearest distance first, to paste in. */
    public String asJava() {
        StringBuilder d = new StringBuilder(), l = new StringBuilder(), f = new StringBuilder();
        for (int i = 0; i < sorted.size(); i++) {
            DataPoint p = sorted.get(i);
            String sep = i > 0 ? ", " : "";
            d.append(sep).append(String.format(Locale.US, "%.1f", p.distance));
            l.append(sep).append(String.format(Locale.US, "%.0f", p.liftTicks));
            f.append(sep).append(String.format(Locale.US, "%.0f", p.flywheelTps));
        }
        return "DISTANCES_IN = {" + d + "};\n"
                + "LIFT_TICKS = {" + l + "};\n"
                + "FLYWHEEL_TPS = {" + f + "};";
    }
}
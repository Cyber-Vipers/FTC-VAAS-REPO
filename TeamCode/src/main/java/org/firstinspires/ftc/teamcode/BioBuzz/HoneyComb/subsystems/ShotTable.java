package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems;

import static org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.ShotTableConstants.*;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.LiftConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.FieldConstants;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Where the robot shoots from -> lift position (ticks) and flywheel speed (ticks/s), read from the
 * rows in Constants.ShotTableConstants. Each row is one recorded good shot:
 *
 *   X_IN, Y_IN        robot position on the field (inches)
 *   HEADING_DEG       robot heading when it shot (degrees, field frame)
 *   SHOT_ANGLE_DEG    field angle of the line from the robot to the goal (degrees): which side
 *                     of the goal it shot from
 *   DISTANCES_IN      distance robot -> goal (inches)
 *   LIFT_TICKS, FLYWHEEL_TPS   what made the shot go in
 *
 * Lookup is a weighted local linear regression. Every row gets a weight from how close it is to
 * the shot being asked about, in distance, shoot angle, aim offset (heading minus shoot angle: how
 * far off the goal line the robot points) and field position, each divided by its
 * ShotTableConstants *_SCALE. Then lift and flywheel are each fitted as a plane in (distance, shoot
 * angle, aim offset) through the weighted rows, and the plane's value at the asked shot is the
 * answer. RIDGE pulls the slopes toward flat, so with one or two rows (or rows that don't spread in
 * some direction) it falls back to a weighted average instead of guessing. The result never leaves
 * the range of values in the rows (it never guesses beyond the data), and is clamped to the lift's
 * limits and the flywheel's top speed. With no rows it uses ShooterConstants.FIXED_LIFT_TICKS /
 * FIXED_FLYWHEEL_TPS.
 *
 * Rows from before position/heading/angle were recorded (those arrays shorter than DISTANCES_IN)
 * still work: the missing parts are just left out of that row's weight and fit.
 *
 * The Shot Tuner edits an in-memory copy while it runs and prints the finished rows as Java
 * (asJava()) to paste back into ShotTableConstants.
 */
public class ShotTable {
    public static class DataPoint {
        /** Robot position (in), heading and shoot angle (radians). NaN = not recorded. */
        public final double x, y, heading, shotAngle;
        public final double distance, liftTicks, flywheelTps;

        public DataPoint(double x, double y, double heading, double shotAngle,
                         double distance, double liftTicks, double flywheelTps) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.shotAngle = shotAngle;
            this.distance = distance;
            this.liftTicks = liftTicks;
            this.flywheelTps = flywheelTps;
        }

        /** A row recorded from where the robot is now. */
        public static DataPoint at(Pose2D robot, FieldConstants.Alliance alliance, double liftTicks, double flywheelTps) {
            return new DataPoint(robot.x, robot.y, robot.h, shotAngle(robot, alliance),
                    FieldConstants.distanceToGoal(robot, alliance), liftTicks, flywheelTps);
        }

        /** Heading minus shoot angle: how far off the line to the goal the robot pointed. */
        public double aimOffset() {
            return Double.isNaN(heading) || Double.isNaN(shotAngle) ? Double.NaN : wrap(heading - shotAngle);
        }
    }

    /** Lift and flywheel for one shot. */
    public static class Shot {
        public final double liftTicks, flywheelTps;

        Shot(double liftTicks, double flywheelTps) {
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
        for (int i = 0; i < n; i++) {
            t.points.add(new DataPoint(
                    orNaN(X_IN, i), orNaN(Y_IN, i),
                    Math.toRadians(orNaN(HEADING_DEG, i)), Math.toRadians(orNaN(SHOT_ANGLE_DEG, i)),
                    DISTANCES_IN[i], LIFT_TICKS[i], FLYWHEEL_TPS[i]));
        }
        t.resort();
        return t;
    }

    private static double orNaN(double[] a, int i) {
        return a != null && i < a.length ? a[i] : Double.NaN;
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

    /** Field angle (radians) of the line from the robot to the goal it would shoot at. */
    public static double shotAngle(Pose2D robot, FieldConstants.Alliance alliance) {
        Pose2D goal = FieldConstants.goal(robot, alliance);
        return Math.atan2(goal.y - robot.y, goal.x - robot.x);
    }

    /**
     * Lift and flywheel for a shot from the robot's position, with the robot facing
     * {@code heading} (radians) when it fires: the aim target if it will turn to the goal, its
     * current heading if it won't.
     */
    public Shot lookup(Pose2D robot, double heading, FieldConstants.Alliance alliance) {
        return lookup(robot.x, robot.y, heading, shotAngle(robot, alliance),
                FieldConstants.distanceToGoal(robot, alliance));
    }

    /** Same as above, facing the robot's current heading (robot.h). */
    public Shot lookup(Pose2D robot, FieldConstants.Alliance alliance) {
        return lookup(robot, robot.h, alliance);
    }

    /** Distance only (heading, angle and position unknown): what the table did before. */
    public Shot lookup(double distance) {
        return lookup(Double.NaN, Double.NaN, Double.NaN, Double.NaN, distance);
    }

    public Shot lookup(double x, double y, double heading, double shotAngle, double distance) {
        List<DataPoint> s = sorted; // local copy: the list is replaced, never edited in place
        if (s.isEmpty()) return new Shot(ShooterConstants.FIXED_LIFT_TICKS, ShooterConstants.FIXED_FLYWHEEL_TPS);

        double aimOffset = Double.isNaN(heading) || Double.isNaN(shotAngle) ? Double.NaN : wrap(heading - shotAngle);
        double angleScale = Math.toRadians(ANGLE_SCALE_DEG), offsetScale = Math.toRadians(AIM_OFFSET_SCALE_DEG);
        int n = s.size();

        // Each row's differences from the asked shot, in scale units (0 when either side is unknown).
        double[][] f = new double[n][3];
        double[] logW = new double[n];
        double maxLogW = Double.NEGATIVE_INFINITY;
        int nearest = 0;
        for (int i = 0; i < n; i++) {
            DataPoint p = s.get(i);
            double dd = scaled(p.distance - distance, DISTANCE_SCALE_IN);
            double da = scaled(wrap(p.shotAngle - shotAngle), angleScale);
            double dh = scaled(wrap(p.aimOffset() - aimOffset), offsetScale);
            double dp = scaled(Math.hypot(p.x - x, p.y - y), POSITION_SCALE_IN);
            f[i][0] = dd;
            f[i][1] = da;
            f[i][2] = dh;
            logW[i] = -0.5 * (dd * dd + da * da + dh * dh + dp * dp);
            if (logW[i] > maxLogW) {
                maxLogW = logW[i];
                nearest = i;
            }
        }

        // Weighted least squares: value = b0 + b1*dd + b2*da + b3*dh, ridge on b1..b3. b0 is the answer.
        double[][] a = new double[4][4];
        double[] bl = new double[4], bf = new double[4];
        double liftMin = Double.MAX_VALUE, liftMax = -Double.MAX_VALUE;
        double speedMin = Double.MAX_VALUE, speedMax = -Double.MAX_VALUE;
        for (int i = 0; i < n; i++) {
            DataPoint p = s.get(i);
            double w = Math.exp(logW[i] - maxLogW); // nearest row weighs 1, so far-away asks don't underflow
            double[] r = {1, f[i][0], f[i][1], f[i][2]};
            for (int j = 0; j < 4; j++) {
                for (int k = 0; k < 4; k++) a[j][k] += w * r[j] * r[k];
                bl[j] += w * r[j] * p.liftTicks;
                bf[j] += w * r[j] * p.flywheelTps;
            }
            liftMin = Math.min(liftMin, p.liftTicks);
            liftMax = Math.max(liftMax, p.liftTicks);
            speedMin = Math.min(speedMin, p.flywheelTps);
            speedMax = Math.max(speedMax, p.flywheelTps);
        }
        for (int j = 1; j < 4; j++) a[j][j] += RIDGE;

        double lift = solveFirst(a, bl), speed = solveFirst(a, bf);
        if (Double.isNaN(lift) || Double.isNaN(speed)) { // only with RIDGE = 0: use the nearest row
            lift = s.get(nearest).liftTicks;
            speed = s.get(nearest).flywheelTps;
        }
        lift = Range.clip(Range.clip(lift, liftMin, liftMax), LiftConstants.LOWEST_TICKS, LiftConstants.HIGHEST_TICKS);
        speed = Range.clip(Range.clip(speed, speedMin, speedMax), 0, FlywheelConstants.MAX_TPS);
        return new Shot(lift, speed);
    }

    public double liftTicks(double distance) { return lookup(distance).liftTicks; }

    public double flywheelTps(double distance) { return lookup(distance).flywheelTps; }

    /** diff / scale, or 0 if either value was unknown (NaN) or the scale is off (<= 0). */
    private static double scaled(double diff, double scale) {
        return Double.isNaN(diff) || scale <= 0 ? 0 : diff / scale;
    }

    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    /** Solves a·x = b (4x4, Gaussian elimination with pivoting) and returns x[0]; NaN if singular. */
    private static double solveFirst(double[][] a0, double[] b0) {
        int n = b0.length;
        double[][] a = new double[n][];
        for (int i = 0; i < n; i++) a[i] = a0[i].clone();
        double[] b = b0.clone();
        for (int c = 0; c < n; c++) {
            int piv = c;
            for (int r = c + 1; r < n; r++) if (Math.abs(a[r][c]) > Math.abs(a[piv][c])) piv = r;
            if (Math.abs(a[piv][c]) < 1e-12) return Double.NaN;
            double[] tr = a[c]; a[c] = a[piv]; a[piv] = tr;
            double tb = b[c]; b[c] = b[piv]; b[piv] = tb;
            for (int r = c + 1; r < n; r++) {
                double m = a[r][c] / a[c][c];
                for (int k = c; k < n; k++) a[r][k] -= m * a[c][k];
                b[r] -= m * b[c];
            }
        }
        double[] x = new double[n];
        for (int r = n - 1; r >= 0; r--) {
            double sum = b[r];
            for (int k = r + 1; k < n; k++) sum -= a[r][k] * x[k];
            x[r] = sum / a[r][r];
        }
        return x[0];
    }

    // ---- output ----------------------------------------------------------------------------

    /** Java lines for Constants.ShotTableConstants, nearest distance first, to paste in. */
    public String asJava() {
        StringBuilder xs = new StringBuilder(), ys = new StringBuilder(), hs = new StringBuilder(),
                as = new StringBuilder(), d = new StringBuilder(), l = new StringBuilder(), f = new StringBuilder();
        for (int i = 0; i < sorted.size(); i++) {
            DataPoint p = sorted.get(i);
            String sep = i > 0 ? ", " : "";
            xs.append(sep).append(num(p.x, "%.1f"));
            ys.append(sep).append(num(p.y, "%.1f"));
            hs.append(sep).append(num(Math.toDegrees(p.heading), "%.1f"));
            as.append(sep).append(num(Math.toDegrees(p.shotAngle), "%.1f"));
            d.append(sep).append(String.format(Locale.US, "%.1f", p.distance));
            l.append(sep).append(String.format(Locale.US, "%.0f", p.liftTicks));
            f.append(sep).append(String.format(Locale.US, "%.0f", p.flywheelTps));
        }
        return "X_IN = {" + xs + "};\n"
                + "Y_IN = {" + ys + "};\n"
                + "HEADING_DEG = {" + hs + "};\n"
                + "SHOT_ANGLE_DEG = {" + as + "};\n"
                + "DISTANCES_IN = {" + d + "};\n"
                + "LIFT_TICKS = {" + l + "};\n"
                + "FLYWHEEL_TPS = {" + f + "};";
    }

    private static String num(double v, String fmt) {
        return Double.isNaN(v) ? "Double.NaN" : String.format(Locale.US, fmt, v);
    }
}

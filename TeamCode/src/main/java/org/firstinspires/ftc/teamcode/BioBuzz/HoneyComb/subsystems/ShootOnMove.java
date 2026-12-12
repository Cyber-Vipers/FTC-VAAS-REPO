package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems;

import static org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.ShootOnMoveConstants.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.FieldConstants;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;

/**
 * Shoot on the move: where to aim and what shot to take while the robot is driving.
 *
 * A ball leaves the shooter carrying the robot's velocity, so a shot aimed straight at the goal
 * drifts by velocity * flight time. Aiming at a "led goal" (goal - velocity * flight time) cancels
 * that. Flight time depends on the distance to the led goal, so it's refined a few times.
 * The robot's position is also predicted LATENCY_S ahead, for the time until the ball leaves.
 *
 * Call update() once per loop with the pose and Pinpoint velocity; then read the public fields.
 * With ShootOnMoveConstants.ENABLED off (or the robot slower than MIN_SPEED_IN_S) everything is
 * the plain standing-still shot at the real goal. All numbers are in Constants.ShootOnMoveConstants.
 */
public class ShootOnMove {
    /** Where the robot is predicted to be when the ball leaves (LATENCY_S ahead). */
    public Pose2D shootFrom = new Pose2D(0, 0, 0);
    /** The real goal and the led goal to aim at. */
    public Pose2D goal = new Pose2D(0, 0, 0), ledGoal = new Pose2D(0, 0, 0);
    /** shootFrom -> ledGoal: distance (in), field angle (rad), heading to aim (rad, with cope). */
    public double distance = 0, shotAngle = 0, aimHeading = 0;
    /** Smoothed field-frame velocity (in/s), ball flight time (s), how far the goal was led (in). */
    public double vx = 0, vy = 0, flightTime = 0, leadIn = 0;
    public boolean leading = false;

    public void update(Pose2D pose, double rawVx, double rawVy, FieldConstants.Alliance alliance, double cope) {
        // Field-frame velocity, smoothed.
        double fx = rawVx, fy = rawVy;
        if (VELOCITY_ROBOT_FRAME) {
            double c = Math.cos(pose.h), s = Math.sin(pose.h);
            fx = rawVx * c - rawVy * s;
            fy = rawVx * s + rawVy * c;
        }
        double a = Math.min(Math.max(VELOCITY_SMOOTHING, 0), 1);
        vx += a * (fx - vx);
        vy += a * (fy - vy);

        double speed = Math.hypot(vx, vy);
        leading = ENABLED && speed >= MIN_SPEED_IN_S;
        double lvx = leading ? vx : 0, lvy = leading ? vy : 0;

        shootFrom = new Pose2D(pose.x + lvx * LATENCY_S, pose.y + lvy * LATENCY_S, pose.h);
        goal = FieldConstants.goal(shootFrom, alliance);

        // led goal = goal - gain * v * t(distance to led goal), refined a few times.
        ledGoal = goal;
        flightTime = flightTime(shootFrom.distanceToPoint(goal));
        for (int i = 0; i < Math.max(1, ITERATIONS); i++) {
            double ox = -LEAD_GAIN * lvx * flightTime, oy = -LEAD_GAIN * lvy * flightTime;
            double len = Math.hypot(ox, oy);
            if (MAX_LEAD_IN > 0 && len > MAX_LEAD_IN) {
                ox *= MAX_LEAD_IN / len;
                oy *= MAX_LEAD_IN / len;
            }
            ledGoal = new Pose2D(goal.x + ox, goal.y + oy, 0);
            flightTime = flightTime(shootFrom.distanceToPoint(ledGoal));
        }

        leadIn = goal.distanceToPoint(ledGoal);
        distance = shootFrom.distanceToPoint(ledGoal);
        shotAngle = Math.atan2(ledGoal.y - shootFrom.y, ledGoal.x - shootFrom.x);
        aimHeading = FieldConstants.headingToPoint(shootFrom, ledGoal, alliance, cope);
    }

    private static double flightTime(double distanceIn) {
        return Math.max(0, TOF_BASE_S + TOF_PER_IN_S * distanceIn);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("SOTM", "%s  speed %.1f in/s  flight %.2f s  lead %.1f in",
                !ENABLED ? "off" : leading ? "leading" : "standing", Math.hypot(vx, vy), flightTime, leadIn);
        telemetry.addData("SOTM led goal", "x %.1f  y %.1f  (%.1f in, aim %.1f°)",
                ledGoal.x, ledGoal.y, distance, Math.toDegrees(aimHeading));
    }
}

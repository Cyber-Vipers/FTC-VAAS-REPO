package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.FieldConstants;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;

import java.util.Arrays;

public class Rect {
    public Pose2D pointA;
    public Pose2D pointB;
    public Pose2D pointC;
    public Pose2D pointD;

    public Rect(Pose2D a, Pose2D b, Pose2D c, Pose2D d) {
        Pose2D[] pts = {a, b, c, d};

        // Center of the four points
        final double cx = (a.x + b.x + c.x + d.x) / 4.0;
        final double cy = (a.y + b.y + c.y + d.y) / 4.0;

        // Sort by angle around the center -> corners end up in perimeter order
        Arrays.sort(pts, (p, q) -> Double.compare(
                Math.atan2(p.y - cy, p.x - cx),
                Math.atan2(q.y - cy, q.x - cx)));

        // Rotate the order so the original pointA stays first
        int start = 0;
        for (int i = 0; i < 4; i++) {
            if (pts[i] == a) {
                start = i;
                break;
            }
        }

        this.pointA = pts[start];
        this.pointB = pts[(start + 1) % 4];
        this.pointC = pts[(start + 2) % 4];
        this.pointD = pts[(start + 3) % 4];
    }

    public double getLength() {
        return pointB.distanceToPoint(pointC);
    }

    public double getWidth() {
        return pointA.distanceToPoint(pointB);
    }

    /**
     * Returns 0 if the point is outside the rect, otherwise a value in (0, 1]
     * that is larger the closer the point is to the center of the rect.
     */
    public double isInRect(Pose2D point) {
        // Edge vectors: u runs A->B (width), v runs B->C (length)
        double ux = pointB.x - pointA.x;
        double uy = pointB.y - pointA.y;
        double vx = pointC.x - pointB.x;
        double vy = pointC.y - pointB.y;

        // Point relative to A
        double dx = point.x - pointA.x;
        double dy = point.y - pointA.y;

        // Normalized coordinates along each edge: 0..1 means inside
        double s = (dx * ux + dy * uy) / (ux * ux + uy * uy);
        double t = (dx * vx + dy * vy) / (vx * vx + vy * vy);

        if (s < 0 || s > 1 || t < 0 || t > 1) {
            return 0; // outside
        }

        // 0 at the center, 1 at the edge
        double edgeness = Math.max(Math.abs(2 * s - 1), Math.abs(2 * t - 1));
        return 1 - edgeness;
    }

    /** Shifts the rect along the x axis. */
    public Rect offsetX(double dx) {
        pointA.x += dx;
        pointB.x += dx;
        pointC.x += dx;
        pointD.x += dx;
        return this;
    }

    /** Shifts the rect along the y axis. */
    public Rect offsetY(double dy) {
        pointA.y += dy;
        pointB.y += dy;
        pointC.y += dy;
        pointD.y += dy;
        return this;
    }

    /** Shifts the rect along both axes. */
    public Rect offset(double dx, double dy) {
        return offsetX(dx).offsetY(dy);
    }
}

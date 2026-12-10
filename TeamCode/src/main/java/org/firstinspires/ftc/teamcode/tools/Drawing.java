package org.firstinspires.ftc.teamcode.tools;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.neuronpathing.Spline;

import java.util.ArrayDeque;
import java.util.List;

import android.content.Context;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.neuronpathing.Spline;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Automatically draws a NeuronLocalizer's pose and trail on the Panels Field widget:
 *
 *     new Drawing(localizer);
 *
 * A background thread does the drawing until the OpMode stops. Create it in your
 * OpMode's init / runOpMode, after the localizer is calibrated and positioned.
 * While it runs, don't draw to the Panels field from anywhere else.
 *
 * Units are inches and radians. With the DEFAULT_FTC preset, (0, 0) is the field
 * center, +x is right and +y is up in the widget.
 */
public class Drawing {
    private static final double ROBOT_RADIUS = 9;   // inches
    private static final double LINE_WIDTH = 0.75;  // inches
    private static final double HISTORY_SPACING = 0.5; // inches between trail points
    private static final int HISTORY_LIMIT = 200;
    // Slightly longer than Panels' default 100 ms interval, so frames aren't discarded.
    private static final long PERIOD_MS = 110;

    private static final String NO_FILL = "transparent";
    private static final String ROBOT_COLOR = "#3F51B5";
    private static final String PATH_COLOR = "#4CAF50";
    private static final String TARGET_COLOR = "#FF9800";
    private static final String HISTORY_COLOR = "#9E9E9E";

    // The running instance, so it can be stopped when its OpMode ends.
    private static volatile Drawing active;

    private final FieldManager field = PanelsField.INSTANCE.getField();
    private final NeuronLocalizer localizer;
    private final ArrayDeque<Pose2D> history = new ArrayDeque<>(); // drawing thread only

    private volatile List<Pose2D> path = Collections.emptyList();
    private volatile Pose2D target;
    private volatile boolean running = true;

    /** Called by the FTC SDK when the app starts. You never call this yourself. */
    @OnCreateEventLoop
    public static void attachEventLoop(Context context, FtcEventLoop eventLoop) {
        eventLoop.getOpModeManager().registerListener(STOP_LISTENER);
    }

    private static final OpModeManagerNotifier.Notifications STOP_LISTENER =
            new OpModeManagerNotifier.Notifications() {
                @Override
                public void onOpModePreInit(OpMode opMode) {}

                @Override
                public void onOpModePreStart(OpMode opMode) {}

                @Override
                public void onOpModePostStop(OpMode opMode) {
                    Drawing drawing = active;
                    if (drawing != null) drawing.stop();

                }
            };

    public Drawing(NeuronLocalizer localizer) {
        this.localizer = localizer;

        Drawing previous = active;
        if (previous != null) previous.stop();
        active = this;
        field.setBackground(PanelsField.INSTANCE.getImages().getBIOBUZZ().getDARK());
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());

        Thread thread = new Thread(this::run, "NeuronDrawing");
        thread.setDaemon(true);
        thread.start();
    }

    /** Optional: also show a path. The localizer doesn't know about paths. */
    public void showPath(Spline spline) {
        target = null;
        path = spline == null
                ? Collections.<Pose2D>emptyList()
                : new ArrayList<>(spline.points);
    }

    /** Optional: show a goToPoint() target in place of any path. */
    public void showTarget(Pose2D pose) {
        path = Collections.emptyList();
        target = pose == null ? null : new Pose2D(pose.x, pose.y, pose.h);
    }

    /** Stops drawing. This happens automatically when the OpMode stops. */
    public void stop() {
        running = false;
    }

    private void run() {
        try {
            while (running) {
                // getPose() also updates the Pinpoint, so your code doesn't have to.
                Pose2D pose = localizer.getPose();
                if (!running) break;

                drawFrame(pose);
                Thread.sleep(PERIOD_MS);

            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (RuntimeException e) {
            // A drawing failure shouldn't crash the Robot Controller.
            RobotLog.ee("NeuronDrawing", e, "Drawing stopped");
        }
    }

    private void drawFrame(Pose2D pose) {
        List<Pose2D> currentPath = path;
        Pose2D currentTarget = target;

        if (!currentPath.isEmpty()) {
            field.setStyle(NO_FILL, PATH_COLOR, LINE_WIDTH);
            for (int i = 1; i < currentPath.size(); i++) {
                drawSegment(currentPath.get(i - 1), currentPath.get(i));
            }
            currentTarget = currentPath.get(currentPath.size() - 1);
        }
        if (currentTarget != null) {
            drawPose(currentTarget, 3, TARGET_COLOR);
        }

        if (isFinite(pose)) {
            recordPose(pose);
            drawHistory();
            drawPose(pose, ROBOT_RADIUS, ROBOT_COLOR);
        }

        field.update();
    }

    private void recordPose(Pose2D pose) {
        Pose2D last = history.peekLast();
        if (last != null && last.distanceToPoint(pose) < HISTORY_SPACING) return;

        history.addLast(pose);
        if (history.size() > HISTORY_LIMIT) {
            history.removeFirst();
        }
    }

    private void drawHistory() {
        field.setStyle(NO_FILL, HISTORY_COLOR, LINE_WIDTH / 2);
        Pose2D previous = null;
        for (Pose2D pose : history) {
            if (previous != null) {
                drawSegment(previous, pose);
            }
            previous = pose;
        }
    }

    private void drawPose(Pose2D pose, double radius, String color) {
        if (!isFinite(pose)) return;

        field.setStyle(NO_FILL, color, LINE_WIDTH);
        field.moveCursor(pose.x, pose.y);
        field.circle(radius);
        // The cursor is still at the center, so this draws the heading line.
        field.line(pose.x + radius * Math.cos(pose.h), pose.y + radius * Math.sin(pose.h));
    }

    private void drawSegment(Pose2D from, Pose2D to) {
        if (!isFinite(from) || !isFinite(to)) return;

        field.moveCursor(from.x, from.y);
        field.line(to.x, to.y);
    }

    private static boolean isFinite(Pose2D pose) {
        return pose != null && Double.isFinite(pose.x) && Double.isFinite(pose.y)
                && Double.isFinite(pose.h);
    }
}
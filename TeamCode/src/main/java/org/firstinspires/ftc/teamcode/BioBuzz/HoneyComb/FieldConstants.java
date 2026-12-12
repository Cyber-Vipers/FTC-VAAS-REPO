package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.neuronpathing.MathFunc;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.util.Rect;

import java.util.Arrays;

/**
 * Field positions, in the same coordinates NeuronLocalizer reports (inches, radians).
 *
 * Field frame: the Neuron Path Planner's, so auto poses go straight into odometry. Its origin is
 * NOT the field center: the center is at (FIELD_CENTER_X_IN, FIELD_CENTER_Y_IN). Every position
 * below (goals, reset spot, the CELL switch line) is measured from that center:
 *   +x  away from the audience (toward the "scoring" side of the HIVE)
 *   +y  toward the RED alliance wall
 *   heading 0 = facing +x, counter-clockwise positive
 * Red and blue mirror across the x axis (y -> -y, heading -> -heading).
 *
 * Goals: the HIVE Structure sits in the middle of the field (Competition Manual 9.6). It holds a
 * red HIVE on the red side and a blue HIVE on the blue side. Each HIVE has two CELLS about
 * 18.8 in apart, one toward the audience and one toward the scoring side, and tips so one CELL
 * faces up. With AUTO_CELL (the default) the robot aims at the CELL on its own half of the field.
 * HIVE_SIDE_IN is an estimate: measure the real position with the HoneyComb Goal Tuner.
 */
@Configurable
public class FieldConstants {
    public enum Alliance { RED, BLUE }
    public enum Cell { SCORING, AUDIENCE }

    /** Field center to the inside of a perimeter wall. */
    public static double HALF_FIELD_IN = 70.5;

    /** Where the middle of the field is in odometry (Path Planner) coordinates. */
    public static double FIELD_CENTER_X_IN = 71.5, FIELD_CENTER_Y_IN = 71.5;

    /** Each HIVE's pivot, from the field center: red at y = +HIVE_SIDE_IN, blue at -HIVE_SIDE_IN, both on x = 0. */
    public static double HIVE_SIDE_IN = 13.5;
    /** Each CELL's distance from its HIVE's pivot, toward the scoring side (+x) or audience side (-x). */
    public static double CELL_OFFSET_IN = 18.8 / 2;

    /**
     * true: aim at the CELL on the robot's half of the field (scoring CELL when x > 0, audience
     * CELL when x < 0), so nobody has to say which is up. false: aim at redUpCell / blueUpCell.
     */
    public static boolean AUTO_CELL = true;
    /** With AUTO_CELL, the robot must be this far past x = 0 before the target switches CELLs. */
    public static double CELL_SWITCH_BAND_IN = 3;
    public static Cell redUpCell = Cell.SCORING;
    public static Cell blueUpCell = Cell.SCORING;
    private static Cell redAutoCell = Cell.SCORING, blueAutoCell = Cell.SCORING;

    /**
     * Reset spot (Back button): the robot's center on the middle of the field
     * (FIELD_CENTER_X_IN, FIELD_CENTER_Y_IN), facing RESET_HEADING_DEG. Same for both alliances.
     */
    public static double RESET_HEADING_DEG = 90;

    /** Direction the shooter fires relative to the robot's front, in radians (Math.PI = out the back). */
    public static double SHOOTER_HEADING_OFFSET_RAD = 0;

    /**
     * Where Back puts odometry: the field center facing RESET_HEADING_DEG. (It used to be the
     * alliance's corner, so pressing Back with the robot at the center put the pose ~60 in off:
     * x never got back below the center line, the target stayed on the SCORING CELL, and the aim
     * was wrong everywhere.) The alliance only picks the goal, not the reset spot.
     */
    public static Pose2D cornerReset(Alliance alliance) {
        return new Pose2D(FIELD_CENTER_X_IN, FIELD_CENTER_Y_IN, Math.toRadians(RESET_HEADING_DEG));
    }

    public static Pose2D resetPose(Alliance alliance) {
        if (alliance == Alliance.RED) {
            return new Pose2D(9,9,Math.toRadians(RESET_HEADING_DEG));
        }
        return new Pose2D(135,135,Math.toRadians(-RESET_HEADING_DEG));
    }

    public static Pose2D resetPosetoFlower(Alliance alliance) {
        if (alliance == Alliance.RED) {
            return new Pose2D(62,135,Math.toRadians(-(90+ 90)));
        }
        return new Pose2D(81.5,9,Math.toRadians(90+90));
    }


    public static Pose2D bszReset() {
        return new Pose2D(134.84,9.16,Math.toRadians(90));
    }

    /** The CELL to shoot at from here (see AUTO_CELL). */
    public static Cell targetCell(Pose2D robot, Alliance alliance) {
        if (!AUTO_CELL) return alliance == Alliance.RED ? redUpCell : blueUpCell;
        Cell cell = alliance == Alliance.RED ? redAutoCell : blueAutoCell;
        double xFromCenter = robot.y - FIELD_CENTER_Y_IN;
        if (xFromCenter > CELL_SWITCH_BAND_IN) cell = Cell.SCORING;
        else if (xFromCenter < -CELL_SWITCH_BAND_IN) cell = Cell.AUDIENCE;
        if (alliance == Alliance.RED) redAutoCell = cell; else blueAutoCell = cell;
        return cell;
    }

    public static double RELOCALIZE_RED_X_IN = 9, RELOCALIZE_RED_Y_IN = 135;
    public static double RELOCALIZE_BLUE_X_IN = 9, RELOCALIZE_BLUE_Y_IN = 9;
    public static double RELOCALIZE_HEADING_DEG = -90;
    public static Pose2D relocalizePose(Alliance alliance) {
        double heading = Math.toRadians(RELOCALIZE_HEADING_DEG);
        return alliance == Alliance.RED
                ? new Pose2D(RELOCALIZE_RED_X_IN, RELOCALIZE_RED_Y_IN, heading)
                : new Pose2D(RELOCALIZE_BLUE_X_IN, RELOCALIZE_BLUE_Y_IN, -heading);
    }
    public static Pose2D cellPosition(Cell cell, Alliance alliance) {
        double x = cell == Cell.SCORING ? CELL_OFFSET_IN : -CELL_OFFSET_IN;
        double y = alliance == Alliance.RED ? HIVE_SIDE_IN : -HIVE_SIDE_IN;
        return new Pose2D(FIELD_CENTER_X_IN + x, FIELD_CENTER_Y_IN + y, 0);
//        return new Pose2D(x,y,0);
    }

    /** The goal to shoot at from here, field frame. */
    public static Pose2D goal(Pose2D robot, Alliance alliance) {
        return cellPosition(targetCell(robot, alliance), alliance);
    }

    /**
     * Use a goal position measured by the Goal Tuner until the app restarts. The field is
     * symmetric, so this sets HIVE_SIDE_IN / CELL_OFFSET_IN for both alliances.
     */
    public static void setGoal(Alliance alliance, Pose2D measured) {
        double x = measured.x - FIELD_CENTER_X_IN, y = measured.y - FIELD_CENTER_Y_IN;
        HIVE_SIDE_IN = Math.abs(y);
        CELL_OFFSET_IN = Math.abs(x);
        Cell up = x >= 0 ? Cell.SCORING : Cell.AUDIENCE;
        if (alliance == Alliance.RED) redUpCell = up; else blueUpCell = up;
    }

    /** Robot heading (radians) that points the shooter at the goal. */
    public static double headingToGoal(Pose2D robot, Alliance alliance) {
        Pose2D goal = goal(robot, alliance);
        return MathFunc.angleWrap(Math.atan2(goal.y - robot.y, goal.x - robot.x) - SHOOTER_HEADING_OFFSET_RAD);
    }


    public static double headingToGoal(Pose2D robot, Alliance alliance, double cope) {
        return headingToPoint(robot, goal(robot, alliance), alliance, cope);
    }

    /**
     * Robot heading (radians) that points the shooter at any point (e.g. shoot-on-the-move's
     * led goal), plus cope (degrees, flipped when shooting at the AUDIENCE cell).
     */
    public static double headingToPoint(Pose2D robot, Pose2D target, Alliance alliance, double cope) {
        if (targetCell(robot,alliance) == Cell.AUDIENCE) {
            cope *= -1;
        }
        return MathFunc.angleWrap(Math.atan2(target.y - robot.y, target.x - robot.x) - SHOOTER_HEADING_OFFSET_RAD) + Math.toRadians(cope);
    }

    /** Straight-line distance (inches) from the robot's center to the goal. */
    public static double distanceToGoal(Pose2D robot, Alliance alliance) {

        return robot.distanceToPoint(goal(robot, alliance));
    }

    public static Rect leftHiveSide = new Rect(new Pose2D(39.5,93,0),new Pose2D(55,93,0),new Pose2D(39.5,45,0),new Pose2D(55,45,0));
    public static Rect rightHiveSide = leftHiveSide.offset(46.5,0);



}

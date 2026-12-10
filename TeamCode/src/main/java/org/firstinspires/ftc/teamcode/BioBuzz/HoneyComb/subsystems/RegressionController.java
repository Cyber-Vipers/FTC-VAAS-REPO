package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems;

import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.FieldConstants;
import org.firstinspires.ftc.teamcode.SubsytemOrganizer.Subsystem;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;

import java.util.function.DoubleUnaryOperator;

/**
 * Sets the flywheel speed every loop from where the robot is.
 *
 * With a ShotTable (the usual way) the speed comes from the table's regression, which looks at the
 * robot's position, its heading, the shoot angle to the goal and the distance. With a plain
 * equation (the old way) only the distance to goalPos is used.
 */
public class RegressionController implements Subsystem {

    public Flywheel flywheel;
    public NeuronLocalizer localizer;
    /** Old way: speed = equation(distance). Null when a ShotTable is used. */
    public DoubleUnaryOperator equation;
    /** New way: speed from the table, using position + heading + shoot angle + distance. */
    public ShotTable table;
    public FieldConstants.Alliance alliance = FieldConstants.Alliance.RED;
    /** Heading (radians) the robot will fire at; NaN = use its current heading. */
    public double shotHeading = Double.NaN;
    private Pose2D goal;

    /** Flywheel speed from the shot table's regression (position, heading, shoot angle, distance). */
    public RegressionController(Flywheel flywheel, ShotTable table, NeuronLocalizer localizer,
                                FieldConstants.Alliance alliance) {
        this.flywheel = flywheel;
        this.table = table;
        this.localizer = localizer;
        this.alliance = alliance;
    }

    /** Old way: flywheel speed = equation(distance to goalPos). */
    public RegressionController(Flywheel flywheel, DoubleUnaryOperator equation, NeuronLocalizer localizer, Pose2D goalPos) {
        this.flywheel = flywheel;
        this.equation = equation;
        this.localizer = localizer;
        this.goal = goalPos;
    }

    @Override
    public void update() {
        Pose2D pose = localizer.getPose();
        double speed;
        if (table != null) {
            double heading = Double.isNaN(shotHeading) ? pose.h : shotHeading;
            speed = table.lookup(pose, heading, alliance).flywheelTps;
        } else {
            speed = equation.applyAsDouble(pose.distanceToPoint(goal));
        }
        flywheel.setSpeed((int) speed);
    }

    /** Old way only: the point the distance is measured to. */
    public void setGoalPos(Pose2D goal) {
        this.goal = goal;
    }
}

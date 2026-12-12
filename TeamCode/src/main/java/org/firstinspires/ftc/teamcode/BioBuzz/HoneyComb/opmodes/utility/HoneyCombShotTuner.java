package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.LiftConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.Constants.TeleOpConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.FieldConstants;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems.LiftShooter;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.neuronpathing.MathFunc;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.tools.Drawing;

import java.util.Locale;

/**
 * Builds the shot table: (position, heading, shoot angle, distance) -> (lift position, flywheel speed).
 *
 *   1. Put the robot on the reset spot and press Back to set odometry there.
 *   2. Drive somewhere and hold RB to face the goal.
 *   3. Adjust the lift (dpad up/down) and flywheel (dpad right/left) and fire with A until
 *      shots go in reliably. Left stick button jumps to what the table gives here.
 *   4. Press X to record (x, y, heading, shoot angle, distance, lift, speed). Do 4-6+ distances
 *      from nearest to farthest, and repeat from other sides of the goal (shoot angles).
 *   5. Press Start to print the table (also shown in the log). Copy the seven printed lines into
 *      Constants.ShotTableConstants and rebuild: nothing is saved on the Control Hub. The tuner
 *      starts from the rows already in Constants, so a session can add to them.
 *
 * gamepad1:
 *   sticks / LB      drive / slow
 *   RB (hold)        auto-aim at the goal
 *   dpad up/down     lift +/- LIFT_STEP ticks (hold Y for LIFT_FINE_STEP)
 *   dpad right/left  flywheel +/- SPEED_STEP ticks/s (hold Y for SPEED_FINE_STEP)
 *   A                fire right away, ready or not (the status shows where lift + flywheel were)
 *   X / B            record a point / delete the last one
 *   Start            print the table as Java to paste into Constants
 *   left stick btn   jump to the table's values for this spot and heading
 *   right stick btn  HAND MODE: lift and drivetrain go limp and the flywheel stops, so you can
 *                    push the lift to a position and the robot to a spot by hand; both keep
 *                    tracking, and X records there. Press again and the lift holds where you left
 *                    it; let the flywheel spin back up, then fire.
 *   LT (hold)        intake: flywheel spins in, transfer + intake pull in, lift stays put
 *   RT (hold)        stop the flywheel and transfer
 *   Back             reset odometry to the reset spot
 * During Init: X = blue, B = red. The rows already in Constants are loaded.
 */
@Utility(name = "HoneyComb Shot Tuner")
public class HoneyCombShotTuner extends LinearOpMode {
    public static int LIFT_STEP = 25, LIFT_FINE_STEP = 5, SPEED_STEP = 50, SPEED_FINE_STEP = 10;
    public static ShotTable table;
    Drawing drawing;
    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap, telemetry, gamepad1);
        NeuronLocalizer localizer = LiftShooter.createLocalizer(hardwareMap, telemetry);
        localizer.calibrate(true); // odometry starts at 0,0: press Back on the reset spot
        LiftShooter robot = new LiftShooter(hardwareMap, telemetry, drive, localizer);
        table = robot.shotTable;
        drawing = new Drawing(localizer);
        // Nothing moves on its own: the lift stays where it is (down) and the flywheel off until the
        // dpad or the left stick button (jump to the table's values) says otherwise.
        double liftTicks = Range.clip(robot.lift.getPosition(), LiftConstants.LOWEST_TICKS, LiftConstants.HIGHEST_TICKS);
        double speedTps = 0;
        boolean firing = false;
        double firedMs = 0;
        ElapsedTime feedTimer = new ElapsedTime();
        String status = table.size() + " table rows loaded from Constants. Left stick button = start from the table's values";

        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) robot.alliance = FieldConstants.Alliance.BLUE;
            if (gamepad1.bWasPressed()) robot.alliance = FieldConstants.Alliance.RED;
            telemetry.addLine("X = blue, B = red");
            telemetry.addData("alliance", robot.alliance);
            telemetry.addData("status", status);
            telemetry.update();
        }
        robot.intakeLift.moveDown();
        while (opModeIsActive()) {
            Pose2D pose = robot.beginLoop(); // bulk read + the one Pinpoint read

            // Read every press each loop: a *WasPressed() left unread fires later, when it's read.
            boolean firePressed = gamepad1.aWasPressed();
            boolean predictPressed = gamepad1.leftStickButtonWasPressed();
            boolean fine = gamepad1.y;
            if (gamepad1.dpadUpWasPressed()) liftTicks += fine ? LIFT_FINE_STEP : LIFT_STEP;
            if (gamepad1.dpadDownWasPressed()) liftTicks -= fine ? LIFT_FINE_STEP : LIFT_STEP;
            if (gamepad1.dpadRightWasPressed()) speedTps += fine ? SPEED_FINE_STEP : SPEED_STEP;
            if (gamepad1.dpadLeftWasPressed()) speedTps -= fine ? SPEED_FINE_STEP : SPEED_STEP;
            liftTicks = Range.clip(liftTicks, LiftConstants.LOWEST_TICKS, LiftConstants.HIGHEST_TICKS);
            speedTps = Range.clip(speedTps, 0, FlywheelConstants.MAX_TPS);

            if (gamepad1.backWasPressed()) {
                robot.pose = FieldConstants.bszReset();
                pose = FieldConstants.bszReset();
                status = "odometry reset to the " + robot.alliance + " reset spot";
            }
            if (gamepad1.rightStickButtonWasPressed()) {
                boolean limp = !robot.lift.isLimp();
                robot.lift.setLimp(limp);
                drive.setCoast(limp);
                status = limp ? "HAND MODE: push the lift and the robot by hand"
                        : String.format(Locale.US, "lift holding at %.0f, driving back on", robot.lift.getPosition());
            }
            boolean handMode = robot.lift.isLimp();
            double distance = FieldConstants.distanceToGoal(pose, robot.alliance);

            // ---- aim -------------------------------------------------------------------
            boolean aimed = false;
            if (!handMode && gamepad1.right_bumper) {
                aimed = robot.aim.update(pose, FieldConstants.headingToGoal(pose, robot.alliance));
            } else {
                robot.aim.stop();
            }

            // ---- lift ------------------------------------------------------------------
            if (handMode) {
                // The lift goes wherever it's pushed; record and fire use where it really is.
                liftTicks = Range.clip(robot.lift.getPosition(), LiftConstants.LOWEST_TICKS, LiftConstants.HIGHEST_TICKS);
            } else {
                if (predictPressed) {
                    ShotTable.Shot shot = table.lookup(pose, robot.alliance);
                    liftTicks = shot.liftTicks;
                    speedTps = shot.flywheelTps;
                    status = "jumped to the table's values for this spot and heading";
                }
                robot.lift.setTargetPosition((int) Math.round(liftTicks));
            }

            // ---- flywheel, transfer, intake ----------------------------------------------
            double feedDt = feedTimer.milliseconds();
            feedTimer.reset();
            if (gamepad1.left_trigger >= TeleOpConstants.TRIGGER_THRESHOLD) {
                firing = false;
                robot.flywheel.setTarget(-FlywheelConstants.INTAKE_TPS);
                robot.intake.setReverse();
                robot.intake.On();
                robot.liftTransfer.setReverse();
                robot.liftTransfer.On();
            } else if (gamepad1.right_trigger >= TeleOpConstants.TRIGGER_THRESHOLD) {
                firing = false;
                robot.flywheel.setTarget(0);
                robot.intake.Off();
                robot.liftTransfer.Off();
            } else if (handMode) {
                // Hands are on the robot: flywheel and feed off. Press R3 again (the lift holds where
                // you left it) and let the flywheel spin up before firing.
                firing = false;
                robot.flywheel.setTarget(0);
                robot.intake.Off();
                robot.liftTransfer.Off();
            } else {
                robot.flywheel.setTarget((int) Math.round(speedTps));
                if (firePressed && !firing) {
                    // Fires right away, on target or not; the status shows where the lift and the
                    // flywheel actually were, so a miss can be blamed on them not being there yet.
                    firing = true;
                    firedMs = 0;
                    status = String.format(Locale.US, "fired at lift %.0f (set %.0f), flywheel %.0f (set %.0f)%s",
                            robot.lift.getPosition(), liftTicks, robot.flywheel.getVelocity(), speedTps,
                            robot.lift.atTarget() && robot.flywheel.isUp2Speed() ? "" : "  -- NOT on target yet");
                }
                if (firing && firedMs > ShooterConstants.FIRE_TIME_MS) firing = false;
                boolean recovering = ShooterConstants.FIRE_RECOVER_TPS > 0
                        && robot.flywheel.getVelocity() < robot.flywheel.getTargetVelocity() - ShooterConstants.FIRE_RECOVER_TPS;
                if (!firing) {
                    robot.intake.Off();
                    robot.liftTransfer.Off();
                } else {
                    robot.intake.setReverse();
                    robot.intake.On();
                    robot.intakeLift.moveDown();
                    robot.liftTransfer.setForward();
                    if (recovering) {
                        robot.liftTransfer.Off();
                    } else {
                        robot.liftTransfer.On();
                        firedMs += feedDt;
                    }
                }
            }
            robot.updateHardware();
            drive.update();

            // ---- data ------------------------------------------------------------------
            if (gamepad1.xWasPressed()) {
                ShotTable.DataPoint p = ShotTable.DataPoint.at(pose, robot.alliance, liftTicks, speedTps);
                table.add(p);
                status = String.format(Locale.US,
                        "recorded #%d: (%.1f, %.1f) h %.1f° angle %.1f°, %.1f in, lift %.0f, flywheel %.0f",
                        table.size(), p.x, p.y, Math.toDegrees(p.heading), Math.toDegrees(p.shotAngle),
                        p.distance, liftTicks, speedTps);
            }
            if (gamepad1.bWasPressed() && table.size() > 0) {
                table.removeLast();
                status = "removed the last point, " + table.size() + " left";
            }
            if (gamepad1.startWasPressed()) {
                status = "table printed in the log: paste it into Constants.ShotTableConstants";
                telemetry.log().add("Paste into Constants.ShotTableConstants:");
                for (String line : table.asJava().split("\n")) telemetry.log().add(line);
            }

            // ---- telemetry -------------------------------------------------------------
            telemetry.addData("status", status);
            telemetry.addData("loop", "%.0f ms", robot.loopMs);
            telemetry.addData("alliance", robot.alliance);
            telemetry.addData("pose (in)", "x %.1f  y %.1f  h %.1f°%s", pose.x, pose.y, Math.toDegrees(pose.h),
                    handMode ? "  (pushing by hand)" : "");
            telemetry.addData("distance to goal (in)", "%.1f  (%s CELL)", distance,
                    FieldConstants.targetCell(pose, robot.alliance));
            telemetry.addData("aim", gamepad1.right_bumper && !handMode
                    ? String.format(Locale.US, "%s (%.1f°)", aimed ? "aimed" : "turning", robot.aim.errorDeg) : "hold RB");
            telemetry.addData("set", "lift %.0f, flywheel %.0f", liftTicks, speedTps);
            robot.lift.addTelemetry(telemetry);
            robot.flywheel.addTelemetry(telemetry);
            ShotTable.Shot here = table.lookup(pose, robot.alliance);
            telemetry.addData("shot angle", "%.1f°  (heading off goal line %.1f°)",
                    Math.toDegrees(ShotTable.shotAngle(pose, robot.alliance)),
                    Math.toDegrees(MathFunc.angleWrap(pose.h - ShotTable.shotAngle(pose, robot.alliance))));
            telemetry.addData("table gives here", "lift %.0f, flywheel %.0f", here.liftTicks, here.flywheelTps);
            telemetry.addData("rows", table.size());
            for (int i = Math.max(0, table.size() - 5); i < table.size(); i++) {
                ShotTable.DataPoint p = table.get(i);
                telemetry.addLine(String.format(Locale.US,
                        "  #%d  (%.0f,%.0f) h %.0f° ang %.0f°  %.1f in  lift %.0f  fly %.0f",
                        i + 1, p.x, p.y, Math.toDegrees(p.heading), Math.toDegrees(p.shotAngle),
                        p.distance, p.liftTicks, p.flywheelTps));
            }
            telemetry.addLine("RB aim | dpad lift/speed (Y fine) | A fire | X record | B undo | Start print | L3 table | R3 hand");
            telemetry.update();
        }
    }
}
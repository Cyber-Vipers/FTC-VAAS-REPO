package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems.Vision;


@Utility(name = "CamTest")
public class CamTest extends OpMode {
    Vision vision;
    @Override
    public void init() {
        vision = new Vision(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        vision.update();
    }
}

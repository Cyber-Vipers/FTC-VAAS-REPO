package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.SubsytemOrganizer.Subsystem;

@Configurable
public class FlowerMech implements Subsystem {

    public toggledServo flower1;
    public toggledServo flower2;
    public static double upPosition = 0.5;
    public static double downPosition = 0;
    public boolean isUp = false;
    @Override
    public void update() {

    }

    public FlowerMech (HardwareMap hwMap, Telemetry telemetry) {
        flower1 = new toggledServo(hwMap, telemetry,upPosition,downPosition,"flower1",true,true);
        flower2 = new toggledServo(hwMap, telemetry,upPosition,downPosition,"flower2",true,false);
    }

    public void moveUp() {
        flower1.moveUp();
        flower2.moveDown();
        isUp = true;
    }

    public void moveDown() {
        flower1.moveDown();
        flower2.moveUp();
        isUp = false;
    }

    public void toggle() {
        if (isUp) {
            moveDown();
        } else {
            moveUp();
        }
    }

}

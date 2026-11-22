package org.firstinspires.ftc.teamcode.tools;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;

@Utility(name = "MOVE_SERVO_TO_0")
public class MOVE_SERVO_TO_0 extends OpMode {

    public String servo_name = "indexLeft";
    public Servo servo;
    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, servo_name);
    }

    @Override
    public void loop() {
        servo.setPosition(0);
    }
}

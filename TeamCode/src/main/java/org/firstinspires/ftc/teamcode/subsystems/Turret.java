package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {
    private final Servo servo;
    private Vision vision;

    public Turret(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "turret");
        servo.setDirection(Servo.Direction.FORWARD);
    }

    public void setAngle(double targetAngle) {
        servo.setPosition(targetAngle *  2); // Figure out how to use Pedro Pathing to find angle
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {
    private final Servo hood;
    private Vision vision;

    public Turret(HardwareMap hardwareMap) {
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setDirection(Servo.Direction.FORWARD);
    }

    public void setHood(double target) {
        hood.setPosition(target); // Figure out how to use Pedro Pathing to find angle
    }
}

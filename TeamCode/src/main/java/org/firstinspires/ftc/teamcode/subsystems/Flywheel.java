package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {

    private final DcMotorEx shooter;

    public Flywheel(HardwareMap hardwareMap) {

        shooter = hardwareMap.get(DcMotorEx.class, "shooter1");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        stop();
    }

    public void setVelocity(double velocity) {
        shooter.setVelocity(-velocity);
    }

    public void stop() {
        setVelocity(0);
    }

    public double getVelocity() {
        return shooter.getVelocity();
    }
}

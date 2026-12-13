package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

@TeleOp
public class BareBonesTele extends OpMode
{
    private Follower follower;
    public double adjustment = 0;

    //Hood
    private Servo hood;

    private Flywheel flywheel;

    public double velocity = 975;

    private Intake intake;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        if (blackboard.get("pose") == null)
        {
            follower.setPose((Pose) blackboard.get("pose"));//new Pose(58.8, 8, Math.toRadians(90.0)));
        }
        else
        {
            new Pose(58.8, 8, Math.toRadians(90.0));
        }


        hood = hardwareMap.get(Servo.class, "hood");
        hood.setDirection(Servo.Direction.FORWARD);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheel = new Flywheel(hardwareMap);
        flywheel.stop();

        intake = new Intake(hardwareMap);
        intake.setPower(0);
    }

    @Override
    public void loop()
    {
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x /2,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);

        follower.update();

        hood.setPosition(0.12);

        shooterIntakeControls();
        telemetry.addData("Robot Position", follower.pose());
        telemetry.addData("Heading Deg", Math.toDegrees(follower.pose().heading()));
    }

    public void shooterIntakeControls()
    {
        if (gamepad1.left_trigger > 0.25)
        {
            intake.setPower(1);
        }
        else {
            intake.setPower(0);
        }

        if (gamepad1.right_bumper)
        {
            flywheel.setVelocity(velocity);
            if (gamepad1.right_trigger > 0.25)
            {
                intake.setPower(0.80);
            }
            else
            {
                intake.setPower(0);
            }
        }
        else if (gamepad1.left_bumper)
        {
            flywheel.setVelocity(-1500);
            intake.setPower(-1);
        }
        else
        {
            flywheel.setVelocity(0);
        }

        if (gamepad1.dpad_up)     adjustment += 50;
        if (gamepad1.dpad_down)     adjustment -= 50;
    }
}

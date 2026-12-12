package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

@TeleOp(name = "NoTurretTeleOp")
public class NoTurretTeleOp extends OpMode
{
    private Follower follower;

    //Turret
    private Servo turret;

    private final double goalCloseSideX = 58;
    private final double goalCloseSideY = 50.9;
    private final double goalFarSideX = 58;
    private final double goalFarSideY = 89.9;

    public double adjustment = 0;

    public boolean isCloseGoal = true;

    //Hood
    private Servo hood;
    private final double goalHeight = 55;
    private final double shooterHeight = 12;
    private final double minHoodAngle = 45; //flattest
    private final double maxHoodAngle = 75; //most vertical
    private final double minHoodPos = 0.0; //resting position
    private final double maxHoodPos = 0.35; //max servo rotation corresponds to flattest shot

    private Flywheel flywheel;

    public double velocity = 1050;

    private Intake intake;

    private Servo gate;

    // Lookup table: distance to goal (in) for hood position and flywheel velocity
    private final double[] tableDistance = {8, 12, 24, 36, 40}; // inches
    private final double[] tableVelocity = {700,  800, 925, 950, 1000}; //tps

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    private int lookupRow = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        //follower.setPose((Pose) blackboard.get("pose")); //length is 16 in, width is 12.4 in, the robots dimensions
        // Prevent null pointer exception
        blackboard.putIfAbsent("pose", new Pose(0,0,0));
        follower.setPose((Pose) blackboard.get("pose"));//new Pose(58.8, 8, Math.toRadians(90.0)));

        turret = hardwareMap.get(Servo.class, "turret");
        turret.setDirection(Servo.Direction.FORWARD);
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setDirection(Servo.Direction.FORWARD);
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setDirection(Servo.Direction.FORWARD);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turret.setPosition(0.5);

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
                -gamepad1.right_stick_x / 2,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        if (gamepad1.dpad_right) {
            isCloseGoal = true;

        } else if (gamepad1.dpad_left) {
            isCloseGoal = false;
        }

        track(isCloseGoal,false);
        optimalHoodControl(isCloseGoal);


        //hood.setPosition(0.12);

        shooterIntakeControls();
        telemetry.addData("Robot Position", follower.pose());
        telemetry.addData("Heading Deg", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Servo Angle", turret.getPosition());
    }

    public void shooterIntakeControls()
    {
        double distance;
        if (isCloseGoal) {
            double goalX = goalCloseSideX;
            double goalY = goalCloseSideY;
            distance = Math.sqrt(
                    Math.pow(goalY- follower.pose().y(), 2) +
                            Math.pow(goalX - follower.pose().x(), 2)
            );
        } else {
            double goalX = goalFarSideX;
            double goalY = goalFarSideY;
            distance = Math.sqrt(
                    Math.pow(goalY- follower.pose().y(), 2) +
                            Math.pow(goalX - follower.pose().x(), 2)
            );
        }
        if (gamepad1.left_trigger > 0.25)
        {
            intake.setPower(1);
            gate.setPosition(0.35);
        }
        else {
            intake.setPower(0);
            gate.setPosition(0.35);
        }
        if (gamepad1.right_bumper)
        {
            flywheel.setVelocity(lookup(distance,tableVelocity));
            if (gamepad1.right_trigger > 0.25)
            {
                intake.setPower(0.85);
                gate.setPosition(0);
            }
            else
            {
                intake.setPower(0);
                gate.setPosition(0.35);
            }
        }
        else
        {
            flywheel.setVelocity(0);
            gate.setPosition(0.35);
        }

        if (gamepad1.left_bumper)
        {
            intake.setPower(-0.8);
            gate.setPosition(0);
            flywheel.setVelocity(-1000);
        }

        /*
        if (gamepad1.dpad_up && !lastDpadUp)     adjustment += 50;
        if (gamepad1.dpad_down && !lastDpadDown) adjustment -= 50;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
         */

        if (gamepad1.dpad_up && !lastDpadUp)     adjustment += 50;
        if (gamepad1.dpad_down && !lastDpadDown) adjustment -= 50;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
    }

    public double angle(boolean isClose, boolean SOTM)
    {
        double posX = follower.pose().x();
        double posY = follower.pose().y();
        double goalX;
        double goalY;
        if (isClose) {
            goalX = goalCloseSideX;
            goalY = goalCloseSideY;
        }
        else {
            goalX = goalFarSideX;
            goalY = goalFarSideY;
        }

        if (!SOTM)
            return Math.atan2(goalY-posY, goalX-posX);
        else
            return Math.atan2((goalY - follower.velocity().vy) - posY, (goalX - follower.velocity().vx) - posX);
    }

    public void track(boolean isClose, boolean SOTM)
    {
        /*
        double unwrappedAngle = Math.toDegrees(angle(isClose, SOTM) - follower.pose().heading()); //to correct for heading offset
        double targetAngle = Range.clip(unwrappedAngle, -355/2.0, 355/2.0);  //wrap turret angle then clamps it turret limits
        double cmd = (targetAngle*2)/(355); //angle is multiplied by two to translate to servo limits, +177.5 so forward = servo middle
        cmd = Range.clip(cmd, 0, 1);  // replace 0, 1 with measured safe limits
        */

        if (gamepad1.y)
        {
            double targetAngle = angle(isClose, SOTM); //to correct for heading offset
            follower.hold(new Pose(follower.pose().x(),follower.pose().y(), targetAngle));
        }
        /*
        double unwrappedAngle = Math.toDegrees(angle(isClose, SOTM) - follower.pose().heading());
        double targetAngle = Range.clip(AngleUnit.normalizeDegrees(unwrappedAngle), 0, 355/2.0);  //wrap turret angle then clamps it turret limits
        double cmd = (targetAngle*2)/(355); //angle is multiplied by two to translate to servo limits
        cmd = Range.clip(cmd, 0, 1);
        turret.setPosition(cmd);
        */
        telemetry.addData("x", "%.1f", follower.pose().x());
        telemetry.addData("y", "%.1f", follower.pose().y());
        telemetry.addData("heading", "%.1f", Math.toDegrees(follower.pose().heading()));
    }

    public double optimalHoodAngle(double d, double h)
    {
        double lineToGoal = Math.sqrt((d * d) + (h * h));

        double rise = h + lineToGoal;
        double run = d;

        double angle = Math.atan2(rise, run);

        return angle;
    }

    public void optimalHoodControl(boolean isClose)
    {
        double goalX;
        double goalY;
        if (isClose) {
            goalX = goalCloseSideX;
            goalY = goalCloseSideY;
        }
        else {
            goalX = goalFarSideX;
            goalY = goalFarSideY;
        }

        double d = Math.hypot(goalX - follower.pose().x(), goalY - follower.pose().y());

        //Theoretical derivation
        double h = goalHeight - shooterHeight;

        double launchDeg = Math.toDegrees(optimalHoodAngle(d, h));
        launchDeg = Range.clip(launchDeg, minHoodAngle, maxHoodAngle);

        double angleCmd = Range.scale(90-launchDeg, 15,45, minHoodPos, maxHoodPos);
        hood.setPosition(angleCmd);


        //look up
        //double angleCmd = lookup(d, tableHood);
        velocity = lookup(d, tableVelocity) + adjustment;
        //hood.setPosition(testHood);

        //telemetry.addData("hoodCmd", "%.3f", testHood);

        telemetry.addData("distance", "%.1f", d);

        //telemetry.addData("launchDeg", "%.1f", launchDeg);
        telemetry.addData("velocity", "%.0f", velocity);

        telemetry.addData("hoodCmd", "%.3f", angleCmd);

        telemetry.addData("between rows", "%d and %d (%.0f in to %.0f in)",
                lookupRow, lookupRow + 1, tableDistance[lookupRow], tableDistance[lookupRow + 1]);
        telemetry.addData("adjustment", "%.0f", adjustment);
    }

    public double lookup(double distance, double[] outputs)
    {
        // stay inside the table
        distance = Range.clip(distance, tableDistance[0], tableDistance[tableDistance.length - 1]);

        // find the two rows the distance falls between, then scale between them
        for (int i = 0; i < tableDistance.length - 1; i++)
        {
            if (distance <= tableDistance[i + 1])
            {
                lookupRow = i;
                return Range.scale(distance, tableDistance[i], tableDistance[i + 1], outputs[i], outputs[i + 1]);
            }
        }
        return outputs[outputs.length - 1];
    }

}

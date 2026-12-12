package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "AidenTele", group = "Main")
public class AidenTele extends LinearOpMode {

    // ---------------- Tunable constants ----------------

    // Shooter: goBILDA 5000 series 6000 rpm (1:1), 28 encoder ticks per rev
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double SHOOTER_TARGET_RPM    = 3000.0;

    // Intake: goBILDA 1150 rpm Yellow Jacket (5.2:1), 145.1 ticks per output rev
    static final double INTAKE_TICKS_PER_REV  = 145.1;
    static final double INTAKE_TARGET_RPM     = 1000.0;

    // Hood servo positions
    static final double HOOD_SHOOT  = 0.0;
    static final double HOOD_FERRY  = 0.35;

    // Gate servo positions (swap these if the gate opens the wrong way)
    static final double GATE_CLOSED = 0.0;
    static final double GATE_OPEN   = 0.4;

    // Turret servo
    static final double TURRET_CENTER = 0.5;
    static final double TURRET_MIN    = 0.0;
    static final double TURRET_MAX    = 1.0;
    static final double TURRET_SPEED  = 0.5;   // servo position units per second

    static final double TRIGGER_THRESHOLD = 0.2;

    // ---------------- Hardware ----------------

    DcMotor fl, fr, bl, br;
    DcMotorEx shooter, intake;
    Servo turret, hood, gate;

    double turretPos = TURRET_CENTER;
    double hoodPos   = HOOD_SHOOT;

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            drive();
            intakeAndGate();
            shooterControl();
            hoodControl();
            turretControl(dt);

            showTelemetry();
        }
    }

    // ---------------- Setup ----------------

    void initHardware() {
        fl = hardwareMap.get(DcMotor.class, "FL");
        fr = hardwareMap.get(DcMotor.class, "FR");
        bl = hardwareMap.get(DcMotor.class, "BL");
        br = hardwareMap.get(DcMotor.class, "BR");

        // Typical goBILDA mecanum: reverse the left side. Flip if driving is backwards.
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        turret = hardwareMap.get(Servo.class, "turret");
        hood   = hardwareMap.get(Servo.class, "hood");
        gate   = hardwareMap.get(Servo.class, "gate");

        turret.setPosition(turretPos);
        hood.setPosition(hoodPos);
        gate.setPosition(GATE_CLOSED);
    }

    // ---------------- Subsystems ----------------

    // Right stick = translation, left stick = rotation
    void drive() {
        double y  = -gamepad1.right_stick_y;   // forward
        double x  =  gamepad1.right_stick_x;   // strafe
        double rx =  gamepad1.left_stick_x;    // turn

        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        fl.setPower((y + x + rx) / denom);
        bl.setPower((y - x + rx) / denom);
        fr.setPower((y - x - rx) / denom);
        br.setPower((y + x - rx) / denom);
    }

    // Left trigger  = intake, gate closed
    // Right trigger = intake, gate open (feeds shooter)
    void intakeAndGate() {
        boolean intaking = gamepad1.left_trigger  > TRIGGER_THRESHOLD;
        boolean feeding  = gamepad1.right_trigger > TRIGGER_THRESHOLD;

        if (feeding) {
            gate.setPosition(GATE_OPEN);
            intake.setVelocity(rpmToTicks(INTAKE_TARGET_RPM, INTAKE_TICKS_PER_REV));
        } else if (intaking) {
            gate.setPosition(GATE_CLOSED);
            intake.setVelocity(rpmToTicks(INTAKE_TARGET_RPM, INTAKE_TICKS_PER_REV));
        } else {
            gate.setPosition(GATE_CLOSED);
            intake.setPower(0);
        }
    }

    // Hold right bumper to rev
    void shooterControl() {
        if (gamepad1.right_bumper) {
            shooter.setVelocity(rpmToTicks(SHOOTER_TARGET_RPM, SHOOTER_TICKS_PER_REV));
        } else {
            shooter.setPower(0);   // coast down instead of braking the flywheel
        }
    }

    // Dpad up = ferry angle, dpad down = shooting angle
    void hoodControl() {
        if (gamepad1.dpad_up) {
            hoodPos = HOOD_FERRY;
        } else if (gamepad1.dpad_down) {
            hoodPos = HOOD_SHOOT;
        }
        hood.setPosition(hoodPos);
    }

    // Dpad left/right = turret traverse (rate based, so it is smooth regardless of loop time)
    void turretControl(double dt) {
        if (gamepad1.dpad_left) {
            turretPos -= TURRET_SPEED * dt;
        } else if (gamepad1.dpad_right) {
            turretPos += TURRET_SPEED * dt;
        }
        turretPos = Range.clip(turretPos, TURRET_MIN, TURRET_MAX);
        turret.setPosition(turretPos);
    }

    // ---------------- Helpers ----------------

    double rpmToTicks(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    void showTelemetry() {
        double shooterRpm = shooter.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        double intakeRpm  = intake.getVelocity()  * 60.0 / INTAKE_TICKS_PER_REV;

        telemetry.addData("Shooter RPM", "%.0f / %.0f", shooterRpm, SHOOTER_TARGET_RPM);
        telemetry.addData("Intake RPM", "%.0f", intakeRpm);
        telemetry.addData("Turret", "%.3f", turretPos);
        telemetry.addData("Hood", "%.2f", hoodPos);
        telemetry.addData("Gate", "%.2f", gate.getPosition());
        telemetry.update();
    }
}
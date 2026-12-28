package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;

@TeleOp(name = "IntakeTeleOp")
public class IntakeTeleOp extends OpMode {

    /* ---------------- HARDWARE ---------------- */
    DcMotor FrontLeftWheel, FrontRightWheel, BackLeftWheel, BackRightWheel;
    DcMotor IntakeMotor, FeedingMotor;
    DcMotorEx turretMotor;      // spins the turret; encoder zero = turret facing the start (set at INIT)
    int turretMoveDir = 0;      // +1 / -1 while the right stick is held (flips at a limit), 0 when released
    FlowerRamp ramp;            // two flower ramp servos (rampServo + rampServo2, mirrored)

    /* Names, powers and TURN_SCALE are in RobotConfig.java. */

    /* ---------------- STATE ---------------- */
    boolean intakeOn = false;
    boolean intakeToggleReady = true;

    /* ---------------- INIT ---------------- */
    @Override
    public void init() {
        FrontLeftWheel  = hardwareMap.dcMotor.get(FRONT_LEFT_NAME);
        FrontRightWheel = hardwareMap.dcMotor.get(FRONT_RIGHT_NAME);
        BackLeftWheel   = hardwareMap.dcMotor.get(BACK_LEFT_NAME);
        BackRightWheel  = hardwareMap.dcMotor.get(BACK_RIGHT_NAME);

        IntakeMotor  = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);
        FeedingMotor = hardwareMap.dcMotor.get(FEEDING_MOTOR_NAME);

        turretMotor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turretMotor.setDirection(TURRET_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setPower(0);

        ramp = new FlowerRamp(hardwareMap); // nothing moves during INIT; the first update() (at START) sends it all the way up

        BackLeftWheel.setDirection(DcMotor.Direction.REVERSE);
        FrontLeftWheel.setDirection(DcMotor.Direction.REVERSE);

        FrontLeftWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRightWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeftWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRightWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        IntakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        FeedingMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FeedingMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FeedingMotor.setPower(0);

        stopIntake();

        telemetry.addLine("Initialized. B toggles intake, hold right trigger to feed, hold left trigger to lower the flower ramp.");
        telemetry.update();
    }

    /* ---------------- LOOP ---------------- */
    @Override
    public void loop() {

        /* -------- MECANUM DRIVE (gamepad1) -------- */
        double y  = -gamepad1.left_stick_y;
        double x  =  gamepad1.left_stick_x;
        double rx =  gamepad1.right_stick_x * TURN_SCALE;

        double den = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(rx));

        FrontLeftWheel.setPower((y + x + rx) / den);
        FrontRightWheel.setPower((y - x - rx) / den);
        BackLeftWheel.setPower((y - x + rx) / den);
        BackRightWheel.setPower((y + x - rx) / den);

        /* -------- INTAKE TOGGLE (gamepad2 B) -------- */
        if (!gamepad2.b) intakeToggleReady = true;

        if (gamepad2.b && intakeToggleReady) {
            intakeOn = !intakeOn;
            intakeToggleReady = false;
        }

        if (intakeOn) runIntake();
        else          stopIntake();

        /* -------- FEED (gamepad2 right trigger, hold) -------- */
        FeedingMotor.setPower(gamepad2.right_trigger > 0.5 ? FEED_POWER : 0);

        /* -------- FLOWER RAMP (gamepad2 left trigger: hold = down, let go = up) -------- */
        if (gamepad2.left_trigger > FlowerRamp.TRIGGER) ramp.lower(); else ramp.raise();
        ramp.update();

        /* -------- TURRET (gamepad2 right stick X) -------- */
        double turretDeg = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        double stickX = gamepad2.right_stick_x;
        if (Math.abs(stickX) < TURRET_STICK_DEADZONE) {
            turretMoveDir = 0;
        } else {
            if (turretMoveDir == 0) turretMoveDir = stickX > 0 ? 1 : -1;
            // Past the limit in the direction it is moving: spin the other way instead.
            if (turretMoveDir > 0 && turretDeg >= TURRET_MAX_DEG) turretMoveDir = -1;
            else if (turretMoveDir < 0 && turretDeg <= -TURRET_MAX_DEG) turretMoveDir = 1;
        }
        turretMotor.setPower(turretMoveDir * TURRET_MOTOR_POWER);

        telemetry.addData("Intake", intakeOn ? "RUNNING" : "STOPPED");
        telemetry.addData("Ramp", ramp.status());
        telemetry.addData("Turret", "%.0f deg from start (limit +/-%.0f)", turretDeg, TURRET_MAX_DEG);
        telemetry.update();
    }

    /* ---------------- HELPERS ---------------- */
    private void runIntake() {
        IntakeMotor.setPower(INTAKE_MOTOR_POWER);
    }

    private void stopIntake() {
        IntakeMotor.setPower(0);
    }

    @Override
    public void stop() {
        stopIntake();
        FeedingMotor.setPower(0);
        turretMotor.setPower(0);
        FrontLeftWheel.setPower(0);
        FrontRightWheel.setPower(0);
        BackLeftWheel.setPower(0);
        BackRightWheel.setPower(0);
    }
}

package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import org.firstinspires.ftc.teamcode.subsystems.BallSensors;
import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;

@TeleOp(name = "IntakeTeleOp")
public class IntakeTeleOp extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds; green = full, red = X held
    private BallSensors balls;   // top and bottom color sensors

    /* ---------------- HARDWARE ---------------- */
    DcMotor FrontLeftWheel, FrontRightWheel, BackLeftWheel, BackRightWheel;
    DcMotor IntakeMotor;
    Servo blockerServo;
    DcMotorEx turretMotor;      // spins the turret; encoder zero = turret facing the start (set at INIT)
    final TurretGuard guard = new TurretGuard();
    FlowerRamp ramp;            // two flower ramp servos (rampServo + rampServo2, mirrored)

    /* Names, powers and TURN_SCALE are in RobotConfig.java. */

    /* ---------------- STATE ---------------- */
    boolean intakeOn = false;
    boolean intakeToggleReady = true;

    /* ---------------- INIT ---------------- */
    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        balls = new BallSensors(hardwareMap);
        FrontLeftWheel  = hardwareMap.dcMotor.get(FRONT_LEFT_NAME);
        FrontRightWheel = hardwareMap.dcMotor.get(FRONT_RIGHT_NAME);
        BackLeftWheel   = hardwareMap.dcMotor.get(BACK_LEFT_NAME);
        BackRightWheel  = hardwareMap.dcMotor.get(BACK_RIGHT_NAME);

        IntakeMotor  = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);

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

        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);

        stopIntake();

        telemetry.addLine("Initialized. B toggles intake, hold right trigger to shoot, hold left trigger to lower the flower ramp.");
        telemetry.update();
    }

    /* ---------------- LOOP ---------------- */
    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();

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

        /* -------- SHOOT (gamepad2 right trigger, hold): blocker opens and the intake runs -------- */
        boolean feeding = gamepad2.right_trigger > 0.5;
        boolean reverse = gamepad2.x; // unjam: intake backwards while held
        blockerServo.setPosition(feeding && !reverse ? BLOCKER_OPEN_POS : BLOCKER_CLOSED_POS);
        balls.update();
        boolean full = balls.isFull();
        // Full stops the intake even if B turned it on. The trigger still runs it, because the same motor feeds shots.
        boolean intaking = !reverse && (feeding || (intakeOn && !full));
        if (reverse) IntakeMotor.setPower(-INTAKE_MOTOR_POWER); else if (intaking) runIntake(); else stopIntake();
        if (reverse) rgbLight.hold(RGB_RED); else if (full) rgbLight.hold(RGB_GREEN); else rgbLight.release();
        rgbLight.update();

        /* -------- FLOWER RAMP (gamepad2 left trigger: hold = down, let go = up) -------- */
        if (gamepad2.left_trigger > FlowerRamp.TRIGGER) ramp.lower(); else ramp.raise();
        ramp.update();

        /* -------- TURRET (gamepad2 right stick X) -------- */
        double turretDeg = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        double stickX = gamepad2.right_stick_x;
        double power = Math.abs(stickX) < TURRET_STICK_DEADZONE ? 0 : Math.signum(stickX) * TURRET_MOTOR_POWER;
        power = guard.limit(power, turretDeg, turretMotor.getCurrentPosition(), getRuntime()); // stops at a limit or if the encoder is not counting
        turretMotor.setPower(power);

        telemetry.addData("Intake", reverse ? "REVERSE" : intaking ? "RUNNING" : full && intakeOn ? "STOPPED (full)" : "STOPPED");
        balls.addTelemetry(telemetry);
        telemetry.addData("Ramp", ramp.status());
        telemetry.addData("Turret", "%.0f deg from start (limits %.0f left, %.0f right) %s", turretDeg, TURRET_MAX_LEFT_DEG, TURRET_MAX_RIGHT_DEG,
                guard.encoderDead ? TurretGuard.DEAD_MESSAGE : "");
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
        blockerServo.setPosition(BLOCKER_CLOSED_POS);
        turretMotor.setPower(0);
        FrontLeftWheel.setPower(0);
        FrontRightWheel.setPower(0);
        BackLeftWheel.setPower(0);
        BackRightWheel.setPower(0);
    }
}

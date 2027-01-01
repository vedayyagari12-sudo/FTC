package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Turret Test - SIMPLIFIED to rule out code. No PID, no Pedro, no RUN_TO_POSITION, no stick math.
 * Every motor gets a plain fixed power. Encoders are only READ and shown, except that the
 * turret stops at the limits in RobotConfig. If its encoder is not counting it will NOT stop: let go of the bumper.
 *
 * CONTROLS (gamepad 2)
 *   A               : flywheel ON / OFF at a FIXED power
 *   D-pad up / down : flywheel power +5% / -5%   (starts at 50%)
 *   D-pad right/left: flywheel power +1% / -1%
 *   Y               : flywheel straight to 100% power (full speed, to check the max RPM)
 *   X               : reset the "Max RPM seen" number
 *   LEFT  BUMPER    : hold = turret turns left  at TURRET_POWER
 *   RIGHT BUMPER    : hold = turret turns right at TURRET_POWER   (let go = stop)
 *   B               : intake ON / OFF
 *   RIGHT TRIGGER   : hold all the way down = blocker opens + intake
 *
 * HOW TO READ IT
 *   Flywheel: power is fixed, so if it still bursts / stutters here, it is HARDWARE (motor, wiring, encoder loading
 *   the hub). If it is smooth here, the old problem was in FlywheelPIDF / the gains.
 *   Turret: hold a bumper and watch "Turret ticks". With 537.7 ticks/rev and the 1:4 gear, one full turret turn
 *   should be about 2151 ticks (about 6 ticks per degree). Ticks should go UP for one bumper and DOWN for the other.
 */
@TeleOp(name = "Turret Test", group = "Test")
public class Turrettest extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    static final double TURRET_POWER = 0.3;                // turret speed while a bumper is held
    static final double TRIGGER_THRESHOLD = 0.9;

    DcMotorEx flywheel;
    DcMotorEx turretMotor;
    DcMotor intakeMotor;
    Servo blockerServo;

    double flywheelPower = 0.5;
    boolean flywheelOn = false, aReady = true, bReady = true, dpadReady = true, intakeOn = false;
    double maxRpm = 0, minRpm = 1e9;
    double bestRpm = 0;     // highest RPM seen since start (X resets it)

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power, the hub does no speed control
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(FLYWHEEL_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheel.setPower(0);

        turretMotor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turretMotor.setDirection(TURRET_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD); // same as the TeleOps
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // plain power, no position control
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setPower(0);

        intakeMotor = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setPower(0);

        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);

        telemetry.addLine("Simplified Turret Test ready. GP2: A flywheel, D-pad power, Y full power, X reset max, bumpers turret, B intake, RT feed.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        /* FLYWHEEL: fixed power only */
        if (!gamepad2.a) aReady = true;
        if (gamepad2.a && aReady) { flywheelOn = !flywheelOn; aReady = false; maxRpm = 0; minRpm = 1e9; }
        if (gamepad2.y) { flywheelPower = 1.0; maxRpm = 0; minRpm = 1e9; }
        if (gamepad2.x) bestRpm = 0;
        boolean dpad = gamepad2.dpad_up || gamepad2.dpad_down || gamepad2.dpad_right || gamepad2.dpad_left;
        if (!dpad) dpadReady = true;
        if (dpad && dpadReady) {
            flywheelPower += gamepad2.dpad_up ? 0.05 : gamepad2.dpad_down ? -0.05 : gamepad2.dpad_right ? 0.01 : -0.01;
            flywheelPower = Math.max(0, Math.min(1, flywheelPower));
            dpadReady = false; maxRpm = 0; minRpm = 1e9;
        }
        flywheel.setPower(flywheelOn ? flywheelPower : 0);
        double rpm = flywheel.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60.0;   // read only
        bestRpm = Math.max(bestRpm, rpm);
        if (flywheelOn && rpm > 200) { maxRpm = Math.max(maxRpm, rpm); minRpm = Math.min(minRpm, rpm); }

        /* TURRET: bumpers, fixed power */
        double turret = 0;
        if (gamepad2.left_bumper && !gamepad2.right_bumper) turret = -TURRET_POWER;
        if (gamepad2.right_bumper && !gamepad2.left_bumper) turret = TURRET_POWER;
        double turretDeg = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        if ((turret > 0 && turretDeg >= TURRET_MAX_RIGHT_DEG) || (turret < 0 && turretDeg <= -TURRET_MAX_LEFT_DEG)) turret = 0;
        turretMotor.setPower(turret);

        /* INTAKE + FEED */
        if (!gamepad2.b) bReady = true;
        if (gamepad2.b && bReady) { intakeOn = !intakeOn; bReady = false; }
        boolean feeding = gamepad2.right_trigger > TRIGGER_THRESHOLD;
        blockerServo.setPosition(feeding ? BLOCKER_OPEN_POS : BLOCKER_CLOSED_POS);
        intakeMotor.setPower((intakeOn || feeding) ? INTAKE_MOTOR_POWER : 0);

        /* TELEMETRY */
        int turretTicks = turretMotor.getCurrentPosition();
        telemetry.addData("Flywheel", "%s at %.0f%% power", flywheelOn ? "ON" : "OFF", flywheelPower * 100);
        telemetry.addData("Flywheel RPM (read only)", "%.0f", rpm);
        if (flywheelOn && rpm < -200) telemetry.addLine("RPM IS NEGATIVE: motor power wires or encoder are swapped. Fix this before any speed-controlled OpMode.");
        telemetry.addData("Flywheel RPM range", flywheelOn && maxRpm > 0 ? String.format("%.0f to %.0f", minRpm, maxRpm) : "-");
        telemetry.addData("Max RPM seen", "%.0f  (%.0f%% of the expected %.0f)", bestRpm, bestRpm / FLYWHEEL_MAX_RPM * 100, FLYWHEEL_MAX_RPM);
        telemetry.addData("Flywheel encoder ticks", flywheel.getCurrentPosition());
        telemetry.addData("Turret power", "%.2f", turret);
        telemetry.addData("Turret ticks", "%d  (about %.0f deg)", turretTicks, turretTicks / TURRET_TICKS_PER_DEG);
        telemetry.addData("Intake / Feed", "%s / %s", (intakeOn || feeding) ? "ON" : "OFF", feeding ? "ON" : "OFF");
        telemetry.addData("Battery", "%.1f V", hardwareMap.voltageSensor.iterator().next().getVoltage());
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.setPower(0);
        turretMotor.setPower(0);
        intakeMotor.setPower(0);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);
    }
}

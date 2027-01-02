package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import org.firstinspires.ftc.teamcode.subsystems.BallSensors;
import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPIDF;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Red TeleOp - drive, intake, flywheel, the turret motor (limits in RobotConfig) and the backspin ramp.
 * BlueTeleOp extends this class; only the HIVE used for the distance readout differs.
 *
 * CONTROLS
 *   Gamepad 1 left stick    : drive (forward / strafe)
 *   Gamepad 1 right stick   : turn
 *   Gamepad 1 LEFT BUMPER   : hold = slow drive and turn (SLOW_DRIVE_SCALE) for lining up
 *   Gamepad 1 Y             : set the odometry heading to the TeleOp start heading (point the robot like at the start, then press)
 *   Gamepad 1 X             : set the odometry pose to the TeleOp start pose (robot back on its start spot)
 *   Gamepad 2 A             : flywheel ON / OFF (toggle)
 *   Gamepad 2 D-pad up/down : flywheel speed +5% / -5% (percent of FLYWHEEL_MAX_RPM, held by FlywheelPIDF)
 *   Gamepad 2 D-pad right/left: flywheel speed +1% / -1%
 *   Gamepad 2 Y             : set the flywheel speed from the shot table for the current distance to the CELL
 *   Gamepad 2 B             : intake ON / OFF (toggle)
 *   Gamepad 2 RIGHT TRIGGER : hold ALL the way down = blocker opens + intake on (shoot), let go = blocker closes
 *   Gamepad 2 X             : hold = run the intake BACKWARDS (clear a jam; wins over shooting)
 *   Gamepad 2 LEFT TRIGGER  : hold = lower the flower ramp to the floor, let go = raise it (see FlowerRamp.java)
 *   Gamepad 2 RIGHT BUMPER  : hold = move the shooting backspin ramp UP (turretServo, slowly)
 *   Gamepad 2 LEFT BUMPER   : hold = move the shooting backspin ramp DOWN
 *   Gamepad 2 right stick X : turret spins at TURRET_MOTOR_POWER (deadzone TURRET_STICK_DEADZONE). Stops at
 *                             TURRET_MAX_LEFT_DEG / TURRET_MAX_RIGHT_DEG from the start (RobotConfig).
 *   Gamepad 2 BACK          : stop everything: flywheel and intake
 *
 * Odometry still runs: telemetry shows the robot pose and its distance to the CELL for checking against a tape.
 * Hardware names, powers, PIDF gains and the start pose are in RobotConfig.java.
 */
@TeleOp(name = "Red TeleOp")
public class RedTeleOp extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds; green = full, red = X held
    private BallSensors balls;   // top and bottom color sensors

    // Same steps and start as Turret Test, but starting at 75% = 1875 RPM, the same as the autos.
    static final int START_PERCENT = 75;
    static final int SMALL_STEP_PERCENT = 1;
    static final int BIG_STEP_PERCENT = 5;
    static final double TRIGGER_THRESHOLD = 0.9; // right trigger must be pushed (almost) ALL the way down

    /* ---------------- HARDWARE ---------------- */
    DcMotor IntakeMotor; // drive wheels are driven by Pedro 3's Follower (see loop())
    DcMotorEx flywheel;
    Servo blockerServo;                 // closed until the right trigger is held
    FlowerRamp ramp;
    DcMotorEx turretMotor;              // spins the turret; encoder zero = turret facing the start
    final TurretGuard guard = new TurretGuard();
    Servo backspinRamp;                 // shooting backspin ramp; NOT commanded until the first bumper press
    double backspinPos = Double.NaN;
    final ElapsedTime backspinTimer = new ElapsedTime();
    Follower follower;
    FlywheelPIDF flywheelPID; // same controller as Turret Test; gains FLYWHEEL_P/I/D/F in RobotConfig

    // Which alliance HIVE the distance readout uses. BlueTeleOp returns TurretAim.BLUE.
    int alliance() { return TurretAim.RED; }

    /* ---------------- STATE ---------------- */
    boolean intakeOn = false;
    boolean intakeToggleReady = true;
    boolean flywheelOn = false;
    boolean flywheelToggleReady = true;
    int flywheelPercent = START_PERCENT;
    boolean dpadReady = true;

    /* ---------------- INIT ---------------- */
    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        balls = new BallSensors(hardwareMap);
        IntakeMotor  = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);
        IntakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stopIntake();

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        // Reverse so the shooting direction is positive power and positive RPM.
        flywheel.setDirection(FLYWHEEL_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        // The autos used to leave the flywheel in RUN_USING_ENCODER; the hub's own speed loop would fight FlywheelPIDF.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);
        flywheelPID = new FlywheelPIDF(flywheel, hardwareMap.voltageSensor.iterator().next());

        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);

        turretMotor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turretMotor.setDirection(TURRET_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // the turret must face the start when INIT is pressed
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setPower(0);

        backspinRamp = hardwareMap.get(Servo.class, TURRET_SERVO_NAME);
        ramp = new FlowerRamp(hardwareMap); // nothing moves during INIT; the first update() (at START) sends it all the way up

        follower = Constants.create(hardwareMap); // Pedro 3
        // Start where the auto ended (if one just ran), otherwise at TELEOP_START_*. Clear it so a second
        // TeleOp run without an auto doesn't reuse an old pose.
        boolean fromAuto = USE_AUTO_END_POSE && autoEndPose != null;
        Pose start = fromAuto ? autoEndPose : new Pose(TELEOP_START_X, TELEOP_START_Y, Math.toRadians(TELEOP_START_HEADING_DEG));
        autoEndPose = null;
        follower.setPose(start);
        telemetry.addData("Start pose", "%s: x %.1f  y %.1f  heading %.0f deg", fromAuto ? "from auto" : "default start",
                start.x(), start.y(), Math.toDegrees(start.heading()));

        telemetry.addLine((alliance() == TurretAim.RED ? "Red" : "Blue") + " TeleOp initialized. GP2: A flywheel, D-pad speed, B intake, RT shoot, R-stick turret, bumpers backspin, Y shot table, X reverse, BACK stop.");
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
        double slow = gamepad1.left_bumper ? SLOW_DRIVE_SCALE : 1.0;

        // Pedro 3: positive strafe = LEFT and positive turn = counter-clockwise, so the stick
        // axes are inverted. follower.update() applies these powers.
        follower.manual(y * slow, -x * slow, -rx * slow);
        follower.update();

        // Odometry resets (gamepad1): Y keeps x and y and fixes the heading, X puts the robot back on its start spot.
        if (gamepad1.y) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), Math.toRadians(TELEOP_START_HEADING_DEG)));
        }
        if (gamepad1.x) follower.setPose(new Pose(TELEOP_START_X, TELEOP_START_Y, Math.toRadians(TELEOP_START_HEADING_DEG)));

        Pose pose = follower.pose();
        TurretAim.Result aim = TurretAim.aim(pose.x(), pose.y(), pose.heading(), alliance());

        /* -------- TURRET (gamepad2 right stick X; autoAimTest overrides this) -------- */
        updateTurret(pose);

        /* -------- BACKSPIN RAMP (gamepad2 bumpers: right = up, left = down, hold) -------- */
        double dt = Math.min(backspinTimer.seconds(), 0.1);
        backspinTimer.reset();
        int bump = (gamepad2.right_bumper ? 1 : 0) - (gamepad2.left_bumper ? 1 : 0);
        if (bump != 0) {
            if (Double.isNaN(backspinPos)) backspinPos = BACKSPIN_START_POS;
            backspinPos = Range.clip(backspinPos + bump * BACKSPIN_UP_SIGN * BACKSPIN_SPEED * dt,
                                     BACKSPIN_MIN_POS, BACKSPIN_MAX_POS);
            backspinRamp.setPosition(backspinPos);
        }

        /* -------- FLYWHEEL (gamepad2 A toggles, D-pad sets speed) -------- */
        if (!gamepad2.a) flywheelToggleReady = true;
        if (gamepad2.a && flywheelToggleReady) {
            flywheelOn = !flywheelOn;
            flywheelToggleReady = false;
        }
        // One step per press: right/left = 1%, up/down = 5%. Holding a button does not repeat.
        boolean dpadHeld = gamepad2.dpad_up || gamepad2.dpad_down || gamepad2.dpad_left || gamepad2.dpad_right;
        if (!dpadHeld) dpadReady = true;
        if (dpadHeld && dpadReady) {
            int step = gamepad2.dpad_up ? BIG_STEP_PERCENT : gamepad2.dpad_down ? -BIG_STEP_PERCENT
                     : gamepad2.dpad_right ? SMALL_STEP_PERCENT : -SMALL_STEP_PERCENT;
            flywheelPercent = Math.max(0, Math.min(100, flywheelPercent + step));
            dpadReady = false;
        }
        if (gamepad2.y) { // snap to the shot table RPM for this distance
            flywheelPercent = (int) Math.round(Range.clip(shotRpm(aim.distanceIn) / FLYWHEEL_MAX_RPM * 100, 0, 100));
        }
        double targetRpm = flywheelPercent / 100.0 * FLYWHEEL_MAX_RPM;
        double currentRpm = flywheelPID.rpm();
        flywheel.setPower(flywheelPID.pidf(flywheelOn ? targetRpm : 0));
        boolean atSpeed = flywheelOn && Math.abs(targetRpm - currentRpm) < FLYWHEEL_RPM_TOLERANCE;

        /* -------- INTAKE (gamepad2 B toggles) + SHOOT (gamepad2 RIGHT TRIGGER) -------- */
        if (!gamepad2.b) intakeToggleReady = true;
        if (gamepad2.b && intakeToggleReady) {
            intakeOn = !intakeOn;
            intakeToggleReady = false;
        }
        // Same as Turret Test: trigger all the way down opens the blocker AND runs the intake.
        boolean feeding = gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean reverse = gamepad2.x; // unjam: everything backwards while held
        blockerServo.setPosition(feeding && !reverse ? BLOCKER_OPEN_POS : BLOCKER_CLOSED_POS);
        balls.update();
        boolean full = balls.isFull();
        // Full stops the intake even if B turned it on. The trigger still runs it, because the same motor feeds shots.
        boolean intaking = !reverse && (feeding || (intakeOn && !full));
        if (reverse) runIntakeReverse(); else if (intaking) runIntake(); else stopIntake();
        if (reverse) rgbLight.hold(RGB_RED); else if (full) rgbLight.hold(RGB_GREEN); else rgbLight.release();
        rgbLight.update();

        /* -------- STOP EVERYTHING (gamepad2 BACK) -------- */
        if (gamepad2.back) {
            flywheelOn = false;
            intakeOn = false;
        }

        /* -------- FLOWER RAMP (gamepad2 left trigger: hold = down, let go = up) -------- */
        if (gamepad2.left_trigger > FlowerRamp.TRIGGER) ramp.lower(); else ramp.raise();
        ramp.update();

        /* -------- TELEMETRY -------- */
        telemetry.addData("Backspin ramp", Double.isNaN(backspinPos) ? "not moved yet" : String.format("%.3f", backspinPos));
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Flywheel speed", "%d%% = %.0f RPM target, %.0f actual%s", flywheelPercent, targetRpm, currentRpm,
                atSpeed ? "  AT SPEED" : "");
        telemetry.addData("Intake", reverse ? "REVERSE" : intaking ? "ON" : full && intakeOn ? "OFF (full)" : "OFF");
        balls.addTelemetry(telemetry);
        telemetry.addData("Blocker", feeding && !reverse ? "OPEN" : "CLOSED");
        telemetry.addData("Ramp", ramp.status());
        // For checking odometry against a tape measure; the RPM does not use it.
        telemetry.addData("Distance", "%.1f in (flywheel shaft to %s CELL)", aim.distanceIn, aim.targetFar ? "far" : "audience");
        telemetry.addData("Robot pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    /** Turret by hand: gamepad 2 right stick X. Adds its own telemetry line. */
    void updateTurret(Pose pose) {
        double turretDeg = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        double stickX = gamepad2.right_stick_x;
        double power = Math.abs(stickX) < TURRET_STICK_DEADZONE ? 0 : Math.signum(stickX) * TURRET_MOTOR_POWER;
        power = guard.limit(power, turretDeg, turretMotor.getCurrentPosition(), getRuntime()); // stops at a limit or if the encoder is not counting
        turretMotor.setPower(power);
        telemetry.addData("Turret", "%.0f deg from start (limits %.0f left, %.0f right), %s", turretDeg, TURRET_MAX_LEFT_DEG, TURRET_MAX_RIGHT_DEG,
                guard.encoderDead ? TurretGuard.DEAD_MESSAGE : power == 0 ? "stopped" : power > 0 ? "turning right" : "turning left");
    }

    /* ---------------- INTAKE HELPERS ---------------- */
    private void runIntake() {
        IntakeMotor.setPower(INTAKE_MOTOR_POWER);
    }

    private void runIntakeReverse() {
        IntakeMotor.setPower(-INTAKE_MOTOR_POWER);
    }

    private void stopIntake() {
        IntakeMotor.setPower(0);
    }

    @Override
    public void stop() {
        stopIntake();
        if (blockerServo != null) blockerServo.setPosition(BLOCKER_CLOSED_POS);
        if (turretMotor != null) turretMotor.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
        if (follower != null) { follower.stop(); follower.update(); } // zeroes the drive motors
    }
}

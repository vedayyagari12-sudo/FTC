package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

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
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Red TeleOp - drive, intake, flywheel, the turret motor (up to 180 degrees each side of its start) and the backspin ramp.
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
 *   Gamepad 2 RIGHT TRIGGER : hold ALL the way down = feeding motor + intake on (shoot)
 *   Gamepad 2 X             : hold = run the intake and feeding motor BACKWARDS (clear a jam; wins over shooting)
 *   Gamepad 2 LEFT TRIGGER  : hold = lower the flower ramp to the floor, let go = raise it (see FlowerRamp.java)
 *   Gamepad 2 RIGHT BUMPER  : hold = move the shooting backspin ramp UP (turretServo, slowly)
 *   Gamepad 2 LEFT BUMPER   : hold = move the shooting backspin ramp DOWN
 *   Gamepad 2 right stick X : turret spins at TURRET_MOTOR_POWER (deadzone TURRET_STICK_DEADZONE). Up to TURRET_MAX_DEG
 *                             each side of the start; at the limit it spins the other way until the stick is released.
 *   Gamepad 2 BACK          : stop everything: flywheel and intake
 *
 * Odometry still runs: telemetry shows the robot pose and its distance to the CELL for checking against a tape.
 * Hardware names, powers, PIDF gains and the start pose are in RobotConfig.java.
 */
@TeleOp(name = "Red TeleOp")
public class RedTeleOp extends OpMode {

    // Same steps and start as Turret Test, but starting at 50% = 2700 RPM, the speed tested at 32 in.
    static final int START_PERCENT = 50;
    static final int SMALL_STEP_PERCENT = 1;
    static final int BIG_STEP_PERCENT = 5;
    static final double TRIGGER_THRESHOLD = 0.9; // right trigger must be pushed (almost) ALL the way down

    /* ---------------- HARDWARE ---------------- */
    DcMotor IntakeMotor; // drive wheels are driven by Pedro 3's Follower (see loop())
    DcMotorEx flywheel;
    DcMotor feedingMotor;
    FlowerRamp ramp;
    DcMotorEx turretMotor;              // spins the turret; encoder zero = turret facing the start
    int turretMoveDir = 0;              // +1 / -1 while the stick is held (flips at a limit), 0 when released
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

        feedingMotor = hardwareMap.dcMotor.get(FEEDING_MOTOR_NAME);
        feedingMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedingMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feedingMotor.setPower(0);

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
    public void loop() {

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
        // Same as Turret Test: trigger all the way down runs the feeding motor AND the intake.
        boolean feeding = gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean reverse = gamepad2.x; // unjam: everything backwards while held
        feedingMotor.setPower(reverse ? -FEED_POWER : feeding ? FEED_POWER : 0);
        if (reverse) runIntakeReverse(); else if (intakeOn || feeding) runIntake(); else stopIntake();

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
        telemetry.addData("Intake", (intakeOn || feeding) ? "ON" : "OFF");
        telemetry.addData("Feeding motor", feeding ? "ON" : "OFF");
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
        if (Math.abs(stickX) < TURRET_STICK_DEADZONE) {
            turretMoveDir = 0;                                  // released: stop, and the next push picks a fresh direction
        } else {
            if (turretMoveDir == 0) turretMoveDir = stickX > 0 ? 1 : -1;
            // Past the limit in the direction it is moving: spin the other way instead.
            if (turretMoveDir > 0 && turretDeg >= TURRET_MAX_DEG) turretMoveDir = -1;
            else if (turretMoveDir < 0 && turretDeg <= -TURRET_MAX_DEG) turretMoveDir = 1;
        }
        turretMotor.setPower(turretMoveDir * TURRET_MOTOR_POWER);
        telemetry.addData("Turret", "%.0f deg from start (limit +/-%.0f), %s", turretDeg, TURRET_MAX_DEG,
                turretMoveDir == 0 ? "stopped" : turretMoveDir > 0 ? "turning right" : "turning left");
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
        if (feedingMotor != null) feedingMotor.setPower(0);
        if (turretMotor != null) turretMotor.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
        if (follower != null) { follower.stop(); follower.update(); } // zeroes the drive motors
    }
}

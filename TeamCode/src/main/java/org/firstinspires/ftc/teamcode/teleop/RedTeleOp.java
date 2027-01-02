package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import org.firstinspires.ftc.teamcode.subsystems.BallSensors;
import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.config.FieldMap;
import org.firstinspires.ftc.teamcode.subsystems.AutoAim;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPIDF;
import org.firstinspires.ftc.teamcode.subsystems.HiveTags;
import org.firstinspires.ftc.teamcode.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;
import org.firstinspires.ftc.teamcode.subsystems.TurretMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Collections;
import java.util.List;

/**
 * Red TeleOp - drive, intake, flywheel, the turret motor (limits in RobotConfig) and the hood (backspin ramp).
 * BlueTeleOp extends this class; only the HIVE it aims at and measures the distance to differs.
 *
 * CONTROLS
 *   Gamepad 1 left stick    : drive (forward / strafe)
 *   Gamepad 1 right stick   : turn
 *   Gamepad 1 LEFT BUMPER   : hold = slow drive and turn (SLOW_DRIVE_SCALE) for lining up
 *   Gamepad 1 Y             : set the odometry heading to the corner's heading (point the robot straight away from our own wall, then press)
 *   Gamepad 1 X             : set the odometry pose to the corner next to our parking (FieldMap.start). Push the robot in first:
 *                             back flat on our own wall, left side flat on the end wall
 *   Gamepad 2 A             : flywheel ON / OFF (toggle)
 *   Gamepad 2 D-pad up/down : flywheel speed +5% / -5% (percent of FLYWHEEL_MAX_RPM, held by FlywheelPIDF)
 *   Gamepad 2 D-pad right/left: flywheel speed +1% / -1%
 *   Gamepad 2 Y             : auto shot ON / OFF (starts OFF). The flywheel speed and the hood follow the distance to the CELL,
 *                             from the tested shots in SHOT_TABLE (RobotConfig). A still turns the flywheel on. The D-pad or
 *                             a bumper turns auto shot off and carries on by hand from where it is.
 *   Gamepad 2 B             : intake ON / OFF (toggle)
 *   Gamepad 2 RIGHT TRIGGER : hold ALL the way down = blocker opens + intake on (shoot), let go = blocker closes
 *   Gamepad 2 X             : hold = run the intake BACKWARDS (clear a jam; wins over shooting)
 *   Gamepad 2 LEFT TRIGGER  : hold = lower the flower ramp to the floor, let go = raise it (see FlowerRamp.java)
 *   Gamepad 2 RIGHT BUMPER  : hold = move the hood (shooting backspin ramp) UP (turretServo, slowly)
 *   Gamepad 2 LEFT BUMPER   : hold = move the hood DOWN
 *   Gamepad 2 right stick X : turn the turret, faster the further the stick is pushed (TURRET_STICK_*). Stops at
 *                             TURRET_MAX_LEFT_DEG / TURRET_MAX_RIGHT_DEG from the start (RobotConfig).
 *                             Works with auto-aim on too: the stick wins while it is pushed.
 *   Gamepad 2 RIGHT STICK BUTTON : auto-aim ON / OFF (starts OFF). The turret keeps pointing at our CELL on the robot's half of the
 *                             field: where the camera sees its AprilTags, otherwise where odometry says it is (AutoAim.java).
 *                             It only turns the turret; Y does the speed and hood.
 *   Gamepad 2 LEFT STICK BUTTON  : camera ON / OFF (starts ON). OFF = aim with odometry alone, if the camera makes the aim wrong
 *   Gamepad 2 BACK          : stop everything: flywheel, intake, auto-aim and auto shot
 *   BETWEEN INIT AND START, gamepad 2 X : make the way the turret faces now "straight ahead" (only if the angle shown is wrong)
 *
 * RESTARTING in a match is safe: the turret zero is kept (TurretMotor.java), and so is the robot pose if TeleOp ran less than
 * TELEOP_RESUME_SECONDS ago (RobotConfig).
 *
 * If the camera is missing, everything still works and the aim uses odometry only.
 * Telemetry shows the robot pose and its distance to the CELL for checking against a tape.
 * Hardware names, powers and PIDF gains are in RobotConfig.java, the field and the start corner in FieldMap.java.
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
    ServoImplEx backspinRamp;                 // the hood; NOT commanded until the first bumper press or auto shot with a measured hood
    double backspinPos = Double.NaN;
    final ElapsedTime backspinTimer = new ElapsedTime();
    Follower follower;
    FlywheelPIDF flywheelPID; // same controller as Turret Test; gains FLYWHEEL_P/I/D/F in RobotConfig

    // Which alliance HIVE to aim at. BlueTeleOp returns TurretAim.BLUE.
    int alliance() { return TurretAim.RED; }

    /** Where the robot is when no auto ran before this, and where gamepad 1 X puts it. odoAimTest has its own. */
    Pose startPose() { return FieldMap.start(alliance()); }

    /* ---------------- STATE ---------------- */
    boolean intakeOn = false;
    boolean intakeToggleReady = true;
    boolean flywheelOn = false;
    boolean flywheelToggleReady = true;
    int flywheelPercent = START_PERCENT;
    boolean dpadReady = true;
    boolean autoShot = false;    // flywheel speed and hood from SHOT_TABLE
    boolean autoShotToggleReady = true;
    String rowNote = "if this shot scores, copy it into RobotConfig"; // odoAimTest changes this
    boolean zeroReady = true;    // init_loop: gamepad 2 X was let go
    String startNote = "";       // where the start pose came from
    HiveTags tags;               // the camera, or null if it did not open
    String cameraError = "";
    List<AprilTagDetection> detections = Collections.emptyList(); // what the camera saw last
    boolean cameraOn = true;     // false = aim with odometry alone
    boolean cameraToggleReady = true;
    final AutoAim autoAim = new AutoAim();
    TurretAim.Result aim;        // the CELL the turret, the distance readout and the shot table use
    boolean aimOn = false;
    boolean aimToggleReady = true;
    String initNote = "";        // extra line shown between INIT and START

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

        turretMotor = TurretMotor.initKeepZero(hardwareMap); // keeps the auto's zero, so a restart does not move the limits

        backspinRamp = hardwareMap.get(ServoImplEx.class, TURRET_SERVO_NAME);
        backspinRamp.setPwmRange(new PwmControl.PwmRange(HOOD_PULSE_MIN_US, HOOD_PULSE_MAX_US)); // same as in Hood Test
        ramp = new FlowerRamp(hardwareMap); // nothing moves during INIT; the first update() (at START) sends it all the way up

        follower = Constants.create(hardwareMap); // Pedro 3
        // Start where the auto ended (if one just ran), or where a TeleOp that was just stopped left off, otherwise in the corner.
        Pose resumed = recentTeleOpPose();
        boolean fromAuto = USE_AUTO_END_POSE && autoEndPose != null;
        Pose start = fromAuto ? autoEndPose : resumed != null ? resumed : startPose();
        follower.setPose(start);
        startNote = String.format("%s: x %.1f  y %.1f  heading %.0f deg", fromAuto ? "from auto" : resumed != null ? "TeleOp restarted" : "default start",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        if (!fromAuto && resumed == null) initNote = "Put the robot in the corner next to our parking: BACK flat on our own wall, LEFT side flat on the end wall.";

        try {
            tags = new HiveTags(hardwareMap);
        } catch (RuntimeException e) { // unplugged or not in the config: a match must still be playable
            cameraError = String.valueOf(e.getMessage());
        }
    }

    /** Between INIT and START: nothing moves. Shows the turret angle, and gamepad 2 X zeroes it. */
    @Override
    public void init_loop() {
        rgbLight.update();
        if (gamepad2.x && zeroReady) TurretMotor.zero(turretMotor);
        zeroReady = !gamepad2.x;

        telemetry.addData("Start pose", startNote);
        telemetry.addData("Turret", "%.0f deg from straight ahead (+ = right). WRONG? Face it straight ahead, then press gamepad 2 X.",
                turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG);
        if (tags == null) telemetry.addLine("NO CAMERA, auto-aim will use odometry only: " + cameraError);
        if (!initNote.isEmpty()) telemetry.addLine(initNote);
        telemetry.addLine((alliance() == TurretAim.RED ? "Red" : "Blue") + " TeleOp initialized. GP2: A flywheel, D-pad speed, B intake, RT shoot, R-stick turret (press it: auto-aim), bumpers hood, Y auto shot, X reverse, BACK stop.");
        telemetry.update();
    }

    @Override
    public void start() {
        autoEndPose = null; // used up, so a later TeleOp without an auto does not start from it (not at INIT: INIT can be pressed twice)
    }

    /* ---------------- LOOP ---------------- */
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

        // Odometry resets (gamepad1): Y keeps x and y and fixes the heading, X is for a robot pushed back into its corner.
        if (gamepad1.y) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), startPose().heading()));
        }
        if (gamepad1.x) follower.setPose(startPose());
        if (gamepad1.x || gamepad1.y) autoAim.forgetTags(); // its correction belonged to the old pose

        Pose pose = follower.pose();
        saveTeleOpPose(pose); // every loop, so it is there after a crash too
        aim = TurretAim.aim(pose.x(), pose.y(), pose.heading(), alliance());

        /* -------- TURRET (gamepad2 right stick; odoAimTest overrides this) -------- */
        updateTurret(pose);

        /* -------- AUTO SHOT (gamepad2 Y toggles; the D-pad or a bumper takes over by hand) -------- */
        if (!gamepad2.y) autoShotToggleReady = true;
        if (gamepad2.y && autoShotToggleReady) {
            autoShot = !autoShot;
            autoShotToggleReady = false;
        }
        boolean dpadHeld = gamepad2.dpad_up || gamepad2.dpad_down || gamepad2.dpad_left || gamepad2.dpad_right;
        int bump = (gamepad2.right_bumper ? 1 : 0) - (gamepad2.left_bumper ? 1 : 0);
        if (dpadHeld || bump != 0) autoShot = false;
        double tableRpm = ShotTable.rpm(SHOT_TABLE, aim.distanceIn), tableHood = ShotTable.hood(SHOT_TABLE, aim.distanceIn); // 0 = not measured

        /* -------- HOOD (gamepad2 bumpers: right = up, left = down, hold) -------- */
        double dt = Math.min(backspinTimer.seconds(), 0.1);
        backspinTimer.reset();
        if (bump != 0) {
            if (Double.isNaN(backspinPos)) backspinPos = HOOD_START_POS;
            backspinPos = Range.clip(backspinPos + bump * HOOD_UP_SIGN * HOOD_SPEED * dt,
                                     HOOD_MIN_POS, HOOD_MAX_POS);
            backspinRamp.setPosition(backspinPos);
        } else if (autoShot && tableHood > 0) {
            double target = Range.clip(tableHood, HOOD_MIN_POS, HOOD_MAX_POS), step = HOOD_SPEED * dt;
            backspinPos = Double.isNaN(backspinPos) ? target : backspinPos + Range.clip(target - backspinPos, -step, step);
            backspinRamp.setPosition(backspinPos);
        }

        /* -------- FLYWHEEL (gamepad2 A toggles, D-pad sets speed) -------- */
        if (!gamepad2.a) flywheelToggleReady = true;
        if (gamepad2.a && flywheelToggleReady) {
            flywheelOn = !flywheelOn;
            flywheelToggleReady = false;
        }
        // One step per press: right/left = 1%, up/down = 5%. Holding a button does not repeat.
        if (!dpadHeld) dpadReady = true;
        if (dpadHeld && dpadReady) {
            int step = gamepad2.dpad_up ? BIG_STEP_PERCENT : gamepad2.dpad_down ? -BIG_STEP_PERCENT
                     : gamepad2.dpad_right ? SMALL_STEP_PERCENT : -SMALL_STEP_PERCENT;
            flywheelPercent = Math.max(0, Math.min(100, flywheelPercent + step));
            dpadReady = false;
        }
        if (autoShot && tableRpm > 0) flywheelPercent = (int) Math.round(Range.clip(tableRpm / FLYWHEEL_MAX_RPM * 100, 0, 100));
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
            aimOn = false;
            autoShot = false;
        }

        /* -------- FLOWER RAMP (gamepad2 left trigger: hold = down, let go = up) -------- */
        if (gamepad2.left_trigger > FlowerRamp.TRIGGER) ramp.lower(); else ramp.raise();
        ramp.update();

        /* -------- TELEMETRY -------- */
        telemetry.addData("Auto shot", "%s (gamepad 2 Y)%s%s", autoShot ? "ON" : "OFF",
                tableRpm <= 0 ? ", NOTHING TO FOLLOW: SHOT_TABLE has no tested speed"
                        : tableHood <= 0 ? ", hood not measured here: set it with the bumpers, then press Y" : "",
                tableRpm <= 0 || ShotTable.covers(SHOT_TABLE, aim.distanceIn) ? "" : ", NO TESTED SHOT this close or this far");
        telemetry.addData("Hood", Double.isNaN(backspinPos) ? "not moved yet" : String.format("%.3f", backspinPos));
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Flywheel speed", "%d%% = %.0f RPM target, %.0f actual%s", flywheelPercent, targetRpm, currentRpm,
                atSpeed ? "  AT SPEED" : "");
        telemetry.addData("Intake", reverse ? "REVERSE" : intaking ? "ON" : full && intakeOn ? "OFF (full)" : "OFF");
        balls.addTelemetry(telemetry);
        telemetry.addData("Blocker", feeding && !reverse ? "OPEN" : "CLOSED");
        telemetry.addData("Ramp", ramp.status());
        // Auto shot uses this distance. Check it against a tape measure.
        telemetry.addData("Distance", "%.1f in (flywheel shaft to %s CELL)", aim.distanceIn, aim.targetFar ? "far" : "audience");
        telemetry.addData("SHOT_TABLE row", "{%.1f, %.0f, %.3f},  (%s)", aim.distanceIn, targetRpm,
                Double.isNaN(backspinPos) ? 0 : Math.max(backspinPos, 0.001), rowNote); // 0 would mean "not measured"
        telemetry.addData("Robot pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    /** Turret: by hand while gamepad 2 right stick X is pushed, otherwise auto-aim if it is on. Adds its own telemetry. */
    void updateTurret(Pose pose) {
        if (!gamepad2.right_stick_button) aimToggleReady = true;
        if (gamepad2.right_stick_button && aimToggleReady) {
            aimOn = !aimOn;
            aimToggleReady = false;
        }
        if (!gamepad2.left_stick_button) cameraToggleReady = true;
        if (gamepad2.left_stick_button && cameraToggleReady) {
            cameraOn = !cameraOn;
            cameraToggleReady = false;
            autoAim.forgetTags(); // OFF must be odometry alone, without what the camera corrected before
        }

        int ticks = turretMotor.getCurrentPosition();
        double turretDeg = ticks / TURRET_TICKS_PER_DEG; // + = RIGHT. AutoAim and TurretAim use + = LEFT
        String ourCell = autoAim.pickCell(pose.y(), alliance()); // the one on the robot's half of the field
        HiveTags.Cell seen = null;
        if (tags != null) {
            detections = tags.detections();
            // Without a working encoder the tags cannot tell where the CELL is.
            if (cameraOn && tags.isNewFrame() && !guard.encoderDead) seen = tags.bestCell(Collections.singletonList(ourCell), detections);
        }
        autoAim.update(pose.x(), pose.y(), pose.heading(), alliance(), -turretDeg, System.nanoTime(), seen);
        aim = autoAim.cell;

        double offDeg = autoAim.targetDeg + turretDeg; // how far the turret still has to turn, + = left
        double power = turretStickPower(gamepad2.right_stick_x);
        String mode = "by hand";
        if (power == 0 && aimOn) {
            power = HiveTags.aimPower(offDeg, turretMotor.getVelocity() / TURRET_TICKS_PER_DEG);
            mode = aim.outOfRange ? "CELL OUT OF REACH, turn the robot" : Math.abs(offDeg) <= HiveTags.AIM_TOLERANCE_DEG ? "ON TARGET" : "aiming";
        }
        power = guard.limit(power, turretDeg, ticks, getRuntime()); // stops at a limit or if the encoder is not counting
        if (guard.encoderDead) autoAim.forgetTags(); // worked out from wrong turret angles
        turretMotor.setPower(power);

        telemetry.addData("Auto-aim", "%s (gamepad 2: press the right stick)", aimOn ? "ON" : "OFF");
        telemetry.addData("Aiming at", "%s CELL on the %s half, with %s", alliance() == TurretAim.RED ? "red" : "blue",
                aim.targetFar ? "far" : "audience", autoAim.tagsInView ? "the CAMERA" : "ODOMETRY");
        telemetry.addData("Turret", "%s, now %.0f deg, CELL at %.0f deg (+ = right, limits %.0f left, %.0f right)",
                guard.encoderDead ? TurretGuard.DEAD_MESSAGE : mode, turretDeg, -aim.wantedDeg, TURRET_MAX_LEFT_DEG, TURRET_MAX_RIGHT_DEG);
        telemetry.addData("Camera", tags == null ? "NOT FOUND, odometry only: " + cameraError
                : !tags.cameraProblem().isEmpty() ? tags.cameraProblem()
                : !cameraOn ? "OFF, odometry only (gamepad 2: press the left stick)"
                : (autoAim.tagsInView ? "" : "this CELL's tags are not in view (is it tilted down?), last: ") + autoAim.tagNote);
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
        if (tags != null) tags.close();
    }
}

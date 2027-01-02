package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * RobotConfig - every number and name the OpModes share, in one place. Change it here and every auto and
 * TeleOp picks it up. OpModes use these through: import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
 *
 * Two other files hold the rest of the robot's settings:
 *   TurretAim.java        - turret pivot offset,
 *                           HIVE and CELL positions on the field.
 *   pedro/Constants.java  - drivetrain motor names and directions, Pinpoint pod offsets, tuned follower values
 *                           (AutoTune output is pasted there).
 *
 * Field frame (Pedro Pathing 3): inches, origin at the bottom-left corner, audience wall y = 0, red wall x = 0,
 * heading in degrees counter-clockwise from +x (90 = facing away from the audience).
 */
public class RobotConfig {

    /* ===================== STARTING POSITIONS (inches, degrees) ===================== */
    // Where the robot is placed before INIT. The full auto and the park auto for the same spot share these.
    // Close starts: back flat on the end wall, so the center is half the robot length (9 in for an 18 in robot) out.
    public static final double CLOSE_RED_START_X  = 61,  CLOSE_RED_START_Y  = 9,   CLOSE_RED_START_HEADING_DEG  = 90;
    public static final double CLOSE_BLUE_START_X = 83,  CLOSE_BLUE_START_Y = 135, CLOSE_BLUE_START_HEADING_DEG = 270;
    // Far starts: the corner next to our parking, the same spot TeleOp starts from. Red (9, 136.75) facing 0, blue (135, 7.25) facing 180.
    private static final Pose FAR_RED = FieldMap.start(TurretAim.RED), FAR_BLUE = FieldMap.start(TurretAim.BLUE);
    public static final double FAR_RED_START_X  = FAR_RED.x(),  FAR_RED_START_Y  = FAR_RED.y(),  FAR_RED_START_HEADING_DEG  = Math.toDegrees(FAR_RED.heading());
    public static final double FAR_BLUE_START_X = FAR_BLUE.x(), FAR_BLUE_START_Y = FAR_BLUE.y(), FAR_BLUE_START_HEADING_DEG = Math.toDegrees(FAR_BLUE.heading());

    // TeleOp starts in the corner next to our parking (FieldMap.start) when no auto ran before it, or when USE_AUTO_END_POSE is false.
    // true: TeleOp starts from wherever the auto ended (saved in the auto's stop()), so the turret aim stays right.
    public static final boolean USE_AUTO_END_POSE = true;

    /** Where the last auto ended, or null. Set by every auto's stop(); read and cleared by the TeleOp. */
    public static Pose autoEndPose = null;

    public static void saveAutoEndPose(Pose p) {
        autoEndPose = new Pose(p.x(), p.y(), p.heading()); // copy, not the follower's live object
    }

    // Red / Blue TeleOp save their pose every loop. If TeleOp is started again within this many seconds (a restart during
    // a match) it carries on from there. After that it starts in the corner: the robot was probably moved by hand.
    public static final double TELEOP_RESUME_SECONDS = 60;
    private static Pose teleOpPose = null;
    private static long teleOpPoseNanos;

    public static void saveTeleOpPose(Pose p) {
        teleOpPose = new Pose(p.x(), p.y(), p.heading());
        teleOpPoseNanos = System.nanoTime();
    }

    /** The pose of a TeleOp that ran less than TELEOP_RESUME_SECONDS ago, or null. */
    public static Pose recentTeleOpPose() {
        return teleOpPose != null && (System.nanoTime() - teleOpPoseNanos) / 1e9 < TELEOP_RESUME_SECONDS ? teleOpPose : null;
    }

    /** Forget every saved pose, so the next TeleOp starts in the corner (FieldMap.start). */
    public static void clearSavedPoses() {
        autoEndPose = null;
        teleOpPose = null;
    }

    /* ===================== HARDWARE NAMES (26season config, see doc/HARDWARE_CONFIG.md) ===================== */
    // Drive motors and "pinpoint" are also named in pedro/Constants.java; keep them the same there.
    public static final String FRONT_LEFT_NAME    = "FrontLeft";
    public static final String FRONT_RIGHT_NAME   = "FrontRight";
    public static final String BACK_LEFT_NAME     = "BackLeft";
    public static final String BACK_RIGHT_NAME    = "BackRight";
    public static final String FLYWHEEL_NAME      = "flywheel";      // Expansion Hub motor 2
    public static final String INTAKE_MOTOR_NAME  = "intakemotor";   // Expansion Hub motor 3
    public static final String TURRET_MOTOR_NAME  = "turretmotor";   // Expansion Hub motor 0; spins the turret (Red/Blue TeleOp, IntakeTeleOp, Turret Test)
    public static final String RAMP_SERVO_NAME    = "rampServo";     // Expansion Hub servo 0; FlowerRamp.java drives it (it keeps its own SERVO_NAME) together with rampServo2 (Control Hub servo 0)
    public static final String BLOCKER_SERVO_NAME = "blockerservo";  // Expansion Hub servo 2; blocks balls from the flywheel until you shoot
    public static final String RGB_LIGHT_NAME     = "rgbLight";      // goBILDA RGB Indicator Light, Control Hub servo 1
    public static final String TURRET_SERVO_NAME  = "turretServo";   // Expansion Hub servo 1; moves the shooting backspin ramp up/down (rollers on it are stationary)

    /* ===================== TURRET MOTOR (gamepad 2 right stick X) ===================== */
    // The turret faces the start (straight ahead) at the beginning of every match: the autos zero the encoder at INIT, and
    // Red / Blue TeleOp keep that zero (see TurretMotor.java).
    // By hand the turret goes faster the further the stick is pushed: from TURRET_STICK_MIN_POWER to TURRET_STICK_MAX_POWER.
    public static final double TURRET_STICK_MIN_POWER = 0.10;
    public static final double TURRET_STICK_MAX_POWER = 0.45;  // stick all the way over (was a fixed 0.2)
    public static final double TURRET_STICK_DEADZONE  = 0.15;  // stick must pass this (0 to 1) before the turret moves

    /** Turret power for gamepad 2 right stick X: 0 in the deadzone, gentle near the middle, fast at the end. + = right. */
    public static double turretStickPower(double stick) {
        double push = (Math.abs(stick) - TURRET_STICK_DEADZONE) / (1 - TURRET_STICK_DEADZONE);
        if (push <= 0) return 0;
        return Math.signum(stick) * (TURRET_STICK_MIN_POWER + (TURRET_STICK_MAX_POWER - TURRET_STICK_MIN_POWER) * push * push);
    }
    // Measured by hand 2026-12-29 (robot off): it can turn 90 deg each way from straight ahead. The limits are 10 less, because
    // at full stick the turret coasts about 5 to 9 deg past a limit (simulated: TODO check on the robot).
    public static final double TURRET_MAX_LEFT_DEG   = 80.0;
    public static final double TURRET_MAX_RIGHT_DEG  = 80.0;
    public static final double TURRET_TICKS_PER_DEG  = 537.7 * 4.0 / 360.0; // 312 RPM motor, 1:4 reduction (same as Turret Test). Checked 2026-12-28: 90 deg = 540 ticks
    public static final double TURRET_DIRECTION      = -1.0;   // 2026-12-14: at +1.0 stick RIGHT turned the turret LEFT and the AprilTag aim ran away. Flips power AND encoder

    /* ===================== POWERS (-1 to 1; flip the sign if a part runs backwards) ===================== */
    public static final double INTAKE_MOTOR_POWER = -1.0;  // 2026-12-12: +1.0 pushed balls OUT of the front intake on the new hardware. +1.0 = flip back. The same motor also feeds: it is chained to the old feeding rollers.

    /* ===================== RGB LIGHT ===================== */
    public static final double RGB_INTERVAL_SEC = 3.0;   // seconds each color stays on

    public static final double RGB_RED   = 0.277;        // shown while gamepad 2 X is held
    public static final double RGB_GREEN = 0.500;        // shown when the robot is full

    /* ===================== BALL COLOR SENSORS (full = both see yellow) ===================== */
    public static final String TOP_COLOR_NAME    = "topcolor";     // REV Color Sensor V3, I2C port 0
    public static final String BOTTOM_COLOR_NAME = "bottomcolor";  // I2C port 1
    // Starting guesses: tune them with the hue / sat / light numbers on the Driver Hub, with and without a ball.
    public static final double TOP_YELLOW_MIN_HUE    = 60;
    public static final double TOP_YELLOW_MAX_HUE    = 100;
    public static final double BOTTOM_YELLOW_MIN_HUE = 40;
    public static final double BOTTOM_YELLOW_MAX_HUE = 85;
    public static final double YELLOW_MIN_SAT        = 0.45;  // 0 to 1; white and gray things are low
    public static final double YELLOW_MIN_LIGHT      = 0.005; // strongest of red/green/blue; below this nothing is there
    public static final float  COLOR_GAIN            = 4;
    public static final double FULL_CONFIRM_SEC      = 0.3;   // both must see yellow this long

    /* ===================== BLOCKER (blockerservo, gamepad 2 right trigger) ===================== */
    public static final double BLOCKER_OPEN_POS   = 0.0;   // while shooting: balls can pass
    public static final double BLOCKER_CLOSED_POS = 0.5;   // centered, blocking the balls (INIT and whenever not shooting)

    /* ===================== HOOD = BACKSPIN RAMP (turretServo, gamepad 2 bumpers, auto shot) ===================== */
    // How far the hood can move, as turretServo positions (0 to 1). Run "Hood Test" and copy its three numbers here.
    public static final double HOOD_MIN_POS   = 0.0;   // TODO measure with Hood Test: the smallest safe position
    public static final double HOOD_MAX_POS   = 1.0;   // TODO measure with Hood Test: the biggest safe position
    public static final double HOOD_UP_SIGN   = 1.0;   // TODO check with Hood Test: +1 = a bigger number raises the hood, -1 = lowers it
    public static final double HOOD_START_POS = (HOOD_MIN_POS + HOOD_MAX_POS) / 2; // where it jumps on the FIRST bumper press (it is not commanded at INIT)
    public static final double HOOD_SPEED     = 0.4;   // servo units per second in the TeleOps
    // Signal sent for 0 and 1. 500 to 2500 is a goBILDA servo's whole travel (about 300 degrees; the SDK's 600 to 2400 gives about 270).
    // Measure HOOD_* and the hood numbers in SHOT_TABLE again if you change these.
    public static final int HOOD_PULSE_MIN_US = 500, HOOD_PULSE_MAX_US = 2500;

    /* ===================== FLOWER RAMP (rampServo + rampServo2, gamepad 2 left trigger) ===================== */
    // Servo positions, 0 to 1. A SMALLER number is further DOWN. Find them with Ramp Test.
    // Spots saved on the hub by Ramp Test (A / Y) override the first two: press X in Ramp Test to delete them.
    public static final double FLOWER_RAMP_DOWN_POS = 0.43;  // all the way down (set 2026-12-28)
    public static final double FLOWER_RAMP_UP_POS   = 0.92;  // all the way up (set 2026-12-28)
    // The "(expir)" autos always use these two, never the saved spots.
    public static final double EXPIR_RAMP_DOWN_POS  = 0.43;  // while intaking
    public static final double EXPIR_RAMP_UP_POS    = 0.92;  // the rest of the time

    // How far the lowered ramp sticks out past the robot's front. A GUESS: lower it (Ramp Test), measure, and change this.
    public static final double FLOWER_RAMP_OUT_IN = 5;
    // The full autos stop with the robot's center this far from the FLOWER's wall (22 in). The ramp then drops in the open, 3 in short
    // of the FLOWER, and the robot reaches in. Closer than this, the ramp comes down on the FLOWER.
    public static final double FLOWER_STOP_IN = FieldMap.ROBOT_LENGTH_IN / 2 + FLOWER_RAMP_OUT_IN + 3 + FieldMap.FLOWER_DEPTH_IN;

    /* ===================== FLYWHEEL ===================== */
    public static final double FLYWHEEL_DIRECTION     = -1.0;  // 2026-12-28: spun backwards with 1.0 while RPM read positive (1.0 was right 2026-12-12). 1.0 = FORWARD, -1.0 = REVERSE
    // Flywheel (2026-12-12): goBILDA 72 mm, 15A durometer compliant wheel, belt-driven 1:1 from the motor, so wheel RPM =
    // motor RPM and the encoder ticks per wheel turn = ticks per motor-shaft turn. A counter wheel spins against the ball
    // to cut backspin; no extra motor is in the config, so it is assumed to ride the same belt (its drag is in K and tau).
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;  // goBILDA 5203 = 28 ticks per turn of the MOTOR shaft, so every RPM here is motor RPM. The gears after it do not change this
    public static final double FLYWHEEL_RPM_TOLERANCE = 100;   // "at speed" = within this many RPM of the target
    // Autos wait for the flywheel before Path 1: at least REV_MIN_MS, at most REV_TIMEOUT_MS.
    public static final double REV_MIN_MS     = 800;
    public static final double REV_TIMEOUT_MS = 3000;
    // Flywheel speed for every auto shot: the same as this percent in Red/Blue TeleOp (75% x 2500 = 1875 RPM). It already takes about 90% power, so going higher leaves little to recover with after a ball.
    // 2026-12-13: replaces the SHOT_TABLE lookup in the autos (the table's one row, 2700, was from the old wheel).
    public static final double AUTO_FLYWHEEL_PERCENT = 75;
    // The blocker is open and the intake runs this long per shot in the four full autos. Log flywheel_20261213_085636: 3 balls
    // reached the wheel 1.25, 3.25 and 4.04 s after feeding started, so the old 2 s shot only the first. That was with the
    // feeding motor and the old shooter: time it again with the blocker.
    public static final double AUTO_SHOOT_MS = 4500;
    // A drive in the four full autos gives up after AUTO_DRIVE_BASE_MS + its length at this average speed, so a blocked robot moves on.
    public static final double AUTO_DRIVE_BASE_MS  = 1500;
    public static final double AUTO_DRIVE_IN_PER_S = 20;

    /** Time limit in ms for an auto drive of this many inches. */
    public static double autoDriveLimitMs(double inches) {
        return AUTO_DRIVE_BASE_MS + 1000 * inches / AUTO_DRIVE_IN_PER_S;
    }
    // FlywheelPIDF gains (Red/Blue TeleOp, Turret Test and the four autos). F = power per target RPM, about 1 / max RPM.
    // Measured 2026-12-12 on the 72 mm compliant wheel (1:1 belt, counter wheel): K 4672 RPM at full power (at
    // FLYWHEEL_NOMINAL_VOLTS), tau 0.26 s, encoder noise +-42 RPM, loop 7 ms, ball dip 167 RPM at 2010 RPM.
    // Gains from flywheel-pidf-tuner.html with recovery time lambda = 0.1 s: kF = 1/K, kP = (tau/lambda - 1)/K.
    // kI: the tuner's kP/(20 tau) = 0.0000659 was too slow on the robot (test 3 logs 2026-12-12: the speed sat 50 to 90 RPM
    // under the target for 10+ s, because kF alone is about 0.04 power short at 2100 RPM). 0.0004 (integral time about
    // 0.85 s) closes that gap in under 2 s in a simulation of the measured plant, with no overshoot.
    // Checked 2026-12-13 (log flywheel_20261213_085636, counter rollers on), gains unchanged: K 5011 RPM at 12 V, tau 0.28 s. Test 3 at 2700 RPM:
    // rise 0.27 s, overshoot 41-64 RPM, steady error 0, noise +-20 RPM (one encoder step is 43 RPM), each ball dips to about
    // 1850 RPM and is back within 100 RPM in 0.18 s. Power needed = 0.090 + 0.000181 x RPM (at 12 V), so F alone is right at
    // 2700 and about 0.02 power short at 2100 (I makes that up in about 1 s).
    // The 'ball dip 167 RPM' above came from test 2's old 1 s window: that is the feeder pulling the battery down. Balls
    // reach the wheel 1.2-1.8 s after the trigger and dip it about 850 RPM; test 2 now watches 3 s.
    // Rerun Flywheel Tuner Data (tests 1 and 3) after any flywheel change.
    // (Older wheels: Nov 28 undershooter P 0.00346 I 0.0000865 F 0.000182, K 5495 tau 2.0 s;
    //  Nov 25 turret-era P 0.00135 I 0.0000833 F 0.00019, K 5261 tau 0.81 s.)
    // 2026-12-28: these gains are for the geared shooter (they match test 1 giving K about 2340, tau 0.77 s). Test 3 result not recorded yet.
    // The notes above are for the old shooter's P 0.000342, I 0.0004, F 0.000214.
    public static final double FLYWHEEL_P = 0.00285, FLYWHEEL_I = 0.00335, FLYWHEEL_D = 0;
    public static final double FLYWHEEL_F = 0.000428;
    // Battery volts that K (and so kF) was measured at. FlywheelPIDF scales kF by this / actual volts. Flywheel Tuner Data
    // shows K already converted to this voltage, so change it only if you change how you measure.
    public static final double FLYWHEEL_NOMINAL_VOLTS = 12.0;
    // The integral only changes when the RPM error is smaller than this (frozen outside: no spin-up windup, kept through a ball dip).
    public static final double FLYWHEEL_I_BAND_RPM = 300;
    // What the MOTOR really reaches at full power with the gears, belts and rollers on, not its 5400 no-load speed.
    // Logs 2026-12-27/28: 2200 to 2500 at 12 V (less on a low battery).
    // Power needed = 0.334 + 0.000275 x RPM (at 12 V). 100% in the TeleOps = this. Rerun test 1 (its K) after any shooter change.
    public static final double FLYWHEEL_MAX_RPM = 2500;
    // Tested shots for auto shot (Red / Blue TeleOp, gamepad 2 Y): {distance in inches, flywheel RPM, hood position}.
    // Distance = the "Distance" line on the Driver Hub (check it with a tape first). Hood = turretServo position; 0 = not measured, so
    // the hood is left alone. To add one: dial in the speed (D-pad) and hood (bumpers) until shots score, then copy the "SHOT_TABLE row" line.
    // Distances in between are blended, see ShotTable.java. Stay under about 2200 RPM: 1875 already takes about 85% power.
    // Test the shots again if PIVOT_*, SHAFT_AHEAD_IN (TurretAim) or the CELL positions (FieldMap) change: the distances come from them.
    // The autos do not use this, see AUTO_FLYWHEEL_PERCENT.
    public static final double[][] SHOT_TABLE = {
        // TODO no tested shots yet, so auto shot changes nothing. A row looks like this: {48.0, 2000, 0.550},
    };

    /* ===================== DRIVER CONTROLS ===================== */
    public static final double TURN_SCALE     = 0.6;  // right stick turn speed (1.0 = full)
    public static final double SLOW_DRIVE_SCALE = 0.4; // gamepad 1 left bumper: drive and turn at this fraction
    public static final double STICK_DEADZONE = 0.1;  // stick movement smaller than this is ignored
}

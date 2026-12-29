package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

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
    public static final double CLOSE_RED_START_X  = 61,  CLOSE_RED_START_Y  = 8,   CLOSE_RED_START_HEADING_DEG  = 90;
    public static final double CLOSE_BLUE_START_X = 83,  CLOSE_BLUE_START_Y = 136, CLOSE_BLUE_START_HEADING_DEG = 270;
    // Far starts: robot against the wall, so its center is half the robot length (9 in for an 18 in robot) out.
    // Were 142 / 2, which put the center inside the wall and shifted the whole auto about 7 in.
    public static final double FAR_RED_START_X    = 64,  FAR_RED_START_Y    = 135, FAR_RED_START_HEADING_DEG    = 270;
    public static final double FAR_BLUE_START_X   = 80,  FAR_BLUE_START_Y   = 9,   FAR_BLUE_START_HEADING_DEG   = 90;

    // TeleOp start. Used when no auto ran before it (practice), or when USE_AUTO_END_POSE is false.
    public static final double TELEOP_START_X = 72, TELEOP_START_Y = 12, TELEOP_START_HEADING_DEG = 90; // TODO: match where you place the robot
    // true: TeleOp starts from wherever the auto ended (saved in the auto's stop()), so the turret aim stays right.
    public static final boolean USE_AUTO_END_POSE = true;

    /** Where the last auto ended, or null. Set by every auto's stop(); read and cleared by the TeleOp. */
    public static Pose autoEndPose = null;

    public static void saveAutoEndPose(Pose p) {
        autoEndPose = new Pose(p.x(), p.y(), p.heading()); // copy, not the follower's live object
    }

    // Red / Blue TeleOp save their pose every loop. If TeleOp is started again within this many seconds (a restart during
    // a match) it carries on from there. After that it uses TELEOP_START_*: the robot was probably moved by hand.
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

    /** Forget every saved pose, so the next TeleOp starts at TELEOP_START_*. */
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
    public static final String FEEDING_MOTOR_NAME = "feedingmotor";  // Expansion Hub motor 1
    public static final String TURRET_MOTOR_NAME  = "turretmotor";   // Expansion Hub motor 0; spins the turret (Red/Blue TeleOp, IntakeTeleOp, Turret Test)
    public static final String RAMP_SERVO_NAME    = "rampServo";     // Expansion Hub servo 0; FlowerRamp.java drives it (it keeps its own SERVO_NAME) together with rampServo2 (Control Hub servo 0)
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
    // The code's limits are what protects the wires. 2026-12-28: 90 each way to test (were 31.9 left, 150 right).
    // The turret build guide lists hard stops at 41.9 left and 252.9 right, but the team says the turret has none: TODO check by
    // hand with the robot OFF how far it turns each way before a wire gets tight, then set these about 15 deg less.
    public static final double TURRET_MAX_LEFT_DEG   = 90.0;
    public static final double TURRET_MAX_RIGHT_DEG  = 90.0;
    public static final double TURRET_TICKS_PER_DEG  = 537.7 * 4.0 / 360.0; // 312 RPM motor, 1:4 reduction (same as Turret Test). Checked 2026-12-28: 90 deg = 540 ticks
    public static final double TURRET_DIRECTION      = -1.0;   // 2026-12-14: at +1.0 stick RIGHT turned the turret LEFT and the AprilTag aim ran away. Flips power AND encoder

    /* ===================== POWERS (-1 to 1; flip the sign if a part runs backwards) ===================== */
    public static final double INTAKE_MOTOR_POWER = -1.0;  // 2026-12-12: +1.0 pushed balls OUT of the front intake on the new hardware. +1.0 = flip back. (Feeding motor is FEED_POWER below, it was already right.)
    public static final double FEED_POWER         = -1.0;  // feeding motor while shooting

    /* ===================== BACKSPIN RAMP (turretServo, gamepad 2 bumpers) ===================== */
    public static final double BACKSPIN_START_POS = 0.5;   // TODO measure: where it jumps on the FIRST bumper press (it is not commanded at INIT)
    public static final double BACKSPIN_MIN_POS   = 0.0;   // TODO measure: lowest safe position
    public static final double BACKSPIN_MAX_POS   = 1.0;   // TODO measure: highest safe position
    public static final double BACKSPIN_SPEED     = 0.4;   // servo units per second while a bumper is held
    public static final double BACKSPIN_UP_SIGN   = 1.0;   // +1 = right bumper raises by INCREASING position; use -1.0 if it moves the wrong way

    /* ===================== FLOWER RAMP (rampServo + rampServo2, gamepad 2 left trigger) ===================== */
    // Servo positions, 0 to 1. A SMALLER number is further DOWN. Find them with Ramp Test.
    // Spots saved on the hub by Ramp Test (A / Y) override the first two: press X in Ramp Test to delete them.
    public static final double FLOWER_RAMP_DOWN_POS = 0.43;  // all the way down (set 2026-12-28)
    public static final double FLOWER_RAMP_UP_POS   = 0.92;  // all the way up (set 2026-12-28)
    // The "(expir)" autos always use these two, never the saved spots.
    public static final double EXPIR_RAMP_DOWN_POS  = 0.43;  // while intaking
    public static final double EXPIR_RAMP_UP_POS    = 0.92;  // the rest of the time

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
    // Feeder + intake run this long per shot in the four full autos. Log flywheel_20261213_085636: 3 balls reached the wheel
    // 1.25, 3.25 and 4.04 s after feeding started, so the old 2 s shot only the first. That was the old shooter: time it again.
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
    // NOT TESTED: the row is only the TeleOp start speed. The old {32, 2700} row was for a shooter that could reach 5000. Test shots, then fix it.
    // TeleOp shot table: {flat distance from the flywheel shaft to the CELL opening in inches, flywheel RPM,
    // ramp/hood position (unused for now)}. Distances in between are blended; past the first or last row the
    // TeleOp holds that row's RPM. Fill it from shot-table.html (~/Desktop/BioBuzz-Turret).
    // The autos pick their RPM here from their shooting spot's distance (shotRpm below). The TeleOps use the driver's
    // D-pad percent instead, like Turret Test. With only one row every distance gets that row's RPM.
    public static final double[][] SHOT_TABLE = {
        {32, 1875, 0},  // TODO test: flywheel shaft to CELL opening 32 in, 75% in Red TeleOp
    };

    /** Flywheel RPM for a flat distance (inches, flywheel shaft to CELL), blended between SHOT_TABLE rows. */
    public static double shotRpm(double distanceIn) {
        double[][] t = SHOT_TABLE;
        if (distanceIn <= t[0][0]) return t[0][1];
        for (int i = 1; i < t.length; i++) {
            if (distanceIn <= t[i][0]) {
                double f = (distanceIn - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return t[i - 1][1] + f * (t[i][1] - t[i - 1][1]);
            }
        }
        return t[t.length - 1][1]; // past the last row: hold its RPM
    }

    /* ===================== DRIVER CONTROLS ===================== */
    public static final double TURN_SCALE     = 0.6;  // right stick turn speed (1.0 = full)
    public static final double SLOW_DRIVE_SCALE = 0.4; // gamepad 1 left bumper: drive and turn at this fraction
    public static final double STICK_DEADZONE = 0.1;  // stick movement smaller than this is ignored
}

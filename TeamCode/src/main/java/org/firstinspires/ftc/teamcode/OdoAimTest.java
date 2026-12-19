package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Arrays;
import java.util.List;

/**
 * odoAimTest - Red TeleOp with the turret aiming itself at one fixed point on the field, using odometry only.
 * Every other control (drive, flywheel, intake, shooting, flower ramp, backspin ramp, ...) is exactly Red TeleOp's,
 * because this class extends RedTeleOp and only replaces updateTurret().
 *
 * HOW IT WORKS
 *   The Pinpoint gives the robot's x, y and heading. The angle from the robot to (AIM_X, AIM_Y) minus the robot
 *   heading is where the turret must point. The turret encoder is zeroed at INIT, so the turret must face straight
 *   ahead (the robot's front) when INIT is pressed, with the robot on the TeleOp start spot (72, 12, heading 90).
 *
 * WHERE THE AIM POINT CAME FROM
 *   2026-12-16: robot driven from the park corner start (72, 12) to under the HIVE read x -8.5, y 74.0 on the
 *   Driver Hub. The HIVE top is about 40 in above the turret: that matters for flywheel speed, not for the turret angle.
 *
 * TURRET ANGLES: + = RIGHT (clockwise from above), 0 = straight ahead at INIT, like the team build site
 *   (upgrade.torquetyrants.org/#turret), which lists the hard stops at -41.9 (left) and +252.9 (right).
 *   The aim picks the angle (or that angle +-360) that fits inside the allowed range and is nearest to where the turret is,
 *   so it goes the long way round when the short way is blocked. A target inside the blind zone (more than MAX_LEFT_DEG
 *   left and past MAX_RIGHT_DEG - 360) cannot be reached: the turret waits at the nearer limit and says OUT OF REACH.
 *
 * FIRST: MEASURE TICKS PER DEGREE (aim stays OFF until TICKS_MEASURED = true)
 *   1. Turret straight ahead, INIT, START. 2. Push the right stick RIGHT: the turret must turn RIGHT and "ticks" must go UP.
 *      If either is backwards, stop and tell the programmer. 3. Turn it exactly 90 degrees right (use a square), read
 *      "ticks". 4. Set TICKS_PER_DEG = ticks / 90 below and TICKS_MEASURED = true.
 *
 * APRILTAG DRIFT OFFSET (like the top teams: odometry always aims, the tags fix the drift)
 *   The turret always aims at the HIVE from odometry. When the webcam (on the turret) sees a HIVE CELL's tags, the
 *   difference between where the tags are and where odometry says the HIVE is becomes tagOffsetDeg. It is smoothed
 *   (TAG_BLEND) and KEPT when the tags leave view, so odometry drift stays corrected. Offsets bigger than
 *   MAX_TAG_OFFSET_DEG are ignored (wrong CELL or a bad read). Needs a working turret encoder and TICKS_MEASURED = true.
 *   Gamepad 2 LEFT STICK BUTTON clears the offset (back to odometry only).
 *
 * TURRET CONTROLS (the rest are Red TeleOp's, see RedTeleOp.java)
 *   Gamepad 2 RIGHT STICK BUTTON: aim ON / OFF (starts ON once TICKS_MEASURED is true)
 *   Gamepad 2 right stick X     : turn the turret by hand, ONLY while the aim is OFF (still kept inside the limits)
 */
@TeleOp(name = "odoAimTest")
public class OdoAimTest extends RedTeleOp {

    /* ---------------- AIM POINT (field inches, same coordinates as "Robot pose" on the Driver Hub) ---------------- */
    static final double AIM_X = -8.5;
    static final double AIM_Y = 74.0;

    /* ---------------- TURRET MEASUREMENTS (+ = right) ---------------- */
    // 2026-12-16: with RobotConfig's 537.7*4/360 the turret went about 180 deg when the code thought about 50, so this
    // number is wrong. Measure it (see the header), then set TICKS_MEASURED = true.
    static double TICKS_PER_DEG = TURRET_TICKS_PER_DEG;
    static final boolean TICKS_MEASURED = false;
    // Hard stops from the build site, minus a safety margin. MAX_RIGHT_DEG is also kept short for the wires: raise it
    // toward 247.9 only once the wires are long enough.
    static final double STOP_MARGIN_DEG = 5.0;
    static final double MAX_LEFT_DEG  = 41.9 - STOP_MARGIN_DEG;   // 36.9 deg left
    static final double MAX_RIGHT_DEG = 150.0;                    // TODO wires: hard stop is 252.9

    // Encoder watchdog: if the turret gets power but the ticks do not change for this long, the encoder is not counting
    // (2026-12-16: ticks stayed 0 at 90 deg left and right). Power is cut so the turret cannot pull the wires.
    static final double NO_COUNT_SECONDS = 0.5;
    // "Not counting" = less than MIN_COUNT_TICKS of change. A half-working encoder flickers between 0 and 1.
    static final int MIN_COUNT_TICKS = 5;
    int ticksAtPowerStart = 0;
    double poweredSince = -1;   // runtime when power started without the ticks changing, -1 = not powered
    boolean encoderDead = false;

    /* ---------------- APRILTAG DRIFT OFFSET ---------------- */
    static final List<String> HIVE_CELLS = Arrays.asList(HiveTags.CELLS); // any CELL in view; TODO: our alliance only
    static final double TAG_BLEND = 0.3;           // 0..1 per new tag reading: how fast the offset follows the tags
    static final double MAX_TAG_OFFSET_DEG = 30.0; // bigger = probably the wrong CELL, ignored
    HiveTags tags;
    double tagOffsetDeg = 0;   // + = right; tag direction minus odometry direction, kept when the tags leave view
    boolean tagOffsetSet = false;

    boolean aimOn = TICKS_MEASURED;
    boolean aimToggleReady = true;

    @Override
    public void init() {
        super.init();
        tags = new HiveTags(hardwareMap); // opens the "Webcam"; nothing moves
        telemetry.addLine(String.format("odoAimTest: turret aims at (%.1f, %.1f). Turret must face straight ahead now.", AIM_X, AIM_Y));
        if (!TICKS_MEASURED) telemetry.addLine("TICKS_PER_DEG not measured yet: aim is OFF. See OdoAimTest.java header.");
        telemetry.update();
    }

    @Override
    void updateTurret(Pose pose) {
        if (!gamepad2.right_stick_button) aimToggleReady = true;
        if (gamepad2.right_stick_button && aimToggleReady) {
            aimOn = TICKS_MEASURED && !aimOn; // stays OFF until measured
            aimToggleReady = false;
        }

        // Turret angle, + = RIGHT. TURRET_DIRECTION makes the encoder count up when the turret turns right.
        int ticks = turretMotor.getCurrentPosition();
        double turretDeg = ticks / TICKS_PER_DEG;

        // Angle from the turret pivot to the aim point, relative to the robot's front, + = right.
        double h = pose.heading();
        double px = pose.x() + TurretAim.PIVOT_FORWARD_IN * Math.cos(h) - TurretAim.PIVOT_LEFT_IN * Math.sin(h);
        double py = pose.y() + TurretAim.PIVOT_FORWARD_IN * Math.sin(h) + TurretAim.PIVOT_LEFT_IN * Math.cos(h);
        double dx = AIM_X - px;
        double dy = AIM_Y - py;
        double wantedRight = -wrapDeg(Math.toDegrees(Math.atan2(dy, dx)) - Math.toDegrees(h)); // field angles are + = left
        double distanceIn = Math.hypot(dx, dy);

        // AprilTag drift offset. The camera is on the turret, so the tags' direction from the robot's front is
        // turretDeg - bearingDeg (bearing is + = left). Only trusted with a working, measured encoder.
        if (gamepad2.left_stick_button) { tagOffsetDeg = 0; tagOffsetSet = false; }
        List<AprilTagDetection> detections = tags.detections();
        HiveTags.Cell cell = tags.bestCell(HIVE_CELLS, detections);
        String tagNote = "no tags in view";
        if (cell != null) {
            double seen = wrapDeg((turretDeg - cell.bearingDeg) - wantedRight);
            if (!TICKS_MEASURED || encoderDead) {
                tagNote = "tags seen, offset NOT used (encoder not measured / not counting)";
            } else if (Math.abs(seen) > MAX_TAG_OFFSET_DEG) {
                tagNote = String.format("tags say %.1f deg off: too big, ignored", seen);
            } else {
                tagOffsetDeg = tagOffsetSet ? tagOffsetDeg + TAG_BLEND * (seen - tagOffsetDeg) : seen;
                tagOffsetSet = true;
                tagNote = String.format("TAGS: %d of 4 %s", cell.tagsSeen, cell.name);
            }
        }
        wantedRight = wrapDeg(wantedRight + tagOffsetDeg);

        // Pick wanted, wanted+360 or wanted-360: inside the range and nearest the turret. None fits = blind zone.
        double target = Double.NaN;
        for (double c : new double[] {wantedRight, wantedRight + 360, wantedRight - 360}) {
            if (c >= -MAX_LEFT_DEG && c <= MAX_RIGHT_DEG && (Double.isNaN(target) || Math.abs(c - turretDeg) < Math.abs(target - turretDeg))) {
                target = c;
            }
        }
        boolean reachable = !Double.isNaN(target);
        if (!reachable) { // wait at whichever limit is the smaller turn away from the target direction
            double toLeft = Math.abs(wrapDeg(wantedRight + MAX_LEFT_DEG));
            double toRight = Math.abs(wrapDeg(wantedRight - MAX_RIGHT_DEG));
            target = toLeft < toRight ? -MAX_LEFT_DEG : MAX_RIGHT_DEG;
        }

        double power;
        String mode;
        if (aimOn) {
            power = -HiveTags.aimPower(target - turretDeg); // aimPower takes + = left; positive power turns RIGHT
            mode = !reachable ? "AIM ON, OUT OF REACH: turn the robot" : power == 0 ? "AIM ON, on target" : "AIM ON, aiming";
        } else if (Math.abs(gamepad2.right_stick_x) > TURRET_STICK_DEADZONE) {
            power = Math.signum(gamepad2.right_stick_x) * TURRET_MOTOR_POWER;
            mode = "AIM OFF, by hand";
        } else {
            power = 0;
            mode = TICKS_MEASURED ? "AIM OFF (R-stick button)" : "AIM OFF: measure TICKS_PER_DEG first";
        }
        // Never past the limits, also by hand.
        if ((power > 0 && turretDeg >= MAX_RIGHT_DEG) || (power < 0 && turretDeg <= -MAX_LEFT_DEG)) {
            power = 0;
            mode += " (at the limit)";
        }
        // Watchdog: power on but no tick change for NO_COUNT_SECONDS = encoder not counting. Stop until restart.
        if (power == 0) {
            poweredSince = -1;
        } else if (poweredSince < 0 || Math.abs(ticks - ticksAtPowerStart) >= MIN_COUNT_TICKS) {
            poweredSince = getRuntime();          // just started, or the encoder really moved: restart the clock
            ticksAtPowerStart = ticks;
        } else if (getRuntime() - poweredSince > NO_COUNT_SECONDS) {
            encoderDead = true;
        }
        if (encoderDead) {
            power = 0;
            mode = "STOPPED: turret encoder not counting (check the encoder cable on the turretmotor port)";
        }
        turretMotor.setPower(power);

        telemetry.addData("Turret", "%s, now %.1f deg, target %.1f deg (+ = right), power %.2f", mode, turretDeg, target, power);
        telemetry.addData("Turret ticks", "%d (TICKS_PER_DEG %.3f%s)", ticks, TICKS_PER_DEG, TICKS_MEASURED ? "" : ", NOT measured");
        telemetry.addData("Tag offset", "%.1f deg (%s)", tagOffsetDeg, tagNote);
        telemetry.addData("Aim point", "(%.1f, %.1f), %.1f in away, wanted %.1f deg (+ = right)", AIM_X, AIM_Y, distanceIn, wantedRight);
    }

    @Override
    public void stop() {
        super.stop();
        if (tags != null) tags.close();
    }

    /** Wraps an angle in degrees to -180..180. */
    static double wrapDeg(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }
}

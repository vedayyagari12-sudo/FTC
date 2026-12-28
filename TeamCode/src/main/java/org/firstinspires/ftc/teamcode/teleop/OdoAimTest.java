package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.HiveTags;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Arrays;
import java.util.List;

/**
 * odoAimTest - Red TeleOp with the turret aiming itself at the open CELL of the chosen HIVE, using odometry, with an
 * AprilTag drift offset. Every other control (drive, flywheel, intake, shooting, flower ramp, backspin ramp, ...) is
 * exactly Red TeleOp's, because this class extends RedTeleOp and only replaces updateTurret().
 *
 * HOW IT WORKS (like the top teams: odometry always aims, the tags fix the drift)
 *   1. Gamepad 2 LEFT STICK BUTTON picks the HIVE (RED or BLUE). It starts on START_HIVE.
 *   2. Only the OPEN CELL's tags can be seen from the floor, so the CELL whose tags the camera sees is the open one.
 *      Until a tag has been seen, the first CELL in HIVE_CELLS is a guess.
 *   3. The Pinpoint gives the robot's x, y and heading. The angle from the turret pivot to that CELL's opening, minus
 *      the robot heading, is where the turret must point.
 *   4. When the webcam (on the turret) sees the CELL's tags, the difference between where the tags are and where
 *      odometry says the CELL is becomes tagOffsetDeg. It is smoothed (TAG_BLEND) and KEPT when the tags leave view,
 *      so odometry drift stays corrected. Offsets bigger than MAX_TAG_OFFSET_DEG are ignored. Switching the hive clears it.
 *   The turret encoder is zeroed at INIT, so the turret must face straight ahead when INIT is pressed.
 *
 * TURRET ANGLES: + = RIGHT (clockwise from above), 0 = straight ahead at INIT, like the team build site
 *   (upgrade.torquetyrants.org/#turret), which lists the hard stops at -41.9 (left) and +252.9 (right).
 *   The aim picks the angle (or that angle +-360) that fits inside the allowed range and is nearest to where the turret is,
 *   so it goes the long way round when the short way is blocked. A target in the blind zone cannot be reached: the
 *   turret waits at the nearer limit and the Driver Hub says OUT OF REACH.
 *
 * BEFORE IT CAN AIM: the measurement checklist (encoder fixed, TICKS_PER_DEG measured, wire limits, CELL positions).
 *   The aim stays OFF until TICKS_MEASURED = true.
 *
 * TURRET CONTROLS (the rest are Red TeleOp's, see RedTeleOp.java)
 *   Gamepad 2 LEFT STICK BUTTON : switch HIVE (RED / BLUE)
 *   Gamepad 2 RIGHT STICK BUTTON: aim ON / OFF (starts ON once TICKS_MEASURED is true)
 *   Gamepad 2 right stick X     : turn the turret by hand, ONLY while the aim is OFF (still kept inside the limits)
 */
@TeleOp(name = "odoAimTest")
public class OdoAimTest extends RedTeleOp {

    /* ---------------- HIVES AND CELLS (field inches, same coordinates as "Robot pose" on the Driver Hub) ---------------- */
    // TODO (measurement checklist Part 7): put each CELL's opening point in CELL_AIM, then set CELLS_MEASURED = true.
    // Until then every CELL uses the point measured under the practice hive on 2026-12-16 (x -8.5, y 74.0).
    static final double OLD_X = -8.5, OLD_Y = 74.0;
    static final String[] HIVE_NAMES = {"RED", "BLUE"};
    static final String[][] HIVE_CELLS = {
            {"RED AUDIENCE", "RED SCORING"},
            {"BLUE AUDIENCE", "BLUE SCORING"},
    };
    // CELL_AIM[hive][cell] = {x, y} of the middle of that CELL's opening while it is the open one
    static final double[][][] CELL_AIM = {
            {{OLD_X, OLD_Y}, {OLD_X, OLD_Y}},   // RED:  AUDIENCE open, SCORING open
            {{OLD_X, OLD_Y}, {OLD_X, OLD_Y}},   // BLUE: AUDIENCE open, SCORING open
    };
    static final boolean CELLS_MEASURED = false;
    static final int START_HIVE = 1;           // 1 = BLUE (the practice hive), 0 = RED

    /* ---------------- TURRET MEASUREMENTS (+ = right) ---------------- */
    // 2026-12-16: with RobotConfig's 537.7*4/360 the turret went about 180 deg when the code thought about 50 (the encoder
    // was not counting). Measure it (checklist Part 3), then set TICKS_MEASURED = true.
    static double TICKS_PER_DEG = TURRET_TICKS_PER_DEG;
    static final boolean TICKS_MEASURED = false;
    // Hard stops from the build site, minus a safety margin. MAX_RIGHT_DEG is also kept short for the wires: set both from
    // the measured wire limits (checklist Part 4).
    static final double STOP_MARGIN_DEG = 5.0;
    static final double MAX_LEFT_DEG  = 41.9 - STOP_MARGIN_DEG;   // 36.9 deg left
    static final double MAX_RIGHT_DEG = 150.0;                    // TODO wires: hard stop is 252.9

    // Encoder watchdog: if the turret gets power but the ticks barely change for this long, the encoder is not counting
    // (2026-12-16: ticks stayed 0 at 90 deg left and right). Power is cut so the turret cannot pull the wires.
    static final double NO_COUNT_SECONDS = 0.5;
    // "Not counting" = less than MIN_COUNT_TICKS of change. A half-working encoder flickers between 0 and 1.
    static final int MIN_COUNT_TICKS = 5;
    int ticksAtPowerStart = 0;
    double poweredSince = -1;   // runtime when power started without the ticks changing, -1 = not powered
    boolean encoderDead = false;

    /* ---------------- APRILTAG DRIFT OFFSET ---------------- */
    static final double TAG_BLEND = 0.3;           // 0..1 per new tag reading: how fast the offset follows the tags
    static final double MAX_TAG_OFFSET_DEG = 30.0; // bigger = probably the wrong CELL, ignored
    HiveTags tags;
    double tagOffsetDeg = 0;   // + = right; tag direction minus odometry direction, kept when the tags leave view
    boolean tagOffsetSet = false;

    int hive = START_HIVE;
    int openCell = 0;           // index in HIVE_CELLS[hive] of the open CELL
    boolean openKnown = false;  // false = no tags seen yet, openCell is a guess
    boolean hiveToggleReady = true;

    boolean aimOn = TICKS_MEASURED;
    boolean aimToggleReady = true;

    @Override
    public void init() {
        super.init();
        tags = new HiveTags(hardwareMap); // opens the "Webcam"; nothing moves
        telemetry.addLine("odoAimTest: hive " + HIVE_NAMES[hive] + " (gamepad 2 left stick button switches). Turret must face straight ahead now.");
        if (!TICKS_MEASURED) telemetry.addLine("TICKS_PER_DEG not measured yet: aim is OFF.");
        if (!CELLS_MEASURED) telemetry.addLine("CELL positions not measured yet.");
        telemetry.update();
    }

    @Override
    void updateTurret(Pose pose) {
        if (!gamepad2.right_stick_button) aimToggleReady = true;
        if (gamepad2.right_stick_button && aimToggleReady) {
            aimOn = TICKS_MEASURED && !aimOn; // stays OFF until measured
            aimToggleReady = false;
        }
        // Gamepad 2 left stick button: switch hive. The open CELL and the tag offset start over.
        if (!gamepad2.left_stick_button) hiveToggleReady = true;
        if (gamepad2.left_stick_button && hiveToggleReady) {
            hive = 1 - hive;
            openCell = 0;
            openKnown = false;
            tagOffsetDeg = 0;
            tagOffsetSet = false;
            hiveToggleReady = false;
        }

        // Turret angle, + = RIGHT. TURRET_DIRECTION makes the encoder count up when the turret turns right.
        int ticks = turretMotor.getCurrentPosition();
        double turretDeg = ticks / TICKS_PER_DEG;

        // Which CELL of this hive is open: the one whose tags the camera sees (only the open CELL's tags are visible).
        List<AprilTagDetection> detections = tags.detections();
        List<String> hiveCells = Arrays.asList(HIVE_CELLS[hive]);
        HiveTags.Cell cell = tags.bestCell(hiveCells, detections);
        if (cell != null) {
            openCell = cell.name.equals(HIVE_CELLS[hive][1]) ? 1 : 0;
            openKnown = true;
        }
        double aimX = CELL_AIM[hive][openCell][0];
        double aimY = CELL_AIM[hive][openCell][1];

        // Angle from the turret pivot to the aim point, relative to the robot's front, + = right.
        double h = pose.heading();
        double px = pose.x() + TurretAim.PIVOT_FORWARD_IN * Math.cos(h) - TurretAim.PIVOT_LEFT_IN * Math.sin(h);
        double py = pose.y() + TurretAim.PIVOT_FORWARD_IN * Math.sin(h) + TurretAim.PIVOT_LEFT_IN * Math.cos(h);
        double dx = aimX - px;
        double dy = aimY - py;
        double wantedRight = -wrapDeg(Math.toDegrees(Math.atan2(dy, dx)) - Math.toDegrees(h)); // field angles are + = left
        double distanceIn = Math.hypot(dx, dy);

        // AprilTag drift offset. The camera is on the turret, so the tags' direction from the robot's front is
        // turretDeg - bearingDeg (bearing is + = left). Only trusted with a working, measured encoder.
        String tagNote = "no " + HIVE_NAMES[hive] + " tags in view";
        if (cell != null) {
            double seen = wrapDeg((turretDeg - cell.bearingDeg) - wantedRight);
            if (!TICKS_MEASURED || encoderDead) {
                tagNote = cell.name + " seen, offset NOT used (encoder not measured / not counting)";
            } else if (Math.abs(seen) > MAX_TAG_OFFSET_DEG) {
                tagNote = String.format("%s says %.1f deg off: too big, ignored", cell.name, seen);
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
        // Watchdog: power on but no real tick change for NO_COUNT_SECONDS = encoder not counting. Stop until restart.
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

        telemetry.addData("Hive", "%s (gamepad 2 L-stick button switches), open CELL: %s%s",
                HIVE_NAMES[hive], HIVE_CELLS[hive][openCell], openKnown ? " (seen)" : " (guess, no tags seen yet)");
        telemetry.addData("Turret", "%s, now %.1f deg, target %.1f deg (+ = right), power %.2f", mode, turretDeg, target, power);
        telemetry.addData("Turret ticks", "%d (TICKS_PER_DEG %.3f%s)", ticks, TICKS_PER_DEG, TICKS_MEASURED ? "" : ", NOT measured");
        telemetry.addData("Tag offset", "%.1f deg (%s)", tagOffsetDeg, tagNote);
        telemetry.addData("Aim point", "(%.1f, %.1f)%s, %.1f in away, wanted %.1f deg (+ = right)",
                aimX, aimY, CELLS_MEASURED ? "" : " NOT measured", distanceIn, wantedRight);
        tags.addTelemetry(telemetry, detections, hiveCells);
        telemetry.addData("Tag tilt (yaw pitch roll)", tagTilts(detections));
    }

    @Override
    public void stop() {
        super.stop();
        if (tags != null) tags.close();
    }

    /** "38: -2 14 1  39: ..." yaw, pitch and roll in degrees of every HIVE tag in view, for the tip check. */
    static String tagTilts(List<AprilTagDetection> detections) {
        StringBuilder sb = new StringBuilder();
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            if (s.ftcPose == null || s.id < HiveTags.FIRST_ID || s.id >= HiveTags.FIRST_ID + 4 * HiveTags.CELLS.length) continue;
            sb.append(String.format("%d: %.0f %.0f %.0f  ", s.id, s.ftcPose.yaw, s.ftcPose.pitch, s.ftcPose.roll));
        }
        return sb.length() == 0 ? "no HIVE tags in view" : sb.toString().trim();
    }

    /** Wraps an angle in degrees to -180..180. */
    static double wrapDeg(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }
}

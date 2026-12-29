package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.subsystems.AngleHistory;
import org.firstinspires.ftc.teamcode.subsystems.HiveTags;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;

/**
 * autoAimTest (Blue only) - Blue TeleOp with the turret aiming itself at the OPEN blue CELL at all times.
 * Every other control (drive, flywheel, intake, shooting, flower ramp, backspin ramp, ...) is exactly Blue TeleOp's,
 * because this class extends BlueTeleOp and only replaces updateTurret().
 *
 * The aim combines two sources:
 *   1. Odometry (always): the Pinpoint pose + the HIVE/CELL field positions in TurretAim.java give the turret angle
 *      to the CELL, even when no tag is in view.
 *   2. AprilTags (when visible): the camera rides on the turret, so the middle of the open CELL's tags (all of the 4
 *      in view, see HiveTags.java) says exactly how far off the turret is. The difference from the odometry angle is
 *      kept as a correction (tagOffsetDeg), so the aim stays right after the tags leave the view.
 *
 * WHICH CELL IS OPEN: the tags face the floor under each CELL, so only the open CELL's tags can be seen.
 * "BLUE SCORING" (tags 42-45) = the CELL away from the audience, "BLUE AUDIENCE" (tags 38-41) = the audience CELL.
 * Until a CELL has been seen, TurretAim's half-field rule picks. The turret stays inside
 * TurretGuard's limits, and stops if its encoder is not counting.
 *
 * TURRET CONTROLS (the rest are Blue TeleOp's, see RedTeleOp.java)
 *   Gamepad 2 right stick X      : turn the turret by hand (overrides the aim while pushed)
 *   Gamepad 2 LEFT STICK BUTTON  : forget the tag correction and the open CELL (back to odometry only)
 */
@TeleOp(name = "autoAimTest")
public class AutoAimTest extends BlueTeleOp {

    static final List<String> BLUE_CELLS = Arrays.asList("BLUE AUDIENCE", "BLUE SCORING");

    HiveTags tags;
    boolean openKnown = false; // a blue CELL has been seen, so openFar is real
    boolean openFar = false;   // true = "BLUE SCORING" (far) CELL is open
    boolean lastFar = false;   // the CELL aimed at in the last loop
    double tagOffsetDeg = 0;   // tag aim minus odometry aim, kept while the tags are out of view
    final AngleHistory offOdo = new AngleHistory(); // turret angle minus odometry aim, + = left

    @Override
    public void init() {
        super.init();                     // everything Blue TeleOp sets up, including the start pose and the turret motor
        tags = new HiveTags(hardwareMap);
        initNote = "autoAimTest: the turret aims at the open blue CELL by itself.";
    }

    @Override
    void updateTurret(Pose pose) {
        if (gamepad2.left_stick_button) { tagOffsetDeg = 0; openKnown = false; }

        List<AprilTagDetection> detections = tags.detections();
        HiveTags.Cell cell = tags.bestCell(BLUE_CELLS, detections);
        if (cell != null) {
            openFar = cell.name.equals("BLUE SCORING");
            openKnown = true;
        }
        boolean far = openKnown ? openFar : pose.y() >= 72;
        if (far != lastFar) offOdo.clear(); // the history was for the other CELL
        lastFar = far;
        TurretAim.Result odo = TurretAim.aim(pose.x(), pose.y(), pose.heading(), TurretAim.BLUE, far);

        // Turret angle, + = LEFT (counter-clockwise) like TurretAim. The encoder counts up turning RIGHT (positive power).
        int ticks = turretMotor.getCurrentPosition();
        double turretLeftDeg = -ticks / TURRET_TICKS_PER_DEG;
        // Past a limit odo.turretDeg is clamped, so the difference would be a false correction.
        offOdo.add(System.nanoTime(), odo.outOfRange ? Double.NaN : turretLeftDeg - odo.turretDeg);
        if (cell != null && tags.isNewFrame()) { // each frame once, with where the turret and robot were when it was taken
            double then = offOdo.at(cell.frameNanos);
            if (!Double.isNaN(then)) tagOffsetDeg = then + cell.bearingDeg;
        }
        double targetLeftDeg = Range.clip(odo.turretDeg + tagOffsetDeg, -TurretGuard.MAX_RIGHT_DEG, TurretGuard.MAX_LEFT_DEG);

        double power;
        String mode;
        if (Math.abs(gamepad2.right_stick_x) > TURRET_STICK_DEADZONE) {
            power = turretStickPower(gamepad2.right_stick_x);
            mode = "by hand";
        } else {
            power = HiveTags.aimPower(targetLeftDeg - turretLeftDeg, turretMotor.getVelocity() / TURRET_TICKS_PER_DEG); // positive power turns RIGHT
            mode = Math.abs(targetLeftDeg - turretLeftDeg) <= HiveTags.AIM_TOLERANCE_DEG ? "ON TARGET" : "aiming";
        }
        power = guard.limit(power, -turretLeftDeg, ticks, getRuntime()); // never past the limits, also by hand
        if (guard.atLimit) mode += " (at the limit)";
        if (guard.encoderDead) mode = TurretGuard.DEAD_MESSAGE;
        turretMotor.setPower(power);

        telemetry.addData("Turret", "%s, now %.1f deg, target %.1f deg (+ = left), power %.2f", mode, turretLeftDeg, targetLeftDeg, power);
        telemetry.addData("Aim source", cell != null
                ? String.format("TAGS: middle of %d of 4 %s tags (%s)", cell.tagsSeen, cell.name, cell.ids)
                : "odometry" + (tagOffsetDeg != 0 ? String.format(" + last tag correction %.1f deg", tagOffsetDeg) : ""));
        telemetry.addData("Open CELL", "%s%s", far ? "far (BLUE SCORING)" : "audience (BLUE AUDIENCE)",
                openKnown ? " - seen" : " - guessed from field half");
        telemetry.addData("Odometry aim", "%.1f deg%s, %.1f in to the CELL", odo.turretDeg, odo.outOfRange ? " (CLAMPED: turn the robot)" : "", odo.distanceIn);
        tags.addTelemetry(telemetry, detections, BLUE_CELLS);
    }

    @Override
    public void stop() {
        super.stop();
        if (tags != null) tags.close();
    }
}

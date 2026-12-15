package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * autoAimTest (Blue only) - keeps the turret pointed at the OPEN blue CELL at all times, by combining two sources:
 *
 *   1. Odometry (always): the Pinpoint pose from Pedro + the HIVE/CELL field positions in TurretAim.java give the
 *      turret angle to the CELL, even when no tag is in view.
 *   2. AprilTags (when visible): the camera rides on the turret, so the open CELL's cluster bearing says exactly how
 *      far off the turret is. The difference between that and the odometry angle is kept as a correction
 *      (tagOffsetDeg), so the aim stays right after the tags leave the view.
 *
 * WHICH CELL IS OPEN: the BioBuzz tags sit under each CELL facing the floor (Competition Manual 9.9), so only the open,
 * upward-facing CELL's cluster can be seen. "BLUE SCORING" (tags 42-45) = the CELL away from the audience,
 * "BLUE AUDIENCE" (tags 38-41) = the audience CELL. Until a cluster has been seen, the half-field rule in TurretAim picks.
 *
 * Camera, tag library and turret limits are the same as AprilTag Testing (this class extends AprilTagTestingBlue).
 * TurretAim clamps the odometry angle to its own TURRET_LIMIT_DEG (90); the tag correction can go to TURRET_MAX_DEG.
 *
 * CONTROLS
 *   Gamepad 1 sticks        : drive / turn
 *   Gamepad 2 right stick X : turn the turret by hand (overrides the aim while pushed)
 *   Gamepad 2 Y             : auto-aim ON / OFF (starts ON)
 *   Gamepad 2 X             : forget the tag correction and the open CELL (back to odometry only)
 * Start the robot at the TeleOp start pose (or right after an auto) with the turret facing straight ahead.
 */
@TeleOp(name = "autoAimTest")
public class AutoAimTest extends AprilTagTestingBlue {

    boolean openKnown = false; // a blue cluster has been seen, so openFar is real
    boolean openFar = false;   // true = "BLUE SCORING" (far) CELL is open
    double tagOffsetDeg = 0;   // tag aim minus odometry aim, kept while the tags are out of view
    boolean xReady = true;

    @Override
    public void init() {
        super.init();
        // Same start as Red/Blue TeleOp: where the auto ended, otherwise the TeleOp start pose.
        boolean fromAuto = USE_AUTO_END_POSE && autoEndPose != null;
        Pose start = fromAuto ? autoEndPose : new Pose(TELEOP_START_X, TELEOP_START_Y, Math.toRadians(TELEOP_START_HEADING_DEG));
        autoEndPose = null;
        follower.setPose(start);
        telemetry.addData("Start pose", "%s: x %.1f  y %.1f  heading %.0f deg", fromAuto ? "from auto" : "TeleOp start",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
    }

    @Override
    public void loop() {
        /* -------- DRIVE (gamepad1) -------- */
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * TURN_SCALE);
        follower.update();
        Pose pose = follower.pose();

        /* -------- BUTTONS -------- */
        if (!gamepad2.y) yReady = true;
        if (gamepad2.y && yReady) { autoAim = !autoAim; yReady = false; }
        if (!gamepad2.x) xReady = true;
        if (gamepad2.x && xReady) { tagOffsetDeg = 0; openKnown = false; xReady = false; }

        /* -------- AIM: odometry, corrected by the tags -------- */
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagClusterDetection cell = bestHiveCluster(detections);
        if (cell != null) {
            openFar = cell.metadata.name.equals("BLUE SCORING");
            openKnown = true;
        }
        boolean far = openKnown ? openFar : pose.y() >= 72;
        TurretAim.Result odo = TurretAim.aim(pose.x(), pose.y(), pose.heading(), TurretAim.BLUE, far);

        // Turret angle, + = LEFT (counter-clockwise) like TurretAim. The encoder counts up turning RIGHT (positive power).
        double turretLeftDeg = -turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        if (cell != null) tagOffsetDeg = (turretLeftDeg + cell.ftcPose.bearing) - odo.turretDeg;
        double targetLeftDeg = Range.clip(odo.turretDeg + tagOffsetDeg, -TURRET_MAX_DEG, TURRET_MAX_DEG);

        /* -------- TURRET -------- */
        double power;
        String mode;
        if (Math.abs(gamepad2.right_stick_x) > TURRET_STICK_DEADZONE) {
            power = Math.signum(gamepad2.right_stick_x) * TURRET_MOTOR_POWER;
            mode = "by hand";
        } else if (autoAim) {
            power = aimPower(targetLeftDeg - turretLeftDeg); // positive power turns RIGHT
            mode = power == 0 ? "ON TARGET" : "aiming";
        } else {
            power = 0;
            mode = "auto-aim OFF";
        }
        if ((power > 0 && -turretLeftDeg >= TURRET_MAX_DEG) || (power < 0 && -turretLeftDeg <= -TURRET_MAX_DEG)) {
            power = 0;
            mode += " (at the limit)";
        }
        turretMotor.setPower(power);

        /* -------- TELEMETRY -------- */
        telemetry.addData("Turret", "%s, now %.1f deg, target %.1f deg (+ = left), power %.2f", mode, turretLeftDeg, targetLeftDeg, power);
        telemetry.addData("Aim source", cell != null ? "TAGS (" + cell.metadata.name + ", " + cell.percentClusterFound + "% seen)"
                : "odometry" + (tagOffsetDeg != 0 ? String.format(" + last tag correction %.1f deg", tagOffsetDeg) : ""));
        telemetry.addData("Open CELL", "%s%s", far ? "far (BLUE SCORING)" : "audience (BLUE AUDIENCE)",
                openKnown ? " - seen" : " - guessed from field half");
        telemetry.addData("Odometry aim", "%.1f deg%s, %.1f in to the CELL", odo.turretDeg, odo.outOfRange ? " (CLAMPED: turn the robot)" : "", odo.distanceIn);
        telemetry.addData("Robot pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        addTagTelemetry(detections);
        telemetry.update();
    }
}

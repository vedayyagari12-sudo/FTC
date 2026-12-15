package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

import android.util.Size;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Arrays;
import java.util.List;

/**
 * AprilTag Testing (Red) - reads the HIVE AprilTags with the "Webcam" camera and turns the turret to center on the
 * HIVE opening. AprilTagTestingBlue extends this class; only the HIVE it aims at differs.
 *
 * TAGS (BioBuzz game library in FTC SDK 12.0, AprilTagGameDatabase.getBioBuzzTagLibrary()):
 *   Each HIVE has two CELL openings, each marked by a cluster of 4 tags (36h11, 3.25 in), so 8 tags per HIVE:
 *     RED  HIVE: "RED SCORING"  = IDs 30-33,  "RED AUDIENCE"  = IDs 34-37
 *     BLUE HIVE: "BLUE AUDIENCE" = IDs 38-41, "BLUE SCORING"  = IDs 42-45
 *   The SDK combines the tags of a cluster into one detection whose target is the cluster origin (the opening), so
 *   even 1 of the 4 tags is enough. The turret aims at the cluster origin's bearing.
 *
 * ASSUMES the camera rides on the turret and looks where the shooter shoots. Bearing 0 = opening straight ahead.
 *
 * CONTROLS
 *   Gamepad 1 left stick / right stick : drive / turn (Pedro, same as Red TeleOp)
 *   Gamepad 2 right stick X            : turn the turret by hand (overrides the auto-centering while pushed)
 *   Gamepad 2 Y                        : auto-centering ON / OFF (starts ON)
 * The turret encoder is zeroed at INIT (turret facing the start) and never turns past TURRET_MAX_DEG each way.
 */
@TeleOp(name = "AprilTag Testing Red")
public class AprilTagTestingRed extends OpMode {

    /* ---------------- CAMERA (goBILDA global shutter, 1280x800, up to 100 fps, 70 degree FOV) ---------------- */
    static final String CAMERA_NAME = "Webcam";            // must match the Robot Controller config (USB)
    static final int CAMERA_WIDTH = 1280, CAMERA_HEIGHT = 800;
    // No calibration file exists for this camera, so the lens model comes from the field of view.
    // TODO confirm: 70 is taken as the HORIZONTAL FOV. If it is the diagonal FOV, use 61 here (70 diagonal on a 16:10 sensor).
    static final double CAMERA_HFOV_DEG = 70.0;
    static final double FOCAL_PX = (CAMERA_WIDTH / 2.0) / Math.tan(Math.toRadians(CAMERA_HFOV_DEG / 2)); // about 914

    /* ---------------- AUTO-CENTERING (tune on the robot) ---------------- */
    static final double AIM_TOLERANCE_DEG = 1.5;  // "centered" when the opening is within this many degrees
    static final double AIM_KP            = 0.008; // turret power per degree off center
    static final double AIM_MIN_POWER     = 0.10; // smallest power that still turns the turret; raise it if the turret stops short
    static final double AIM_MAX_POWER     = 0.20; // keep it slow: the camera lags the turret by a frame or two

    // The two CELL clusters on this alliance's HIVE. AprilTagTestingBlue overrides these two.
    List<String> hiveClusters() { return Arrays.asList("RED SCORING", "RED AUDIENCE"); }
    String allianceName() { return "Red"; }

    /* ---------------- HARDWARE ---------------- */
    VisionPortal visionPortal;
    AprilTagProcessor aprilTag;
    DcMotorEx turretMotor;
    Follower follower;

    boolean autoAim = true;
    boolean yReady = true;

    @Override
    public void init() {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary()) // BioBuzz HIVE clusters
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(FOCAL_PX, FOCAL_PX, CAMERA_WIDTH / 2.0, CAMERA_HEIGHT / 2.0)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG) // YUY2 cannot carry 1280x800 at a useful frame rate over USB 2
                .addProcessor(aprilTag)
                .build();

        turretMotor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turretMotor.setDirection(TURRET_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // the turret must face the start when INIT is pressed
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setPower(0);

        follower = Constants.create(hardwareMap); // Pedro 3, drive only

        telemetry.addLine("AprilTag Testing " + allianceName() + " ready. Turret must face straight ahead now. "
                + "Aims at " + hiveClusters() + ". GP2: right stick X turret by hand, Y auto-centering on/off.");
        telemetry.update();
    }

    @Override
    public void loop() {
        /* -------- DRIVE (gamepad1), same as Red TeleOp -------- */
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * TURN_SCALE);
        follower.update();

        /* -------- READ THE TAGS -------- */
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagClusterDetection target = bestHiveCluster(detections);

        /* -------- TURRET -------- */
        if (!gamepad2.y) yReady = true;
        if (gamepad2.y && yReady) {
            autoAim = !autoAim;
            yReady = false;
        }
        double turretDeg = turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        double stickX = gamepad2.right_stick_x;
        double power;
        String mode;
        if (Math.abs(stickX) > TURRET_STICK_DEADZONE) {
            power = Math.signum(stickX) * TURRET_MOTOR_POWER;
            mode = "by hand";
        } else if (autoAim && target != null) {
            power = aimPower(target.ftcPose.bearing);
            mode = power == 0 ? "CENTERED" : "centering";
        } else {
            power = 0;
            mode = autoAim ? "no HIVE tags in view" : "auto-centering OFF";
        }
        if ((power > 0 && turretDeg >= TURRET_MAX_DEG) || (power < 0 && turretDeg <= -TURRET_MAX_DEG)) {
            power = 0; // at the turret limit
            mode += " (at the limit)";
        }
        turretMotor.setPower(power);

        /* -------- TELEMETRY -------- */
        telemetry.addData("Turret", "%s, %.0f deg from start, power %.2f", mode, turretDeg, power);
        if (target != null) {
            telemetry.addData("Target", "%s: bearing %.1f deg (+ = left), range %.1f in, %d%% of its tags seen",
                    target.metadata.name, target.ftcPose.bearing, target.ftcPose.range, target.percentClusterFound);
        } else {
            telemetry.addData("Target", "none");
        }
        addTagTelemetry(detections);
        telemetry.update();
    }

    /** Driver Hub lines for everything the camera sees right now: one headline, then one line per cluster / tag. */
    void addTagTelemetry(List<AprilTagDetection> detections) {
        telemetry.addData("AprilTags", detections.isEmpty() ? "none in view" : "SEEN: " + detections.size());
        for (AprilTagDetection d : detections) {
            String where = d.ftcPose == null ? "" : String.format(", %.1f in away, bearing %.1f deg (+ = left)", d.ftcPose.range, d.ftcPose.bearing);
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                telemetry.addLine(String.format("  cluster %s, %d%% of its tags%s%s", c.metadata.name, c.percentClusterFound, where,
                        hiveClusters().contains(c.metadata.name) ? "  <- our HIVE" : ""));
            } else {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                telemetry.addLine(String.format("  tag %d%s%s", s.id, s.metadata == null ? " (not in the library)" : "", where));
            }
        }
        telemetry.addData("Camera", "%s, %.0f fps", visionPortal.getCameraState(), visionPortal.getFps());
    }

    /**
     * Our HIVE's CELL cluster with the most of its tags in view, or null. The tags sit under each CELL facing the floor,
     * so only the OPEN (upward-facing) CELL's cluster can be seen.
     */
    AprilTagClusterDetection bestHiveCluster(List<AprilTagDetection> detections) {
        AprilTagClusterDetection best = null;
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                if (c.ftcPose != null && hiveClusters().contains(c.metadata.name)
                        && (best == null || c.percentClusterFound > best.percentClusterFound)) {
                    best = c;
                }
            }
        }
        return best;
    }

    /** Turret power that turns toward an opening at this bearing (degrees, + = left). 0 when centered. */
    static double aimPower(double bearingDeg) {
        if (Math.abs(bearingDeg) <= AIM_TOLERANCE_DEG) return 0;
        double magnitude = Range.clip(Math.abs(bearingDeg) * AIM_KP, AIM_MIN_POWER, AIM_MAX_POWER);
        return bearingDeg > 0 ? -magnitude : magnitude; // positive turret power turns RIGHT (clockwise), as in Red TeleOp
    }

    @Override
    public void stop() {
        if (turretMotor != null) turretMotor.setPower(0);
        if (follower != null) { follower.stop(); follower.update(); }
        if (visionPortal != null) visionPortal.close();
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * HiveTags - the "Webcam" camera and the BioBuzz HIVE AprilTags. Used by Red/Blue TeleOp, their Odo Tests, odoAimTest and AprilTag Testing.
 *
 * Each HIVE CELL has a row of 4 AprilTags (36h11, 3.25 in) on its underside, facing the floor (Competition Manual 9.9):
 *   RED SCORING = 30-33, RED AUDIENCE = 34-37, BLUE AUDIENCE = 38-41, BLUE SCORING = 42-45.
 * The OPEN (raised) CELL's tags face the robots on its own half of the field. From there the lowered CELL's tags can show too, under
 * the crossbar (worked out from the manual's drawings), so Red/Blue TeleOp only ask for the CELL they aim at.
 *
 * Every tag is read on its own. (The SDK's built-in cluster mode only reports one combined result per CELL.) The aim
 * point is the MIDDLE of the CELL's row: with 2 or more of its tags in view, a line is fitted through their positions
 * in the image against where each sits on the row, and the middle of that line is the target.
 */
public class HiveTags {

    /* ---------------- CAMERA (Arducam OV9782, global shutter, 1280x800 sensor, MJPEG up to 120 fps) ---------------- */
    static final String CAMERA_NAME = "Webcam";            // must match the Robot Controller config (USB)
    // Sizes it supports: 1280x800, 1280x720, 800x600, 640x480, 320x240 (any other size fails at INIT). At 1280x800 the hub only
    // managed 10 fps: unpacking and searching the pictures is the slow part, not the camera.
    static final int CAMERA_WIDTH = 640, CAMERA_HEIGHT = 480;
    // No calibration file exists for this camera, so the lens model comes from the field of view.
    // TODO confirm: 70 is taken as the HORIZONTAL FOV. If it is the diagonal FOV, use 61 here (70 diagonal on a 16:10 sensor).
    static final double CAMERA_HFOV_DEG = 70.0;
    // The 70 degrees is for the full 1280 px width (914 px). ASSUMES 640x480 is the full 800 px height scaled down (x 0.6).
    // TODO check: tape-measure camera to tags against the distance on the Driver Hub. If that is wrong, scale this by real / shown.
    static final double FOCAL_PX = (1280 / 2.0) / Math.tan(Math.toRadians(CAMERA_HFOV_DEG / 2)) * CAMERA_HEIGHT / 800; // about 548
    // The camera sits this far to the RIGHT of the flywheel, seen from behind the shooter (measured 2026-12-28: 4 cm, same height).
    // Centering the camera would point the shooter to the side (3 deg at 30 in), so bearingDeg is corrected for it.
    // ASSUMES the camera points the same way as the shooter. Negative = camera on the left.
    static final double CAMERA_RIGHT_IN = 4 / 2.54;
    // 1 = search the full-resolution image: finds small, far or tilted tags, but gives fewer frames per second.
    // Raise to 2 if the "Camera" telemetry fps is too low; lower numbers find more of the 4 tags.
    // At 1280x800: 1 gave 4.4 fps with pictures 0.22 s old, 2 gave 10 fps and 0.11 s.
    static final float DECIMATION = 1.5f;
    static final double NO_PICTURE_SECONDS = 3; // no picture for this long: restart the camera stream

    /* ---------------- HIVE TAGS (SDK 12.0 BioBuzz cluster layout) ---------------- */
    static final double TAG_SIZE_IN = 3.25;
    public static final String[] CELLS = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
    public static final int FIRST_ID = 30;                         // CELLS[i] has tags FIRST_ID + 4*i ... + 3
    static final double[] SLOT_IN = {-6.5, -2.75, 2.75, 6.5}; // where each of the 4 tags sits along the row; the middle is 0

    /* ---------------- TURRET CENTERING (tune on the robot) ---------------- */
    public static final double AIM_TOLERANCE_DEG = 1.5;  // "centered" when the target is within this many degrees
    static final double AIM_KP            = 0.03;  // turret power per degree off center
    static final double AIM_KD            = 0.002; // power taken off per deg/s of turret speed: raise it if the turret swings past the target
    static final double AIM_MIN_POWER     = 0.13; // (0.10 only turned it about 10 deg/s) smallest power that still turns the turret; raise it if the turret stops short
    static final double AIM_MAX_POWER     = 0.60; // top aiming speed. TurretGuard still slows it near the limits
    static final double AIM_STOPPED_DEG_S = 15;   // AIM_MIN_POWER is only for getting going: not used above this speed

    final VisionPortal portal;
    final AprilTagProcessor processor;

    /** What the camera sees of one CELL right now. */
    public static class Cell {
        public String name;
        public int tagsSeen;          // how many of its 4 tags are in view
        public String ids = "";       // which ones, for telemetry
        public double bearingDeg;     // from where the SHOOTER points to the middle of the row, + = left
        public double rangeIn;        // average distance to its tags
        public long frameNanos;       // when the picture was taken (System.nanoTime() clock), for AngleHistory
    }

    public HiveTags(HardwareMap hardwareMap) {
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (int c = 0; c < CELLS.length; c++) {
            for (int k = 0; k < 4; k++) {
                library.addTag(FIRST_ID + 4 * c + k, CELLS[c] + " tag " + (k + 1), TAG_SIZE_IN, DistanceUnit.INCH);
            }
        }
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(library.build())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(FOCAL_PX, FOCAL_PX, CAMERA_WIDTH / 2.0, CAMERA_HEIGHT / 2.0)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();
        processor.setDecimation(DECIMATION);
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG) // the camera's YUY2 modes only do 10 fps
                .addProcessor(processor)
                .build();
    }

    private List<AprilTagDetection> latest = new ArrayList<>();
    private boolean newFrame = false;

    /** The tags in the latest camera frame. Call once per loop. Loops are faster than the camera, so check isNewFrame(). */
    public List<AprilTagDetection> detections() {
        List<AprilTagDetection> fresh = processor.getFreshDetections(); // null = no new frame since the last call
        newFrame = fresh != null;
        if (newFrame) {
            latest = fresh;
            lastPictureNanos = System.nanoTime();
        } else if (secondsWithoutPicture() > NO_PICTURE_SECONDS) {
            latest = new ArrayList<>(); // too old to use
            restartIfStuck();
        }
        return latest;
    }

    // 2026-12-28: in 5 of 10 recorded runs the camera sent no pictures at all. Restart its stream when that happens.
    private long lastPictureNanos = System.nanoTime(), lastRestartNanos = System.nanoTime();
    private int restarts = 0;

    private double secondsWithoutPicture() {
        return (System.nanoTime() - lastPictureNanos) / 1e9;
    }

    /** Stops the stream, and starts it again in a later loop when the camera is ready. Both run in the background. */
    private void restartIfStuck() {
        try {
            VisionPortal.CameraState state = portal.getCameraState();
            if (state == VisionPortal.CameraState.STREAMING && (System.nanoTime() - lastRestartNanos) / 1e9 > NO_PICTURE_SECONDS) {
                lastRestartNanos = System.nanoTime();
                restarts++;
                portal.stopStreaming();
            } else if (state == VisionPortal.CameraState.CAMERA_DEVICE_READY) {
                lastRestartNanos = System.nanoTime();
                portal.resumeStreaming();
            }
        } catch (RuntimeException e) {
            // The SDK throws if the camera changed state in between (cable pulled out). Never stop a match TeleOp for that:
            // the turret aims from odometry, and cameraProblem() tells the drivers.
        }
    }

    /** "" while pictures arrive, otherwise what is wrong, for the Driver Hub. */
    public String cameraProblem() {
        double s = secondsWithoutPicture();
        if (s < NO_PICTURE_SECONDS) return "";
        return String.format("NO CAMERA PICTURES for %.0f s (%s, restarted %d times). Check the camera cable.", s, portal.getCameraState(), restarts);
    }

    /** True if the last detections() call returned a frame not seen before. Only then is it a new reading to aim with. */
    public boolean isNewFrame() {
        return newFrame;
    }

    /** The CELL among these names with the most of its tags in view, or null if none is in view. */
    public Cell bestCell(List<String> cellNames, List<AprilTagDetection> detections) {
        Cell best = null;
        for (String name : cellNames) {
            Cell c = cell(name, detections);
            if (c != null && (best == null || c.tagsSeen > best.tagsSeen)) best = c;
        }
        return best;
    }

    /** One CELL from the current detections, or null if none of its tags is in view. */
    Cell cell(String name, List<AprilTagDetection> detections) {
        int first = -1;
        for (int c = 0; c < CELLS.length; c++) if (CELLS[c].equals(name)) first = FIRST_ID + 4 * c;
        double[] slots = new double[4], columns = new double[4];
        Cell cell = new Cell();
        cell.name = name;
        double rangeSum = 0;
        int ranges = 0;
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            int slot = s.id - first;
            if (slot < 0 || slot > 3) continue;
            slots[cell.tagsSeen] = SLOT_IN[slot];
            columns[cell.tagsSeen] = s.center.x;
            cell.tagsSeen++;
            cell.frameNanos = s.frameAcquisitionNanoTime;
            cell.ids += (cell.ids.isEmpty() ? "" : " ") + s.id;
            if (s.ftcPose != null) { rangeSum += s.ftcPose.range; ranges++; }
        }
        if (cell.tagsSeen == 0) return null;
        cell.rangeIn = ranges > 0 ? rangeSum / ranges : Double.NaN;
        cell.bearingDeg = shooterBearingDeg((CAMERA_WIDTH / 2.0 - rowMiddleColumn(slots, columns, cell.tagsSeen)) / FOCAL_PX, cell.rangeIn);
        return cell;
    }

    /**
     * Image column (pixels) of the middle of the tag row. Fits column = middle + slope * slot through the n tags seen.
     * With one tag the row direction is unknown, so it returns that tag's column.
     */
    static double rowMiddleColumn(double[] slots, double[] columns, int n) {
        if (n == 1) return columns[0];
        double sx = 0, su = 0, sxx = 0, sxu = 0;
        for (int i = 0; i < n; i++) { sx += slots[i]; su += columns[i]; sxx += slots[i] * slots[i]; sxu += slots[i] * columns[i]; }
        double denom = n * sxx - sx * sx;            // never 0: the tags in view sit at different slots
        double slope = (n * sxu - sx * su) / denom;
        return (su - slope * sx) / n;
    }

    /**
     * Bearing of the target from the shooter, + = left. tanLeft = how far left of the camera's center line the target is, divided
     * by its distance. The shooter's line runs CAMERA_RIGHT_IN to the left of the camera's.
     */
    static double shooterBearingDeg(double tanLeft, double rangeIn) {
        double shift = rangeIn > 0 ? CAMERA_RIGHT_IN / rangeIn : 0; // unknown distance (NaN): no correction
        return Math.toDegrees(Math.atan(tanLeft - shift));
    }

    /**
     * Turret power that turns toward a target this many degrees off (+ = left). 0 when centered. Positive power = RIGHT.
     * turretDegPerSec = how fast the turret turns now, + = RIGHT. It eases off early so the turret does not swing past.
     */
    public static double aimPower(double offDeg, double turretDegPerSec) {
        if (Math.abs(offDeg) <= AIM_TOLERANCE_DEG) return 0;
        double right = offDeg > 0 ? -1 : 1;                 // the way to turn
        double speed = turretDegPerSec * right;             // + = already turning that way
        double magnitude = Math.abs(offDeg) * AIM_KP - speed * AIM_KD;
        if (speed < AIM_STOPPED_DEG_S) magnitude = Math.max(magnitude, AIM_MIN_POWER);
        return right * Range.clip(magnitude, 0, AIM_MAX_POWER); // 0 = the motor brakes
    }

    /** Driver Hub lines for everything the camera sees: a headline, one line per CELL in view, then any other tag. */
    public void addTelemetry(Telemetry telemetry, List<AprilTagDetection> detections, List<String> ourCells) {
        telemetry.addData("AprilTags", detections.isEmpty() ? "none in view" : "SEEN: " + detections.size());
        for (String name : CELLS) {
            Cell c = cell(name, detections);
            if (c == null) continue;
            telemetry.addLine(String.format("  %s: %d of 4 tags (%s), shooter off by %.1f deg (+ = left), %.0f in%s",
                    c.name, c.tagsSeen, c.ids, c.bearingDeg, c.rangeIn, ourCells.contains(c.name) ? "  <- our HIVE" : ""));
        }
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                if (s.id < FIRST_ID || s.id >= FIRST_ID + 4 * CELLS.length) telemetry.addLine("  tag " + s.id + " (not a HIVE tag)");
            }
        }
        telemetry.addData("Camera", "%s, %.0f fps", portal.getCameraState(), portal.getFps());
        if (!cameraProblem().isEmpty()) telemetry.addLine(cameraProblem());
    }

    public void close() {
        portal.close();
    }
}

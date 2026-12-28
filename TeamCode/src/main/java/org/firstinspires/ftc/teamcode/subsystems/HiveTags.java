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
 * HiveTags - the "Webcam" camera and the BioBuzz HIVE AprilTags. Used by AprilTag Testing Red/Blue and autoAimTest.
 *
 * Each HIVE CELL has a row of 4 AprilTags (36h11, 3.25 in) on its underside, facing the floor (Competition Manual 9.9):
 *   RED SCORING = 30-33, RED AUDIENCE = 34-37, BLUE AUDIENCE = 38-41, BLUE SCORING = 42-45.
 * Only the OPEN (upward-facing) CELL's tags can be seen from the floor.
 *
 * Every tag is read on its own. (The SDK's built-in cluster mode only reports one combined result per CELL.) The aim
 * point is the MIDDLE of the CELL's row: with 2 or more of its tags in view, a line is fitted through their positions
 * in the image against where each sits on the row, and the middle of that line is the target.
 */
public class HiveTags {

    /* ---------------- CAMERA (goBILDA global shutter, 1280x800, up to 100 fps, 70 degree FOV) ---------------- */
    static final String CAMERA_NAME = "Webcam";            // must match the Robot Controller config (USB)
    static final int CAMERA_WIDTH = 1280, CAMERA_HEIGHT = 800;
    // No calibration file exists for this camera, so the lens model comes from the field of view.
    // TODO confirm: 70 is taken as the HORIZONTAL FOV. If it is the diagonal FOV, use 61 here (70 diagonal on a 16:10 sensor).
    static final double CAMERA_HFOV_DEG = 70.0;
    static final double FOCAL_PX = (CAMERA_WIDTH / 2.0) / Math.tan(Math.toRadians(CAMERA_HFOV_DEG / 2)); // about 914
    // 1 = search the full-resolution image: finds small, far or tilted tags, but gives fewer frames per second.
    // Raise to 2 if the "Camera" telemetry fps is too low; lower numbers find more of the 4 tags.
    static final float DECIMATION = 1;

    /* ---------------- HIVE TAGS (SDK 12.0 BioBuzz cluster layout) ---------------- */
    static final double TAG_SIZE_IN = 3.25;
    public static final String[] CELLS = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
    public static final int FIRST_ID = 30;                         // CELLS[i] has tags FIRST_ID + 4*i ... + 3
    static final double[] SLOT_IN = {-6.5, -2.75, 2.75, 6.5}; // where each of the 4 tags sits along the row; the middle is 0

    /* ---------------- TURRET CENTERING (tune on the robot) ---------------- */
    static final double AIM_TOLERANCE_DEG = 1.5;  // "centered" when the target is within this many degrees
    static final double AIM_KP            = 0.008; // turret power per degree off center
    static final double AIM_MIN_POWER     = 0.10; // smallest power that still turns the turret; raise it if the turret stops short
    static final double AIM_MAX_POWER     = 0.20; // keep it slow: the camera lags the turret by a frame or two

    final VisionPortal portal;
    final AprilTagProcessor processor;

    /** What the camera sees of one CELL right now. */
    public static class Cell {
        public String name;
        public int tagsSeen;          // how many of its 4 tags are in view
        public String ids = "";       // which ones, for telemetry
        public double bearingDeg;     // to the middle of the row, + = left of the camera's center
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
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG) // YUY2 cannot carry 1280x800 at a useful frame rate over USB 2
                .addProcessor(processor)
                .build();
    }

    private List<AprilTagDetection> latest = new ArrayList<>();
    private boolean newFrame = false;

    /** The tags in the latest camera frame. Call once per loop. Loops are faster than the camera, so check isNewFrame(). */
    public List<AprilTagDetection> detections() {
        List<AprilTagDetection> fresh = processor.getFreshDetections(); // null = no new frame since the last call
        newFrame = fresh != null;
        if (newFrame) latest = fresh;
        return latest;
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
        cell.bearingDeg = Math.toDegrees(Math.atan((CAMERA_WIDTH / 2.0 - rowMiddleColumn(slots, columns, cell.tagsSeen)) / FOCAL_PX));
        cell.rangeIn = ranges > 0 ? rangeSum / ranges : Double.NaN;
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

    /** Turret power that turns toward a target this many degrees off (+ = left). 0 when centered. Positive power = RIGHT. */
    public static double aimPower(double offDeg) {
        if (Math.abs(offDeg) <= AIM_TOLERANCE_DEG) return 0;
        double magnitude = Range.clip(Math.abs(offDeg) * AIM_KP, AIM_MIN_POWER, AIM_MAX_POWER);
        return offDeg > 0 ? -magnitude : magnitude;
    }

    /** Driver Hub lines for everything the camera sees: a headline, one line per CELL in view, then any other tag. */
    public void addTelemetry(Telemetry telemetry, List<AprilTagDetection> detections, List<String> ourCells) {
        telemetry.addData("AprilTags", detections.isEmpty() ? "none in view" : "SEEN: " + detections.size());
        for (String name : CELLS) {
            Cell c = cell(name, detections);
            if (c == null) continue;
            telemetry.addLine(String.format("  %s: %d of 4 tags (%s), middle at %.1f deg (+ = left), %.0f in%s",
                    c.name, c.tagsSeen, c.ids, c.bearingDeg, c.rangeIn, ourCells.contains(c.name) ? "  <- our HIVE" : ""));
        }
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                if (s.id < FIRST_ID || s.id >= FIRST_ID + 4 * CELLS.length) telemetry.addLine("  tag " + s.id + " (not a HIVE tag)");
            }
        }
        telemetry.addData("Camera", "%s, %.0f fps", portal.getCameraState(), portal.getFps());
    }

    public void close() {
        portal.close();
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.FieldMap.HALFWAY_Y;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_MAX_LEFT_DEG;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_MAX_RIGHT_DEG;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.FieldMap;

import java.util.Arrays;
import java.util.List;

/**
 * AutoAim - the angle that points the turret at our HIVE. Math only, no hardware. Red / Blue TeleOp and the Odo Tests use it.
 *
 * WHICH CELL: each HIVE has one CELL on each half of the field, with its opening facing that half. So the turret aims at the CELL
 * on the robot's half, and driving over the halfway line switches it to the other one.
 *
 *   1. Camera: while it sees that CELL's AprilTags, the turret points where they are, however far off odometry is.
 *   2. Odometry, the backup when there is no camera or no tag in view: the robot's place on the FieldMap gives the direction.
 *      What the camera showed last is kept as inches (shiftX, shiftY: how far the CELL is from where odometry puts it), not as
 *      an angle, because an angle is only right where it was measured. So the aim stays corrected when the robot drives on.
 *
 * The distance, for the flywheel speed and the hood, comes from odometry alone.
 *
 * Simulated with odometry 3 in off, at a new spot with no tags in view: 1.4 deg off on average this way, 2.5 with a kept
 * angle, 2.3 with odometry only. (A kept angle is only better when the heading is wrong and the position is not.)
 * Angles are + = LEFT, like TurretAim.
 */
public class AutoAim {
    static final double TAG_BLEND = 0.3;          // 0 to 1: how much of the difference each camera picture corrects
    static final double CHECK_DEG = 15;           // camera and odometry this far apart: tell the drivers that the start spot was wrong
    static final double LINE_BAND_IN = 2;         // the CELL switches this far past the halfway line, so it cannot flicker on it
    private static final String NO_TAGS = "no tags seen yet";

    public TurretAim.Result cell;         // the CELL from the robot: direction with the camera correction, distance from odometry
    public double targetDeg;              // where the turret must point, inside its limits
    public String tagNote = NO_TAGS;
    public boolean tagsInView = false;    // the CELL we aim at was in a picture in the last half second
    private boolean far = false;          // the CELL we aim at is the one away from the audience
    private boolean seenYet = false;      // seenNanos is real
    private long seenNanos;
    double shiftX = 0, shiftY = 0;
    private boolean corrected = false;
    private double heldLimit = Double.NaN; // the limit the turret waits at while the CELL is out of reach
    private final AngleHistory offOdo = new AngleHistory(); // turret angle minus the odometry direction

    /** The names of this alliance's two CELLs, like in HiveTags: the audience half's, then the far half's. */
    public static List<String> cellNames(int alliance) {
        return alliance == TurretAim.RED ? Arrays.asList("RED AUDIENCE", "RED SCORING") : Arrays.asList("BLUE AUDIENCE", "BLUE SCORING");
    }

    /** Picks the CELL on the robot's half of the field and returns its name. Call it once per loop, before update(). */
    public String pickCell(double y, int alliance) {
        boolean farNow = Math.abs(y - HALFWAY_Y) > LINE_BAND_IN ? y > HALFWAY_Y : far;
        if (farNow != far) { // these were about the other CELL. The shift stays: odometry is just as far off for this one
            far = farNow;
            seenYet = false;
            tagNote = NO_TAGS;
            heldLimit = Double.NaN;
            offOdo.clear();
        }
        return cellNames(alliance).get(far ? 1 : 0);
    }

    /** Back to odometry only. For a pose set by hand, a dead turret encoder (both make the correction wrong) and the camera turned off. */
    public void forgetTags() {
        shiftX = shiftY = 0;
        corrected = false;
        seenYet = false;
        tagNote = NO_TAGS;
        offOdo.clear();
    }

    /** Call once per loop. seen = the CELL from pickCell() in a NEW camera picture, or null. nanos = System.nanoTime(). */
    public void update(double x, double y, double headingRad, int alliance, double turretLeftDeg, long nanos, HiveTags.Cell seen) {
        TurretAim.Result odo = TurretAim.aim(x, y, headingRad, alliance, far);
        cell = TurretAim.aim(x, y, headingRad, alliance, far, shiftX, shiftY);
        offOdo.add(nanos, TurretAim.wrap180(turretLeftDeg - odo.wantedDeg));
        if (seen != null) {
            double tagsSay = TurretAim.wrap180(offOdo.at(seen.frameNanos) + seen.bearingDeg); // real direction minus odometry direction
            if (Double.isNaN(tagsSay)) {
                tagNote = "picture too old, skipped";
            } else {
                // Swing the CELL around the turret toward where the tags are: the direction changes, its distance does not.
                double error = TurretAim.wrap180(tagsSay - (cell.wantedDeg - odo.wantedDeg));
                double from = headingRad + Math.toRadians(cell.wantedDeg);
                double to = from + Math.toRadians(error) * (corrected ? TAG_BLEND : 1);
                double radius = cell.distanceIn + TurretAim.SHAFT_AHEAD_IN; // from the turret's turning point
                shiftX += radius * (Math.cos(to) - Math.cos(from));
                shiftY += radius * (Math.sin(to) - Math.sin(from));
                corrected = true;
                seenYet = true;
                seenNanos = nanos;
                tagNote = String.format("%d of 4 tags, odometry alone is %.1f deg off%s", seen.tagsSeen, Math.abs(tagsSay),
                        Math.abs(tagsSay) > CHECK_DEG ? ". TOO MUCH: check the robot's start spot and the turret zero" : "");
                cell = TurretAim.aim(x, y, headingRad, alliance, far, shiftX, shiftY);
            }
        }
        cell.distanceIn = odo.distanceIn;
        tagsInView = seenYet && nanos - seenNanos < 500_000_000L;

        // Out of reach: wait at the nearer limit, and stay there. Choosing again each loop would swing the turret from limit
        // to limit when the CELL is straight behind the robot.
        if (!cell.outOfRange) heldLimit = Double.NaN;
        else if (Double.isNaN(heldLimit)) heldLimit = cell.turretDeg;
        targetDeg = cell.outOfRange ? heldLimit : cell.turretDeg;
    }

    // Self-check: run main() on a computer
    public static void main(String[] args) {
        // In the corner next to our parking: the CELL on our half is 41 deg to the right and 74 in away, for both alliances.
        for (int alliance : new int[] {TurretAim.RED, TurretAim.BLUE}) {
            Pose p = FieldMap.start(alliance);
            AutoAim c = new AutoAim();
            check(c.pickCell(p.y(), alliance).equals(alliance == TurretAim.RED ? "RED SCORING" : "BLUE AUDIENCE"), "corner CELL");
            c.update(p.x(), p.y(), p.heading(), alliance, 0, 1000, null);
            check(near(c.targetDeg, -40.9, 0.1) && near(c.cell.distanceIn, 73.7, 0.1), "corner aim");
        }

        double up = Math.toRadians(90);
        AutoAim a = new AutoAim();
        a.pickCell(34, TurretAim.RED);
        a.update(61, 34, up, TurretAim.RED, 0, 1000, null);
        check(a.targetDeg == TurretAim.aim(61, 34, up, TurretAim.RED).turretDeg && !a.cell.targetFar, "no tags: the odometry aim");

        // Odometry says (61, 34) but the robot is really 3 in further right. The tags must fix the aim, here and after driving on.
        HiveTags.Cell c = new HiveTags.Cell();
        c.name = "RED AUDIENCE";
        c.tagsSeen = 4;
        for (int i = 0; i < 20; i++) {
            c.frameNanos = 2000 + i * 100;
            c.bearingDeg = TurretAim.aim(64, 34, up, TurretAim.RED).wantedDeg - 5; // the turret points 5 deg left
            a.update(61, 34, up, TurretAim.RED, 5, 2000 + i * 100, c);
        }
        check(near(a.targetDeg, TurretAim.aim(64, 34, up, TurretAim.RED).wantedDeg, 0.1) && a.tagsInView, "tags correct the aim");
        a.update(61, 14, up, TurretAim.RED, 5, 9000, null);
        check(near(a.targetDeg, TurretAim.aim(64, 14, up, TurretAim.RED).wantedDeg, 1), "still right after driving 20 in back");
        check(a.cell.distanceIn == TurretAim.aim(61, 14, up, TurretAim.RED).distanceIn, "the distance is odometry's");

        // Over the halfway line: the other CELL, with the same correction. Going back and forth on the line changes nothing.
        check(a.pickCell(73.5, TurretAim.RED).equals("RED AUDIENCE") && a.pickCell(74.5, TurretAim.RED).equals("RED SCORING")
                && a.pickCell(70.5, TurretAim.RED).equals("RED SCORING"), "switches once, past the line");
        a.update(61, 110, -up, TurretAim.RED, 5, 9100, null);
        check(a.cell.targetFar && !a.tagsInView && near(a.targetDeg, TurretAim.aim(64, 110, -up, TurretAim.RED).wantedDeg, 1), "the other CELL, still corrected");
        check(a.pickCell(69.5, TurretAim.RED).equals("RED AUDIENCE"), "and back");

        // The robot was put down facing 50 deg wrong. The camera wins: the turret goes exactly where the tags are.
        a.forgetTags();
        a.update(61, 34, up, TurretAim.RED, 5, 9200, null);
        check(a.targetDeg == TurretAim.aim(61, 34, up, TurretAim.RED).turretDeg, "forgotten");
        c.frameNanos = 9300;
        c.bearingDeg = 50;
        a.update(61, 34, up, TurretAim.RED, 5, 9300, c);
        check(near(a.targetDeg, 55, 0.01) && a.tagNote.contains("TOO MUCH"), "the camera wins, and the drivers are told");
        check(a.cell.distanceIn == TurretAim.aim(61, 34, up, TurretAim.RED).distanceIn, "same distance");

        // Facing away, turning a little left and right: the CELL is behind the robot, so the target must not jump between the limits.
        a = new AutoAim();
        a.update(59.25, 20, Math.toRadians(-89), TurretAim.RED, 0, 1000, null);
        double held = a.targetDeg;
        check(held == TURRET_MAX_LEFT_DEG || held == -TURRET_MAX_RIGHT_DEG, "waits at a limit");
        a.update(59.25, 20, Math.toRadians(-91), TurretAim.RED, 0, 1100, null);
        check(a.targetDeg == held, "stays at that limit");
        a.update(59.25, 20, up, TurretAim.RED, 0, 1200, null);
        check(near(a.targetDeg, 0, 0.1), "back in reach");
        System.out.println("AutoAim self-check passed");
    }
    private static boolean near(double v, double want, double tol) { return Math.abs(v - want) <= tol; }
    private static void check(boolean ok, String name) { if (!ok) throw new AssertionError("AutoAim self-check failed: " + name); }
}

package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_MAX_LEFT_DEG;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_MAX_RIGHT_DEG;

import java.util.Arrays;
import java.util.List;

/**
 * AutoAim - the angle that points the turret at the open CELL. Math only, no hardware. Red / Blue TeleOp use it.
 *
 *   1. Odometry, always: the robot pose and the CELL positions in TurretAim give the direction to the CELL.
 *   2. AprilTags, when the camera sees them: they show the CELL's real direction. The difference is kept as inches
 *      (shiftX, shiftY: how far the CELL is from where odometry puts it), not as an angle, because an angle is only right
 *      where it was measured. The aim stays corrected when the tags leave view and the robot drives on.
 *
 * Simulated with odometry 3 in off, at a new spot with no tags in view: 1.9 deg off on average this way, 3.8 with a kept
 * angle, 2.9 with odometry only. (A kept angle is only better when the heading is wrong and the position is not.)
 *
 * WHICH CELL IS OPEN: only the open CELL's tags can be seen from the floor, so the last CELL seen is the open one.
 * Until one is seen, it is the CELL on the robot's half of the field. Angles are + = LEFT, like TurretAim.
 */
public class AutoAim {
    static final double TAG_BLEND = 0.3;          // 0 to 1: how much of the difference each camera picture corrects
    static final double MAX_TAG_ERROR_DEG = 30;   // odometry and tags this far apart: the start pose is probably wrong, so ignore the tags

    public TurretAim.Result cell;         // where the CELL is from the robot, with the tag correction
    public double targetDeg;              // where the turret must point, inside its limits
    public boolean openKnown = false;     // a CELL has been seen, so openFar is real
    public boolean openFar = false;       // true = the CELL away from the audience is open
    public String tagNote = "no tags seen yet";
    public boolean tagsInView = false;    // our CELL was in a picture in the last half second
    private long seenNanos;
    double shiftX = 0, shiftY = 0;
    private boolean corrected = false;
    private double heldLimit = Double.NaN; // the limit the turret waits at while the CELL is out of reach
    private final AngleHistory offOdo = new AngleHistory(); // turret angle minus the odometry direction
    private boolean historyFar = false;

    /** The names of this alliance's two CELLs, for HiveTags.bestCell(). */
    public static List<String> cellNames(int alliance) {
        return alliance == TurretAim.RED ? Arrays.asList("RED AUDIENCE", "RED SCORING") : Arrays.asList("BLUE AUDIENCE", "BLUE SCORING");
    }

    /** Back to odometry only. Call it when the robot pose is set by hand: the correction belonged to the old pose. */
    public void forgetTags() {
        shiftX = shiftY = 0;
        corrected = openKnown = false;
        offOdo.clear();
        tagNote = "no tags seen yet";
    }

    /** Call once per loop. seen = our CELL in a NEW camera picture, or null. nanos = System.nanoTime(). */
    public void update(double x, double y, double headingRad, int alliance, double turretLeftDeg, long nanos, HiveTags.Cell seen) {
        if (seen != null) {
            openFar = seen.name.endsWith("SCORING");
            openKnown = true;
            seenNanos = nanos;
        }
        tagsInView = openKnown && nanos - seenNanos < 500_000_000L;
        boolean far = openKnown ? openFar : y >= 72;
        if (far != historyFar) offOdo.clear(); // it was for the other CELL
        historyFar = far;
        double odoDeg = TurretAim.aim(x, y, headingRad, alliance, far).wantedDeg;
        cell = TurretAim.aim(x, y, headingRad, alliance, far, shiftX, shiftY);

        offOdo.add(nanos, TurretAim.wrap180(turretLeftDeg - odoDeg));
        if (seen != null) {
            double tagsSay = TurretAim.wrap180(offOdo.at(seen.frameNanos) + seen.bearingDeg); // real direction minus odometry direction
            if (Double.isNaN(tagsSay)) {
                tagNote = "picture too old, skipped";
            } else if (Math.abs(tagsSay) > MAX_TAG_ERROR_DEG) {
                tagNote = String.format("tags are %.0f deg from the odometry aim, IGNORED: check the start pose", tagsSay);
            } else {
                double error = TurretAim.wrap180(tagsSay - (cell.wantedDeg - odoDeg));
                double move = (corrected ? TAG_BLEND : 1) * Math.toRadians(error) * cell.distanceIn; // inches to the left, seen from the turret
                double direction = headingRad + Math.toRadians(cell.wantedDeg);
                shiftX -= Math.sin(direction) * move;
                shiftY += Math.cos(direction) * move;
                corrected = true;
                tagNote = String.format("%d of 4 tags, odometry was %.1f deg off", seen.tagsSeen, tagsSay);
                cell = TurretAim.aim(x, y, headingRad, alliance, far, shiftX, shiftY);
            }
        }

        // Out of reach: wait at the nearer limit, and stay there. Choosing again each loop would swing the turret from limit
        // to limit when the CELL is straight behind the robot.
        if (!cell.outOfRange) heldLimit = Double.NaN;
        else if (Double.isNaN(heldLimit)) heldLimit = cell.turretDeg;
        targetDeg = cell.outOfRange ? heldLimit : cell.turretDeg;
    }

    // Self-check: run main() on a computer
    public static void main(String[] args) {
        double up = Math.toRadians(90);
        AutoAim a = new AutoAim();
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
        check(near(a.targetDeg, TurretAim.aim(64, 34, up, TurretAim.RED).wantedDeg, 0.1), "tags correct the aim");
        a.update(61, 14, up, TurretAim.RED, 5, 9000, null);
        check(near(a.targetDeg, TurretAim.aim(64, 14, up, TurretAim.RED).wantedDeg, 1), "still right after driving 20 in back");
        double before = a.targetDeg;
        c.frameNanos = 9100;
        c.bearingDeg = 50;
        a.update(61, 14, up, TurretAim.RED, 5, 9100, c);
        check(a.targetDeg == before && a.tagNote.contains("IGNORED"), "wild reading ignored");
        a.forgetTags();
        a.update(61, 34, up, TurretAim.RED, 5, 9200, null);
        check(a.targetDeg == TurretAim.aim(61, 34, up, TurretAim.RED).turretDeg, "forgotten");

        c.name = "RED SCORING";
        c.frameNanos = 9300;
        c.bearingDeg = 0;
        a.update(61, 34, up, TurretAim.RED, 5, 9300, c);
        check(a.cell.targetFar && a.openKnown, "the CELL that is seen is the open one");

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

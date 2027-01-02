package org.firstinspires.ftc.teamcode.subsystems;

/**
 * ShotTable - the flywheel speed and hood position for a distance, from tested shots. Math only, no hardware.
 * The shots are SHOT_TABLE in RobotConfig: {distance in inches, flywheel RPM, hood position}, in any order.
 *
 * Between two tested distances the numbers are blended. Closer than the first or farther than the last, that row's
 * numbers are held. 0 (or left out) means "not measured": the answer is then 0, and the TeleOp leaves that part alone.
 */
public class ShotTable {

    /** Flywheel RPM for this distance, or 0 if not measured. */
    public static double rpm(double[][] table, double distanceIn) {
        return blend(table, distanceIn, 1);
    }

    /** Hood (turretServo) position for this distance, or 0 if not measured. */
    public static double hood(double[][] table, double distanceIn) {
        return blend(table, distanceIn, 2);
    }

    /** True if this distance is between tested shots, not past the closest or farthest one. */
    public static boolean covers(double[][] table, double distanceIn) {
        double[][] rows = around(table, distanceIn);
        return rows != null && rows[0][0] <= distanceIn && rows[1][0] >= distanceIn;
    }

    private static double blend(double[][] table, double distanceIn, int column) {
        double[][] rows = around(table, distanceIn);
        if (rows == null || rows[0].length <= column || rows[1].length <= column) return 0;
        double near = rows[0][column], far = rows[1][column];
        if (near <= 0 || far <= 0) return 0; // never blend with "not measured": it would drive the hood toward 0
        if (rows[0] == rows[1]) return near;
        return near + (far - near) * (distanceIn - rows[0][0]) / (rows[1][0] - rows[0][0]);
    }

    /** The tested rows just closer and just farther than this distance (the same row twice at the ends), or null. */
    private static double[][] around(double[][] table, double distanceIn) {
        double[] closer = null, farther = null;
        for (double[] row : table) {
            if (row[0] <= distanceIn && (closer == null || row[0] > closer[0])) closer = row;
            if (row[0] >= distanceIn && (farther == null || row[0] < farther[0])) farther = row;
        }
        if (closer == null && farther == null) return null;
        return new double[][] {closer == null ? farther : closer, farther == null ? closer : farther};
    }

    // Self-check: run main() on a computer
    public static void main(String[] args) {
        double[][] t = {{48, 2100, 0.6}, {30, 1800, 0.4}, {60, 2200, 0}, {70, 2300}}; // out of order on purpose
        check(near(rpm(t, 39), 1950) && near(hood(t, 39), 0.5), "halfway between two shots");
        check(near(rpm(t, 30), 1800) && near(hood(t, 48), 0.6), "exactly on a shot");
        check(near(rpm(t, 10), 1800) && near(hood(t, 10), 0.4) && near(rpm(t, 99), 2300), "ends are held");
        check(near(rpm(t, 54), 2150) && hood(t, 54) == 0 && hood(t, 60) == 0 && hood(t, 65) == 0, "hood not measured");
        check(covers(t, 39) && covers(t, 30) && !covers(t, 29) && !covers(t, 71), "covers");
        check(rpm(new double[0][], 30) == 0 && !covers(new double[0][], 30), "empty table");
        System.out.println("ShotTable self-check passed");
    }
    private static boolean near(double v, double want) { return Math.abs(v - want) < 1e-9; }
    private static void check(boolean ok, String name) { if (!ok) throw new AssertionError("ShotTable self-check failed: " + name); }
}

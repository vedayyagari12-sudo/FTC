package org.firstinspires.ftc.teamcode.subsystems;

/**
 * AngleHistory - remembers an angle for the last half second or so, to look up what it was when a camera frame was taken.
 *
 * A frame is some 30 to 100 ms old by the time its AprilTags are found. At 0.2 power the turret can turn several degrees in
 * that time, so using the tags with where the turret is NOW makes the aim overshoot. Call add() every loop, and at() with
 * the frame's time (HiveTags.Cell.frameNanos, same clock as System.nanoTime()).
 */
public class AngleHistory {
    private static final int SIZE = 128; // loops: about 1 s at 8 ms per loop
    private final long[] times = new long[SIZE];
    private final double[] angles = new double[SIZE];
    private int count = 0, newest = -1;

    public void add(long nanos, double deg) {
        newest = (newest + 1) % SIZE;
        times[newest] = nanos;
        angles[newest] = deg;
        if (count < SIZE) count++;
    }

    /** The angle at that time (the last one added before it), or NaN if that is further back than the history goes. */
    public double at(long nanos) {
        for (int i = 0; i < count; i++) {
            int k = (newest - i + SIZE) % SIZE;
            if (times[k] - nanos <= 0) return angles[k];
        }
        return Double.NaN;
    }

    /** Start over, when the angle begins to mean something else (another CELL). */
    public void clear() {
        count = 0;
    }

    // Self-check: run main() on a computer
    public static void main(String[] args) {
        AngleHistory h = new AngleHistory();
        check(Double.isNaN(h.at(5)), "empty");
        for (int i = 0; i < 300; i++) h.add(1000 + 10 * i, i); // wraps around the buffer twice
        check(h.at(1000 + 10 * 290) == 290 && h.at(1000 + 10 * 290 + 9) == 290, "exact and in between");
        check(h.at(999999) == 299, "newer than the newest");
        check(h.at(1000 + 10 * 172) == 172 && Double.isNaN(h.at(1000 + 10 * 171)), "oldest kept, older is NaN");
        h.clear();
        check(Double.isNaN(h.at(999999)), "cleared");
        System.out.println("AngleHistory self-check passed");
    }
    private static void check(boolean ok, String name) { if (!ok) throw new AssertionError("AngleHistory self-check failed: " + name); }
}

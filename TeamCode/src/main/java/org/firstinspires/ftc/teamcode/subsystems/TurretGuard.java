package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * TurretGuard - keeps the turret inside its limits and cuts the power if the encoder is not counting.
 * Pass every turret power through limit(). Used by every OpMode that turns the turret except Turret Test.
 * Angles are + = RIGHT, 0 = straight ahead at INIT. Positive power turns right.
 */
public class TurretGuard {
    public static final double MAX_LEFT_DEG = RobotConfig.TURRET_MAX_LEFT_DEG, MAX_RIGHT_DEG = RobotConfig.TURRET_MAX_RIGHT_DEG;

    // If the turret gets power but the ticks barely change for this long, the encoder is not counting
    // (2026-12-16: ticks stayed 0 at 90 deg left and right). Power is cut so the turret cannot pull the wires.
    static final double NO_COUNT_SECONDS = 0.5;
    // "Not counting" = less than MIN_COUNT_TICKS of change. A half-working encoder flickers between 0 and 1.
    static final int MIN_COUNT_TICKS = 5;
    public static final String DEAD_MESSAGE = "STOPPED: turret encoder not counting (check the encoder cable on the turretmotor port)";

    public boolean atLimit = false;      // the last power was cut because the turret is at a limit
    public boolean encoderDead = false;  // stays true until the OpMode restarts
    private int ticksAtPowerStart = 0;
    private double poweredSince = -1;    // time when power started without the ticks changing, -1 = not powered

    /** The power that is safe to send. now = getRuntime(). Call once per loop. */
    public double limit(double power, double turretDeg, int ticks, double now) {
        atLimit = (power > 0 && turretDeg >= MAX_RIGHT_DEG) || (power < 0 && turretDeg <= -MAX_LEFT_DEG);
        if (atLimit) power = 0;
        if (power == 0) {
            poweredSince = -1;
        } else if (poweredSince < 0 || Math.abs(ticks - ticksAtPowerStart) >= MIN_COUNT_TICKS) {
            poweredSince = now;          // just started, or the encoder really moved: restart the clock
            ticksAtPowerStart = ticks;
        } else if (now - poweredSince > NO_COUNT_SECONDS) {
            encoderDead = true;
        }
        return encoderDead ? 0 : power;
    }

    // Self-check: run main() on a computer
    public static void main(String[] args) {
        TurretGuard g = new TurretGuard();
        check(g.limit(0.2, 0, 0, 0) == 0.2 && g.limit(0.2, 10, 60, 0.4) == 0.2 && g.limit(0.2, 20, 120, 0.8) == 0.2, "counting encoder keeps its power");
        check(g.limit(0.2, MAX_RIGHT_DEG, 900, 1) == 0 && g.atLimit && g.limit(-0.2, MAX_RIGHT_DEG, 900, 1.1) == -0.2, "right limit, can turn back");
        check(g.limit(-0.2, -MAX_LEFT_DEG, -220, 1.2) == 0 && g.atLimit && !g.encoderDead, "left limit");
        g = new TurretGuard();
        check(g.limit(0.2, 0, 0, 0) == 0.2 && g.limit(0.2, 0, 1, 0.4) == 0.2 && g.limit(0.2, 0, 0, 0.6) == 0 && g.encoderDead, "dead encoder stops");
        check(g.limit(-0.2, 0, 0, 5) == 0, "stays stopped");
        System.out.println("TurretGuard self-check passed");
    }
    private static void check(boolean ok, String name) { if (!ok) throw new AssertionError("TurretGuard self-check failed: " + name); }
}

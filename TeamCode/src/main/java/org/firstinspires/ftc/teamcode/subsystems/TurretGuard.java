package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * TurretGuard - keeps the turret inside its limits and cuts the power if the encoder is not counting.
 * Pass every turret power through limit(). Used by every OpMode that turns the turret except Turret Test.
 * Angles are + = RIGHT, 0 = straight ahead (see TurretMotor.java). Positive power turns right.
 *
 * Auto-aim uses as little as 0.10 power, which friction can hold still. That is not a dead encoder, so a turret that does not
 * move at low power first gets CHECK_POWER. Only if the ticks still do not change is the encoder called dead.
 */
public class TurretGuard {
    public static final double MAX_LEFT_DEG = RobotConfig.TURRET_MAX_LEFT_DEG, MAX_RIGHT_DEG = RobotConfig.TURRET_MAX_RIGHT_DEG;

    // If the turret gets CHECK_POWER but the ticks barely change for this long (less time at more power), the encoder is not counting
    // (2026-12-16: ticks stayed 0 at 90 deg left and right). Power is cut so the turret cannot pull the wires.
    static final double NO_COUNT_SECONDS = 0.5;
    static final double CHECK_POWER = RobotConfig.TURRET_MOTOR_POWER; // enough to turn the turret for sure
    static final double STUCK_SECONDS = 0.2; // less power than that and no movement for this long: raise it to CHECK_POWER
    static final double SLOW_ZONE_DEG = 30;  // this close to a limit, turn toward it at CHECK_POWER at most, so it does not coast past
    // "Not counting" = less than MIN_COUNT_TICKS of change. A half-working encoder flickers between 0 and 1.
    static final int MIN_COUNT_TICKS = 5;
    public static final String DEAD_MESSAGE = "STOPPED: turret jammed or encoder not counting (check the encoder cable on the turretmotor port), then restart the OpMode";

    public boolean atLimit = false;      // the last power was cut because the turret is at a limit
    public boolean encoderDead = false;  // stays true until the OpMode restarts
    private int ticksAtPowerStart = 0;
    private double poweredSince = -1;    // time when power started without the ticks changing, -1 = not powered
    private boolean pushing = false;     // getting CHECK_POWER or more since then
    private double pushed = 0;           // power x seconds of that push
    private double lastNow = 0;

    /** The power that is safe to send. now = getRuntime(). Call once per loop. */
    public double limit(double power, double turretDeg, int ticks, double now) {
        atLimit = (power > 0 && turretDeg >= MAX_RIGHT_DEG) || (power < 0 && turretDeg <= -MAX_LEFT_DEG);
        if (atLimit) power = 0;
        double toLimit = power > 0 ? MAX_RIGHT_DEG - turretDeg : turretDeg + MAX_LEFT_DEG;
        if (toLimit < SLOW_ZONE_DEG && Math.abs(power) > CHECK_POWER) power = Math.signum(power) * CHECK_POWER;
        if (power == 0) {
            poweredSince = -1;
            pushing = false;
        } else {
            if (poweredSince < 0 || Math.abs(ticks - ticksAtPowerStart) >= MIN_COUNT_TICKS) {
                poweredSince = now;      // just started, or the encoder really moved: restart the clocks
                pushing = false;
                ticksAtPowerStart = ticks;
            }
            // Not moving at low power: friction, or a dead encoder? Push harder to find out. Once pushing, keep pushing.
            if (Math.abs(power) < CHECK_POWER && (pushing || now - poweredSince > STUCK_SECONDS)) {
                power = Math.signum(power) * CHECK_POWER;
            }
            if (Math.abs(power) >= CHECK_POWER) {
                pushed = pushing ? pushed + Math.abs(power) * (now - lastNow) : 0;
                pushing = true;
                if (pushed > CHECK_POWER * NO_COUNT_SECONDS) encoderDead = true;
            }
        }
        lastNow = now;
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
        g = new TurretGuard();
        check(g.limit(0.1, 0, 0, 0) == 0.1 && g.limit(0.1, 0, 0, 0.1) == 0.1 && g.limit(0.1, 0, 0, 0.3) == CHECK_POWER, "stuck at low power gets a push");
        check(g.limit(0.1, 1, 6, 0.4) == 0.1 && g.limit(0.1, 2, 12, 5) == 0.1 && !g.encoderDead, "moved: back to low power, not dead");
        g = new TurretGuard();
        g.limit(-0.1, 0, 0, 0);
        check(g.limit(-0.1, 0, 0, 0.3) == -CHECK_POWER && g.limit(-0.1, 0, 1, 0.7) == -CHECK_POWER && g.limit(-0.1, 0, 0, 0.9) == 0 && g.encoderDead, "dead encoder at low power stops");
        g = new TurretGuard();
        check(g.limit(0.45, 0, 0, 0) == 0.45 && g.limit(0.45, 0, 0, 0.1) == 0.45 && g.limit(0.45, 0, 0, 0.25) == 0 && g.encoderDead, "dead encoder stops sooner at more power");
        g = new TurretGuard();
        check(g.limit(0.45, MAX_RIGHT_DEG - 10, 0, 0) == CHECK_POWER && g.limit(-0.45, MAX_RIGHT_DEG - 10, 90, 0.1) == -0.45, "slow toward a limit, fast away from it");
        System.out.println("TurretGuard self-check passed");
    }
    private static void check(boolean ok, String name) { if (!ok) throw new AssertionError("TurretGuard self-check failed: " + name); }
}

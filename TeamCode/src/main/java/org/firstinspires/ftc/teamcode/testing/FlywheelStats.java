package org.firstinspires.ftc.teamcode.testing;

import java.util.ArrayDeque;

/**
 * FlywheelStats - scores one closed-loop run of the flywheel (Flywheel Tuner Data test 3) from one sample per loop.
 * Pure math, no hardware, so it can be checked on a computer against old logs.
 *
 *   consistency: how much the RPM varies and drifts over the last WINDOW_SECONDS without balls. Does not use the target.
 *   rise time  : seconds from the start until the RPM first gets within tol of the target
 *   overshoot  : most RPM above the target after that
 *   steady     : mean error (+ = below target) and noise (standard deviation) while nothing disturbs it:
 *                not feeding, not in a dip, and at least quietSeconds after either
 *   dips       : each time the RPM falls more than tol below the target while balls are fed (or just after): how deep,
 *                and how long until it is back within tol (the recovery time)
 * Rise, overshoot and dips use the RPM smoothed over FILTER_SECONDS, so encoder noise does not look like a ball.
 *   holdF      : the kF that would hold this speed with no P or I (power x volts / (12 x RPM), steady loops only)
 */
public class FlywheelStats {
    static final double FILTER_SECONDS = 0.04;   // smooths encoder noise (about +-40 RPM) for rise, overshoot and dips
    static final double FEED_WINDOW_SECONDS = 0.75; // a dip counts as a ball only while feeding or this long after
    static final double MIN_DIP_FACTOR = 1.25;      // and only if it goes at least this x tol below the target (wobble is not a ball)
    static final double WINDOW_SECONDS = 3.0;       // consistency looks at this much of the latest running without balls
    static final double SPINUP_SECONDS = 1.5;       // spin-up: not part of the consistency numbers
    static final double MIN_WINDOW_SECONDS = 2.0;   // and says nothing until it has this much
    static final double MAX_SPREAD_RPM = 40;        // consistent = standard deviation up to this (healthy wheel: about 20; one encoder step is 43)
    static final double MAX_DRIFT_RPM = 50;         // and the second half of the window averages within this of the first half
    private final ArrayDeque<double[]> quiet = new ArrayDeque<>(); // {time, RPM}
    private double lastFeedAny = Double.NEGATIVE_INFINITY;
    private String consistency = "Consistency: measuring (wait 4 s before feeding)";
    private final double tol, quietSeconds;
    private double rpmF, lastT, lastFeed = Double.NEGATIVE_INFINITY;
    private double t0 = Double.NaN, riseTime = Double.NaN, overshoot = 0, lastDisturbance = Double.NEGATIVE_INFINITY;
    private double bestRpm, lastPower;       // for summary() when the target was never reached
    private int steadyCount;
    private double sumErr, sumErr2, sumHoldF;
    private boolean inDip;
    private double dipStart, dipMin, target;
    private int dips;
    private double sumDip, worstDip, sumRecovery, worstRecovery;

    public FlywheelStats(double tolRpm, double quietSeconds) {
        this.tol = tolRpm;
        this.quietSeconds = quietSeconds;
    }

    /** One loop: time in seconds, target and measured RPM, motor power, battery volts, and whether balls are being fed. */
    public void add(double t, double targetRpm, double rpm, double power, double volts, boolean feeding) {
        if (Double.isNaN(t0)) {
            t0 = t;
            rpmF = rpm;
        } else {
            rpmF += (rpm - rpmF) * Math.min(1, (t - lastT) / FILTER_SECONDS);
        }
        lastT = t;
        target = targetRpm;
        bestRpm = Math.max(bestRpm, rpmF);
        lastPower = power;
        if (feeding) lastFeedAny = t;
        if (t - t0 >= SPINUP_SECONDS && t - lastFeedAny >= quietSeconds) {
            quiet.add(new double[] {t, rpm});
            while (t - quiet.peek()[0] > WINDOW_SECONDS) quiet.remove();
        }
        double err = targetRpm - rpm;    // raw: steady error and noise
        double errF = targetRpm - rpmF;  // smoothed: rise, overshoot and dips
        if (Double.isNaN(riseTime)) {
            if (Math.abs(errF) > tol) return; // nothing else counts until it first reaches the target
            riseTime = t - t0;
            lastDisturbance = t;              // the spin-up overshoot is not "steady" either
        }
        overshoot = Math.max(overshoot, -errF);
        if (feeding) {
            lastDisturbance = t;
            lastFeed = t;
        }
        if (!inDip && errF > tol && t - lastFeed <= FEED_WINDOW_SECONDS) {
            inDip = true;
            dipStart = t;
            dipMin = rpmF;
        }
        if (inDip) {
            dipMin = Math.min(dipMin, rpmF);
            lastDisturbance = t;
            if (errF <= tol) {
                inDip = false;
                double depth = targetRpm - dipMin, recovery = t - dipStart;
                if (depth >= MIN_DIP_FACTOR * tol) {
                    dips++;
                    sumDip += depth;
                    worstDip = Math.max(worstDip, depth);
                    sumRecovery += recovery;
                    worstRecovery = Math.max(worstRecovery, recovery);
                }
            }
        }
        if (t - lastDisturbance >= quietSeconds && rpm > 0) {
            steadyCount++;
            sumErr += err;
            sumErr2 += err * err;
            sumHoldF += power * volts / (12.0 * rpm);
        }
    }

    public boolean reachedTarget() { return !Double.isNaN(riseTime); }
    public double riseTime() { return riseTime; }
    public double overshoot() { return overshoot; }
    public int steadyCount() { return steadyCount; }
    public double steadyError() { return steadyCount == 0 ? Double.NaN : sumErr / steadyCount; }
    public double noise() {
        if (steadyCount == 0) return Double.NaN;
        double mean = sumErr / steadyCount;
        return Math.sqrt(Math.max(0, sumErr2 / steadyCount - mean * mean));
    }
    public double holdF() { return steadyCount == 0 ? Double.NaN : sumHoldF / steadyCount; }
    public int dips() { return dips; }
    public double averageDip() { return dips == 0 ? Double.NaN : sumDip / dips; }
    public double worstDip() { return worstDip; }
    public double averageRecovery() { return dips == 0 ? Double.NaN : sumRecovery / dips; }
    public double worstRecovery() { return worstRecovery; }

    /** Why the target was not reached. Blank while the flywheel is still spinning up. */
    private String whyNot() {
        if (Double.isNaN(t0) || lastT - t0 < SPINUP_SECONDS) return "";
        if (rpmF > target) return "Too fast: lower F.";
        if (lastPower >= 0.99) return "Already at FULL POWER: the flywheel is too slow, gains cannot fix it. Check battery, wires, belt and rubbing.";
        return String.format(java.util.Locale.US, "Only using %.0f%% power: raise F, then P.", lastPower * 100);
    }

    /** How steady the speed is, whatever the speed is. Keeps the last answer while balls are fed. */
    String consistency() {
        if (quiet.isEmpty() || quiet.peekLast()[0] - quiet.peek()[0] < MIN_WINDOW_SECONDS) return consistency;
        double middle = (quiet.peek()[0] + quiet.peekLast()[0]) / 2;
        double sum = 0, sum2 = 0, early = 0, late = 0;
        int n = quiet.size(), earlyN = 0;
        for (double[] p : quiet) {
            sum += p[1];
            sum2 += p[1] * p[1];
            if (p[0] < middle) { early += p[1]; earlyN++; } else late += p[1];
        }
        double mean = sum / n, spread = Math.sqrt(Math.max(0, sum2 / n - mean * mean));
        double drift = late / (n - earlyN) - early / earlyN;
        String verdict = drift > MAX_DRIFT_RPM ? "NOT STEADY, speeding up" : drift < -MAX_DRIFT_RPM ? "NOT STEADY, slowing down"
                : spread > MAX_SPREAD_RPM ? "NOT STEADY, surging" : "CONSISTENT";
        consistency = String.format(java.util.Locale.US, "%s: average %.0f RPM, varies +/-%.0f, drift %+.0f", verdict, mean, spread, drift);
        return consistency;
    }

    /** Telemetry lines. */
    public String[] summary() {
        if (!reachedTarget()) {
            return new String[] {consistency(), String.format(java.util.Locale.US, "Never got within %.0f RPM of %.0f yet (best %.0f)", tol, target, bestRpm), whyNot()};
        }
        String steady = steadyCount == 0 ? "Steady: no quiet stretch yet (stop feeding for a second)"
                : String.format(java.util.Locale.US, "Steady error %+.0f RPM (+ = below target), noise +/-%.0f RPM", steadyError(), noise());
        String balls = dips == 0 ? "Balls: no dip past " + (int) tol + " RPM yet (hold RIGHT TRIGGER to feed)"
                : String.format(java.util.Locale.US, "Balls: %d dips, avg %.0f RPM (worst %.0f), back within %.0f RPM in avg %.2f s (worst %.2f s)",
                        dips, averageDip(), worstDip, tol, averageRecovery(), worstRecovery);
        return new String[] {
                consistency(),
                String.format(java.util.Locale.US, "Rise %.2f s to within %.0f RPM, overshoot %.0f RPM", riseTime, tol, overshoot),
                steady,
                balls,
                steadyCount == 0 ? "" : String.format(java.util.Locale.US, "F that holds %.0f RPM with no P or I: %.6f", target, holdF()),
        };
    }
}

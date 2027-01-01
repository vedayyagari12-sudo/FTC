package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelPIDF;

/**
 * FlywheelTunerData - measures the flywheel and tunes its PIDF on the robot. The robot does not drive.
 * Tests 1 and 2 give the numbers the Flywheel PIDF Tuner page needs (~/Desktop/BioBuzz-Turret/flywheel-pidf-tuner.html).
 *
 * CONTROLS (gamepad 2)
 *   A                : test 1, spin-up. Unload all balls first. The flywheel must be stopped.
 *                      Runs full power for SPINUP_SECONDS, then shows K, tau, encoder noise, loop time and suggested gains.
 *   B                : test 2, ball dip. Spins at the test speed's power with no PID. When telemetry says READY,
 *                      hold RIGHT TRIGGER all the way down until the ball shoots (about 2 s). Shows the ball's dip and the F
 *                      that holds that speed.
 *   Y                : test 3, PID check. Runs FlywheelPIDF at the test speed for PID_SECONDS. Wait 4 seconds,
 *                      then hold RIGHT TRIGGER to shoot. Shows if the speed is CONSISTENT (at any speed), then rise time, overshoot, steady error, noise, and each ball's
 *                      dip and recovery time.
 *   D-pad up/down    : test speed +5% / -5% of FLYWHEEL_MAX_RPM (the same percent as Red TeleOp; starts at 75% = 1875 RPM)
 *   D-pad left/right : pick the gain to change (P, I or F)
 *   RB / LB          : picked gain up / down (P and I x1.25, F x1.05), live (test 3 starts its numbers over). The gains go back to
 *                      RobotConfig at the next INIT, so copy the "RobotConfig:" line into RobotConfig.java (or tell Claude).
 *   X                : stop everything
 *
 * Tests 1 and 2 run the flywheel at a fixed power with no PID, which is what the tuner's model needs.
 * Every test is logged to /sdcard/FIRST/flywheel_<time>.csv on the hub (rewritten after each test), one row per loop:
 * seconds, test, target RPM, RPM, power, volts, error (target - RPM), the P, I and F parts of the power, feeding (0/1),
 * and the gains in use. To copy the logs to the Mac: bash ~/code/FTC-install/pull-flywheel-logs.sh
 */
@TeleOp(name = "Flywheel Tuner Data", group = "Test")
public class FlywheelTunerData extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    static final double SPINUP_SECONDS = 6.0;     // test 1 length (tau was 0.26 s on the 72 mm wheel). Raise it if telemetry says RPM was still climbing.
    static final double PID_SECONDS = 10.0;       // test 3 length
    static final double LAMBDA = 0.1;             // wanted recovery time in seconds for the suggested gains
    static final double STEADY_SECONDS = 1.0;     // the end of test 1 used for K and noise
    static final double SETTLE_SECONDS = 3.0;     // test 2 waits this long before you may feed a ball
    static final double DIP_WINDOW_SECONDS = 3.0; // test 2 watches this long after the trigger: balls reach the wheel 1.2-1.8 s after it (2026-12-13 log)
    static final double DROP_LOOKBACK_SECONDS = 0.2; // a ball's dip is a sharp drop from the highest RPM this recently (the feeder's slow battery sag is not)
    static final double STOPPED_RPM = 50;         // test 1 only starts below this speed
    static final double NEGATIVE_RPM = -200;      // below this while driving forward = swapped wires: every test stops
    static final double NO_COUNT_SECONDS = 1.0;   // real power for this long and still under STOPPED_RPM = no encoder signal or a stuck wheel
    static final double INTEGRAL_SECONDS = 0.85;  // suggested I = P / this (what worked on 2026-12-13; the tuner page's 20 x tau was too slow)
    static final double TRIGGER_THRESHOLD = 0.9;
    static final double[] GAIN_STEPS = {1.25, 1.25, 1.05}; // RB / LB multiply / divide P, I, F by this (F needs fine steps)
    static final double QUIET_SECONDS = 0.5;      // test 3's steady numbers skip this long after feeding or a dip
    static final String[] GAIN_NAMES = {"P", "I", "F"};

    enum State { IDLE, SPINUP, SETTLING, READY, FEEDING, PIDCHECK }

    DcMotorEx flywheel;
    DcMotor intakeMotor;
    Servo blockerServo;
    FlywheelPIDF flywheelPIDF;

    State state = State.IDLE;
    double stateStart;
    double shotPower = 0.75;  // test 2 power and test 3 speed (x FLYWHEEL_MAX_RPM): the 75% Red TeleOp starts at
    boolean aReady = true, bReady = true, yReady = true, dpadReady = true, pickReady = true, gainReady = true;
    int gainPick = 0;         // 0 = P, 1 = I, 2 = F
    String message = "Press A for test 1.";

    final List<double[]> samples = new ArrayList<>(); // {seconds since start, RPM}
    double[] spinup;       // {K, tau, noise, loopMs, stillClimbing 0/1}, null until test 1 runs
    double dipRpm = -1, dipAtRpm, holdF;
    double preShotRpm, bestDrop, bestDropFrom;
    double spinupVolts;
    FlywheelStats pidStats; // test 3's numbers, null until test 3 runs
    double statsTarget;
    State lastState = State.IDLE;
    final String logName = "flywheel_" + new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new java.util.Date()) + ".csv";
    final StringBuilder log = new StringBuilder("seconds,test,target_rpm,rpm,power,volts,error,p_term,i_term,f_term,feeding,kP,kI,kF\n");
    double powerOut, targetOut;

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Same as Turret Test: reverse the motor so the shooting direction is positive power and positive RPM.
        flywheel.setDirection(FLYWHEEL_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheel.setPower(0);
        flywheelPIDF = new FlywheelPIDF(flywheel, hardwareMap.voltageSensor.iterator().next());

        intakeMotor = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setPower(0);

        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);

        telemetry.addLine("Flywheel Tuner Data ready. Unload all balls, then press START and A.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        double now = getRuntime();
        double rpm = flywheelPIDF.rpm();
        double volts = flywheelPIDF.volts();
        boolean trigger = gamepad2.right_trigger > TRIGGER_THRESHOLD;

        boolean aPressed = gamepad2.a && aReady;
        aReady = !gamepad2.a;
        boolean bPressed = gamepad2.b && bReady;
        bReady = !gamepad2.b;
        boolean yPressed = gamepad2.y && yReady;
        yReady = !gamepad2.y;
        boolean dpadHeld = gamepad2.dpad_up || gamepad2.dpad_down;
        if (dpadHeld && dpadReady) shotPower = Range.clip(shotPower + (gamepad2.dpad_up ? 0.05 : -0.05), 0.05, 1.0);
        dpadReady = !dpadHeld;

        /* -------- LIVE GAINS (D-pad left/right picks, RB / LB change) -------- */
        boolean pickHeld = gamepad2.dpad_left || gamepad2.dpad_right;
        if (pickHeld && pickReady) gainPick = (gainPick + (gamepad2.dpad_right ? 1 : GAIN_NAMES.length - 1)) % GAIN_NAMES.length;
        pickReady = !pickHeld;
        boolean gainHeld = gamepad2.right_bumper || gamepad2.left_bumper;
        boolean gainsChanged = false;
        if (gainHeld && gainReady) {
            double factor = gamepad2.right_bumper ? GAIN_STEPS[gainPick] : 1 / GAIN_STEPS[gainPick];
            if (gainPick == 0) flywheelPIDF.kP *= factor;
            else if (gainPick == 1) flywheelPIDF.kI *= factor;
            else flywheelPIDF.kF *= factor;
            gainsChanged = true;
        }
        gainReady = !gainHeld;

        if (gamepad2.x) {
            state = State.IDLE;
            message = "Stopped.";
        }

        // A wrong or missing RPM would make FlywheelPIDF run away to full power, so stop (powerOut is still the last loop's power).
        if (state != State.IDLE && rpm < NEGATIVE_RPM) {
            state = State.IDLE;
            message = "STOPPED: RPM is negative. The motor's power wires or encoder are swapped.";
        } else if (state != State.IDLE && powerOut >= 0.3 && now - stateStart > NO_COUNT_SECONDS && Math.abs(rpm) < STOPPED_RPM) {
            state = State.IDLE;
            message = "STOPPED: RPM stays near 0. Check the encoder cable, and that the wheel turns freely.";
        }

        switch (state) {
            case IDLE:
                if (aPressed) {
                    if (Math.abs(rpm) < STOPPED_RPM) {
                        samples.clear();
                        start(State.SPINUP, now);
                    } else {
                        message = "Wait for the flywheel to stop, then press A again.";
                    }
                } else if (bPressed) {
                    start(State.SETTLING, now);
                } else if (yPressed) {
                    pidStats = null;
                    start(State.PIDCHECK, now);
                }
                break;
            case SPINUP:
                samples.add(new double[] {now - stateStart, rpm});
                if (now - stateStart >= SPINUP_SECONDS) {
                    spinup = analyzeSpinup(samples, STEADY_SECONDS);
                    spinupVolts = volts;
                    spinup[0] *= FLYWHEEL_NOMINAL_VOLTS / spinupVolts; // K at the nominal voltage; tau does not depend on the scale
                    message = "Test 1 done. Press B for test 2.";
                    state = State.IDLE;
                }
                break;
            case SETTLING:
                if (now - stateStart >= SETTLE_SECONDS) {
                    samples.clear();
                    start(State.READY, now);
                }
                break;
            case READY:
                // Keep the last 0.5 s so the speed before the shot is an average, not one noisy reading.
                samples.add(new double[] {now, rpm});
                while (now - samples.get(0)[0] > 0.5) samples.remove(0);
                if (trigger) {
                    preShotRpm = mean(samples);
                    bestDrop = 0;
                    bestDropFrom = preShotRpm;
                    // kF that holds this speed with no P or I: FlywheelPIDF sends kF x (12 / volts) x RPM.
                    holdF = preShotRpm > 0 ? shotPower * volts / (FLYWHEEL_NOMINAL_VOLTS * preShotRpm) : 0;
                    start(State.FEEDING, now);
                }
                break;
            case FEEDING:
                // The ball's dip is a sharp drop (about 50 ms), measured from the highest RPM in the last DROP_LOOKBACK_SECONDS,
                // so the slow sag from the feeder pulling the battery down does not count as the ball.
                samples.add(new double[] {now, rpm});
                while (now - samples.get(0)[0] > DROP_LOOKBACK_SECONDS) samples.remove(0);
                double recentPeak = 0;
                for (double[] p : samples) recentPeak = Math.max(recentPeak, p[1]);
                if (recentPeak - rpm > bestDrop) {
                    bestDrop = recentPeak - rpm;
                    bestDropFrom = recentPeak;
                }
                if (now - stateStart >= DIP_WINDOW_SECONDS) {
                    dipRpm = bestDrop;
                    dipAtRpm = bestDropFrom;
                    message = dipRpm < 150 ? "No ball reached the flywheel. Hold RIGHT TRIGGER until it shoots, then press B again."
                                           : "Test 2 done. Press B to shoot another ball.";
                    state = State.IDLE;
                }
                break;
            case PIDCHECK:
                if (now - stateStart >= PID_SECONDS) {
                    message = "Test 3 done. Change a gain (RB/LB) and press Y again, or pull the log.";
                    state = State.IDLE;
                }
                break;
        }

        boolean spinning = state == State.SETTLING || state == State.READY || state == State.FEEDING;
        targetOut = state == State.PIDCHECK ? shotPower * FLYWHEEL_MAX_RPM : 0;
        // pidf(0) every other loop keeps FlywheelPIDF reset, so test 3 starts with no old integral.
        double pidPower = flywheelPIDF.pidf(targetOut);
        powerOut = state == State.SPINUP ? 1.0 : spinning ? shotPower : state == State.PIDCHECK ? pidPower : 0;
        flywheel.setPower(powerOut);
        boolean feeding = (state == State.FEEDING || state == State.PIDCHECK) && trigger;
        blockerServo.setPosition(feeding ? BLOCKER_OPEN_POS : BLOCKER_CLOSED_POS);
        intakeMotor.setPower(feeding ? INTAKE_MOTOR_POWER : 0);

        /* -------- TEST 3 NUMBERS (start over when the speed or a gain changes) -------- */
        if (state == State.PIDCHECK) {
            if (pidStats == null || targetOut != statsTarget || gainsChanged) {
                pidStats = new FlywheelStats(FLYWHEEL_RPM_TOLERANCE, QUIET_SECONDS);
                statsTarget = targetOut;
            }
            pidStats.add(now, targetOut, rpm, powerOut, volts, feeding);
        }

        /* -------- LOG (every loop while a test runs; written to the hub when it ends) -------- */
        if (state != State.IDLE) {
            log.append(String.format(Locale.US, "%.3f,%s,%.0f,%.0f,%.3f,%.2f,%.0f,%.4f,%.4f,%.4f,%d,%.7f,%.7f,%.7f\n",
                    now, state, targetOut, rpm, powerOut, volts, targetOut - rpm,
                    flywheelPIDF.lastP, flywheelPIDF.lastI, flywheelPIDF.lastF, feeding ? 1 : 0,
                    flywheelPIDF.kP, flywheelPIDF.kI, flywheelPIDF.kF));
        } else if (lastState != State.IDLE) {
            writeLog();
        }
        lastState = state;

        /* -------- TELEMETRY -------- */
        telemetry.addData("Step", state == State.READY ? "READY: hold right trigger until the ball shoots (about 2 s)" : state.toString());
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addData("Flywheel", "%.0f RPM%s, power %.0f%%, battery %.1f V", rpm,
                targetOut > 0 ? String.format(Locale.US, " (target %.0f)", targetOut) : "", powerOut * 100, volts);
        telemetry.addData("Test speed (D-pad up/down)", "test 2: %.0f%% power, test 3: %.0f RPM", shotPower * 100, shotPower * FLYWHEEL_MAX_RPM);
        telemetry.addData("Gains (D-pad L/R picks, RB/LB)", gainsLine());
        if (flywheelPIDF.kP != FLYWHEEL_P || flywheelPIDF.kI != FLYWHEEL_I || flywheelPIDF.kF != FLYWHEEL_F) {
            telemetry.addLine(String.format(Locale.US, "RobotConfig: FLYWHEEL_P = %.3g, FLYWHEEL_I = %.3g, FLYWHEEL_F = %.3g",
                    flywheelPIDF.kP, flywheelPIDF.kI, flywheelPIDF.kF));
        }
        telemetry.addLine("--- Test 3 (Y): PID check ---");
        if (pidStats == null) {
            telemetry.addLine("Not run yet.");
        } else {
            for (String line : pidStats.summary()) {
                if (!line.isEmpty()) telemetry.addLine(line);
            }
        }
        telemetry.addLine("--- Tests 1 (A) and 2 (B): for the tuner page ---");
        if (spinup != null) {
            telemetry.addLine(String.format(Locale.US, "K %.0f RPM at full power (at %.0f V), tau %.2f s, noise +/-%.0f RPM, loop %.0f ms",
                    spinup[0], FLYWHEEL_NOMINAL_VOLTS, spinup[1], spinup[2], spinup[3]));
            double neededRpm = Math.max(shotPower, AUTO_FLYWHEEL_PERCENT / 100) * FLYWHEEL_MAX_RPM;
            if (spinup[0] < neededRpm) {
                telemetry.addLine(String.format(Locale.US, "TOO SLOW: cannot reach %.0f RPM. Fix the flywheel first (battery, wires, belt, rubbing). No gains suggested.", neededRpm));
            } else if (spinup[1] > LAMBDA) {
                double kP = (spinup[1] / LAMBDA - 1) / spinup[0];
                telemetry.addLine(String.format(Locale.US, "Suggested gains: P %.3g  I %.3g  F %.3g", kP, kP / INTEGRAL_SECONDS, 1 / spinup[0]));
            }
            if (spinup[4] > 0) telemetry.addLine("RPM was still climbing at the end: raise SPINUP_SECONDS and rerun test 1.");
        } else {
            telemetry.addLine("Test 1: not run yet.");
        }
        if (dipRpm >= 0) {
            telemetry.addLine(String.format(Locale.US, "Ball dip %.0f RPM at %.0f RPM. F that holds %.0f RPM: %.3g (RobotConfig %.3g)",
                    dipRpm, dipAtRpm, dipAtRpm, holdF, FLYWHEEL_F));
        } else {
            telemetry.addLine("Test 2: not run yet.");
        }
        telemetry.update();
    }

    String gainsLine() {
        double[] g = {flywheelPIDF.kP, flywheelPIDF.kI, flywheelPIDF.kF};
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < g.length; i++) {
            String v = String.format(Locale.US, "%s %.3g", GAIN_NAMES[i], g[i]);
            s.append(i == gainPick ? "[" + v + "]" : v).append(i < g.length - 1 ? "  " : "");
        }
        return s.toString();
    }

    void start(State next, double now) {
        state = next;
        stateStart = now;
        message = "";
    }

    static double mean(List<double[]> s) {
        double sum = 0;
        for (double[] p : s) sum += p[1];
        return sum / s.size();
    }

    /**
     * samples = {seconds since full power started, RPM}, starting from rest.
     * Returns {K, tau, noise, loopMs, stillClimbing}: K = mean RPM over the last steadySeconds,
     * tau = first time the RPM reaches 63.2% of K, noise = largest distance from K in that window,
     * stillClimbing = 1 if K is more than 2% above the window before it.
     */
    static double[] analyzeSpinup(List<double[]> samples, double steadySeconds) {
        double end = samples.get(samples.size() - 1)[0];
        double sum = 0, earlierSum = 0;
        int count = 0, earlierCount = 0;
        for (double[] p : samples) {
            if (p[0] >= end - steadySeconds) { sum += p[1]; count++; }
            else if (p[0] >= end - 2 * steadySeconds) { earlierSum += p[1]; earlierCount++; }
        }
        double k = sum / count;
        double noise = 0;
        for (double[] p : samples) if (p[0] >= end - steadySeconds) noise = Math.max(noise, Math.abs(p[1] - k));

        double tau = end;
        for (int i = 1; i < samples.size(); i++) {
            double[] a = samples.get(i - 1), b = samples.get(i);
            if (b[1] >= 0.632 * k) {
                // Straight line between the two readings around the 63.2% crossing.
                tau = b[1] == a[1] ? b[0] : a[0] + (0.632 * k - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                break;
            }
        }
        double loopMs = end / (samples.size() - 1) * 1000;
        boolean climbing = earlierCount > 0 && k > 1.02 * (earlierSum / earlierCount);
        return new double[] {k, tau, noise, loopMs, climbing ? 1 : 0};
    }

    void writeLog() {
        ReadWriteFile.writeFile(new File(AppUtil.FIRST_FOLDER, logName), log.toString());
    }

    @Override
    public void stop() {
        if (log.indexOf("\n") != log.length() - 1) writeLog(); // anything beyond the header
        if (flywheel != null) flywheel.setPower(0);
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (blockerServo != null) blockerServo.setPosition(BLOCKER_CLOSED_POS);
    }
}

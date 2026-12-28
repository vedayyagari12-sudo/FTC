package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel speed controller: power = kF * target + kP * error + kI * integral(error) + kD * d(error)/dt.
 * Speeds are in RPM. Call pidf(targetRpm) once per loop and give the result to motor.setPower().
 * The motor must spin forward with positive power (reverse it in init if the flywheel shoots the other way).
 *
 * The target is just a number you pass in: the Turret Test passes the D-pad speed, and later odometry can pass
 * the RPM looked up from the distance to the CELL (see SHOT_TABLE in RobotConfig).
 *
 * Two things keep the gains valid as the battery drains and while the flywheel spins up:
 *   - kF is scaled by FLYWHEEL_NOMINAL_VOLTS / battery volts (only when built with a VoltageSensor). Measure K with
 *     Flywheel Tuner Data, which reports K already converted to the nominal voltage.
 *   - The integral only changes while the error is inside FLYWHEEL_I_BAND_RPM (frozen outside), so spin-up cannot wind it up
 *     and a ball dip does not erase it.
 *
 * Tuning: set kP/kI/kD to 0, raise kF until the flywheel gets close to the target, then add kP until it settles
 * quickly, then a little kD or kI only if you need them.
 */
public class FlywheelPIDF {
    public double kP = FLYWHEEL_P, kI = FLYWHEEL_I, kD = FLYWHEEL_D, kF = FLYWHEEL_F;
    /** The four parts of the last power returned (Flywheel Tuner Data logs them). All 0 while stopped. */
    public double lastP, lastI, lastD, lastF;

    private final DcMotorEx motor;
    private final VoltageSensor battery; // null = no voltage compensation
    private double volts = FLYWHEEL_NOMINAL_VOLTS, vScale = 1;
    private long lastVoltNanos;
    private double integral, lastError;
    private long lastNanos;
    private boolean running;

    public FlywheelPIDF(DcMotorEx motor) {
        this(motor, null);
    }

    /** Same, with kF scaled to the battery voltage. Pass hardwareMap.voltageSensor.iterator().next(). */
    public FlywheelPIDF(DcMotorEx motor, VoltageSensor battery) {
        this.motor = motor;
        this.battery = battery;
    }

    /** Battery volts, read at most every 100 ms (each read is a hub transaction). Nominal if there is no sensor. */
    public double volts() {
        long now = System.nanoTime();
        if (battery != null && now - lastVoltNanos > 100_000_000L) {
            lastVoltNanos = now;
            double v = battery.getVoltage();
            if (v > 5) volts = v; // ignore a bad read
        }
        return volts;
    }

    /** Current flywheel speed in RPM. */
    public double rpm() {
        return motor.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60.0;
    }

    /** Motor power (0 to 1) that moves the flywheel toward targetRpm. A target of 0 or less returns 0 and resets. */
    public double pidf(double targetRpm) {
        if (targetRpm <= 0) {
            running = false;
            lastP = lastI = lastD = lastF = 0;
            return 0;
        }
        long now = System.nanoTime();
        double dt = running ? (now - lastNanos) / 1e9 : 0;
        lastNanos = now;
        vScale = battery == null ? 1 : FLYWHEEL_NOMINAL_VOLTS / Range.clip(volts(), 9, 14.5);
        double power = calculate(targetRpm, rpm(), dt);
        running = true;
        return power;
    }

    // dt = 0 on the first loop after the flywheel starts: no integral or derivative yet.
    double calculate(double targetRpm, double currentRpm, double dt) {
        double error = targetRpm - currentRpm;
        double derivative = 0;
        if (dt > 0) {
            double limit = kI > 0 ? 1.0 / kI : 0; // keep kI * integral inside the power range (anti-windup)
            // Far from target (spin-up, ball dip): freeze the integral. Zeroing it lost the held power after a ball and
            // left the speed about 85 RPM low for over a second (test 3 log 2026-12-12).
            if (Math.abs(error) <= FLYWHEEL_I_BAND_RPM) integral = Range.clip(integral + error * dt, -limit, limit);
            derivative = (error - lastError) / dt;
        } else {
            integral = 0;
        }
        lastError = error;
        lastF = kF * vScale * targetRpm;
        lastP = kP * error;
        lastI = kI * integral;
        lastD = kD * derivative;
        return Range.clip(lastF + lastP + lastI + lastD, 0, 1);
    }
}

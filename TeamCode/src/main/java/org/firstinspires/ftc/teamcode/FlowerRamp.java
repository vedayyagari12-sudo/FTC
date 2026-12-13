package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * FlowerRamp - the flower ramp code in one file (same logic as RampControl + the ramp numbers from RobotConfig).
 * Drop this file into TeamCode next to the other OpModes. It does not depend on RobotConfig.
 *
 * Hardware: "rampServo" (Expansion Hub servo port 0) and "rampServo2" (Control Hub servo port 0), standard POSITION servos.
 *           They used to share one signal wire; now each has its own port, so both get the same command every loop.
 *           If rampServo2 moves the opposite way, set REVERSE_SERVO2 to true.
 * Uses the wide goBILDA pulse range 500-2500 us, so the positions below are for that range.
 *
 * ---------------- HOW TO USE ----------------
 *   Field:   FlowerRamp ramp;
 *   init():  ramp = new FlowerRamp(hardwareMap);   // does NOT move the servo (no jump at init)
 *   loop():  ramp.update();                         // every loop
 *
 *   TeleOp (hold gamepad 2 left trigger to lower, let go to raise):
 *            if (gamepad2.left_trigger > FlowerRamp.TRIGGER) ramp.lower(); else ramp.raise();
 *            ramp.update();
 *            telemetry.addData("Ramp", ramp.status());
 *
 *   Autos:   ramp.lower();  when the robot reaches the flower (when the intake turns on)
 *            ramp.raise();  when the intake is done
 *            ramp.update(); every loop
 *
 * Until UP_POS and DOWN_POS are different numbers the ramp is never moved.
 * Find them with the "Ramp Test" TeleOp (D-pad up/down = 0.01, bumpers = 0.05).
 */
public class FlowerRamp {

    /* ---------------- RAMP NUMBERS (tune these) ---------------- */
    public static final String SERVO_NAME = "rampServo";
    public static final String SERVO2_NAME = "rampServo2";
    public static final boolean REVERSE_SERVO2 = false; // true = rampServo2 gets 1 - position (mirrored mounting)
    public static final double DOWN_POS   = 0.583; // on the floor
    public static final double UP_POS     = 0.0;   // default up position (highest spot where it still moves freely)
    public static final double SPEED      = 1.0;   // servo position units per second (bigger = faster)
    public static final double TRIGGER    = 0.5;   // left trigger must be pushed past this to lower the ramp

    private final ServoImplEx servo, servo2;
    private final ElapsedTime timer = new ElapsedTime();
    private double pos = UP_POS;     // where we think the ramp is (no sensor: it rests UP at power-on)
    private double target = UP_POS;
    private boolean active = false;  // true after the first lower(); before that the servo is never commanded
    private double lastMs = 0;

    public FlowerRamp(HardwareMap hardwareMap) {
        servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        servo2 = hardwareMap.get(ServoImplEx.class, SERVO2_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500)); // goBILDA full range
        servo2.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // Not commanded here on purpose, so the ramp doesn't jump at INIT.
    }

    /** Go to the floor. Safe to call every loop. */
    public void lower() {
        if (UP_POS == DOWN_POS) return; // positions not measured yet
        target = DOWN_POS;
        active = true;
    }

    /** Go back up. Safe to call every loop. Does nothing if the ramp never went down. */
    public void raise() {
        target = UP_POS;
    }

    /** Call every loop: moves the ramp smoothly toward the target. */
    public void update() {
        double now = timer.milliseconds();
        double dt = (now - lastMs) / 1000.0;
        lastMs = now;
        if (!active) return;
        double step = SPEED * dt;
        if (pos < target) pos = Math.min(target, pos + step);
        else if (pos > target) pos = Math.max(target, pos - step);
        // Hard stop: never past the floor or past the up position.
        pos = Math.max(Math.min(UP_POS, DOWN_POS), Math.min(Math.max(UP_POS, DOWN_POS), pos));
        servo.setPosition(pos);
        servo2.setPosition(REVERSE_SERVO2 ? 1 - pos : pos);
    }

    public boolean isDown() {
        return active && pos == DOWN_POS;
    }

    public String status() {
        if (UP_POS == DOWN_POS) return "not set up (UP_POS = DOWN_POS)";
        return String.format("%s, position %.2f", target == DOWN_POS ? "going down" : "up", pos);
    }
}

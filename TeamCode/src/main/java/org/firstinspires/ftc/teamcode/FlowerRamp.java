package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * FlowerRamp - the flower ramp code in one file (same logic as RampControl + the ramp numbers from RobotConfig).
 * Drop this file into TeamCode next to the other OpModes. It does not depend on RobotConfig.
 *
 * Hardware: two standard POSITION servos (not CRServo), one on each side of the ramp:
 *           "rampServo"  = Expansion Hub servo port 0
 *           "rampServo2" = Control Hub servo port 0, set to REVERSE so it turns the opposite way at the same time.
 *           Both get the same position command; the reverse direction on the second one mirrors it.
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
    public static final String SERVO_NAME  = "rampServo";   // Expansion Hub servo 0
    public static final String SERVO2_NAME = "rampServo2";  // Control Hub servo 0 (runs the opposite way)
    // Swapped 2026-12-12: with the two mirrored servos the old numbers ran backwards (hold = up, let go = down).
    public static final double DOWN_POS   = 0.45;  // on the floor (hold left trigger): telemetry read ~0.45 where the ramp touches the ground. Keep DOWN_EXTRA_DEG at 20 or this number moves.
    // Extra travel past the old floor. The up position stays exactly where it was (1666 us) and the old down position is unchanged;
    // the floor just goes DOWN_EXTRA_DEG further. goBILDA servo: 500-2500 us = 300 degrees (set SERVO_RANGE_DEG to match your servo).
    public static final double DOWN_EXTRA_DEG = 20.0;   // how many degrees further down than before. Bigger = goes down more. 0 = old floor
    public static final double SERVO_RANGE_DEG = 300.0; // full travel of the servo for 500-2500 us
    public static final int    DOWN_EXTRA_US  = (int) Math.round(DOWN_EXTRA_DEG * 2000.0 / SERVO_RANGE_DEG); // about 133 us
    // Where the ramp rests when the trigger is let go. It must be where the ramp really sits at the start of a match, otherwise the
    // first press jumps it to this spot. UP_EXTRA_DEG = how many degrees HIGHER than the old up spot (1666 us). Raise it until the
    // ramp comes back to the starting position; lower it if it goes higher than the start.
    public static final double UP_EXTRA_DEG = 40.0;
    private static final double UP_US = 1666.0 + UP_EXTRA_DEG * 2000.0 / SERVO_RANGE_DEG;
    public static final double UP_POS     = (UP_US - (500 - DOWN_EXTRA_US)) / (2000.0 + DOWN_EXTRA_US); // default up position, where it rests when the trigger is let go
    // Both servos get the same command every loop, so a faster servo just gets there first. SPEED is how fast that command
    // moves; if it is slower than BOTH servos can physically turn, they stay together the whole way. Lower it if one still leads.
    public static final double SPEED      = 0.3;   // servo position units per second (bigger = faster). 0.3 = the whole down move takes about 2 s
    public static final double TRIGGER    = 0.5;   // left trigger must be pushed past this to lower the ramp

    private final ServoImplEx servo;
    private final ServoImplEx servo2;
    private final ElapsedTime timer = new ElapsedTime();
    private double pos = UP_POS;     // where we think the ramp is (no sensor: it rests UP at power-on)
    private double target = UP_POS;
    private boolean active = false;  // true after the first lower(); before that the servo is never commanded
    private double lastMs = 0;

    public FlowerRamp(HardwareMap hardwareMap) {
        servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(500 - DOWN_EXTRA_US, 2500)); // floor end is widened by DOWN_EXTRA_DEG of travel
        servo2 = hardwareMap.get(ServoImplEx.class, SERVO2_NAME);
        servo2.setPwmRange(new PwmControl.PwmRange(500, 2500 + DOWN_EXTRA_US)); // reversed, so its floor is the top end
        servo2.setDirection(Servo.Direction.REVERSE);          // mirrored: when servo goes one way, servo2 goes the other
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
        servo2.setPosition(pos);
    }

    public boolean isDown() {
        return active && pos == DOWN_POS;
    }

    public String status() {
        if (UP_POS == DOWN_POS) return "not set up (UP_POS = DOWN_POS)";
        return String.format("%s, position %.2f", target == DOWN_POS ? "going down" : "up", pos);
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * FlowerRamp - the flower ramp code in one file (same logic as RampControl + the ramp numbers from RobotConfig).
 * Drop this file into TeamCode next to the other OpModes. It does not depend on RobotConfig.
 *
 * Hardware: two standard POSITION servos (not CRServo), one on each side of the ramp:
 *           "rampServo"  = Expansion Hub servo port 0
 *           "rampServo2" = Control Hub servo port 0, set to REVERSE so it turns the opposite way at the same time.
 *           Both get the same position command; the reverse direction on the second one mirrors it.
 * Pulse ranges: the goBILDA 500-2500 us range, widened by DOWN_EXTRA_DEG (rampServo 367-2500 us, rampServo2 500-2633 us).
 * Positions: a SMALLER number is further DOWN (the floor is below the top).
 *
 * ---------------- HOW TO USE ----------------
 *   Field:   FlowerRamp ramp;
 *   init():  ramp = new FlowerRamp(hardwareMap);   // does NOT move the servos (nothing moves during INIT)
 *   loop():  ramp.update();                         // every loop. The first call, right after START, sends the ramp
 *                                                   // all the way up and holds it there (its default position).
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
 * ---------------- THE FLOOR AND THE TOP ----------------
 * Find "all the way down" and "all the way up" with the "Ramp Test" OpMode: move the ramp with the D-pad and bumpers,
 * press A to save the floor and Y to save the top. Both are saved on the Control Hub (/sdcard/FIRST/flower_ramp_down.txt
 * and flower_ramp_up.txt), every OpMode reads them at INIT, and they stay there when new code is installed.
 * Without saved spots the ramp uses DOWN_POS and UP_POS below.
 */
public class FlowerRamp {

    /* ---------------- RAMP NUMBERS (tune these) ---------------- */
    public static final String SERVO_NAME  = "rampServo";   // Expansion Hub servo 0
    public static final String SERVO2_NAME = "rampServo2";  // Control Hub servo 0 (runs the opposite way)
    // Swapped 2026-12-12: with the two mirrored servos the old numbers ran backwards (hold = up, let go = down).
    public static final double DOWN_POS   = 0.27;  // lowered: all the way down (set 2026-12-13). A floor saved by Ramp Test overrides it
    // Keep DOWN_EXTRA_DEG at 20: it sets the scale of every position here AND of the spots Ramp Test saved on the hub.
    // goBILDA servo: 500-2500 us = 300 degrees (set SERVO_RANGE_DEG to match your servo).
    public static final double DOWN_EXTRA_DEG = 20.0;   // extra travel past the old floor
    public static final double SERVO_RANGE_DEG = 300.0; // full travel of the servo for 500-2500 us
    public static final int    DOWN_EXTRA_US  = (int) Math.round(DOWN_EXTRA_DEG * 2000.0 / SERVO_RANGE_DEG); // about 133 us
    public static final double UP_POS     = 0.84;  // resting: all the way up (set 2026-12-13). A top saved by Ramp Test overrides it
    // Both servos get the same command every loop, so a faster servo just gets there first. SPEED is how fast that command
    // moves; if it is slower than BOTH servos can physically turn, they stay together the whole way. Lower it if one still leads.
    public static final double SPEED      = 0.3;   // servo position units per second (bigger = faster). 0.3 = about 1.3 s for 0.4 of travel
    public static final double TRIGGER    = 0.5;   // left trigger must be pushed past this to lower the ramp
    public static final double MIN_TRAVEL = 0.05;  // the saved top must be at least this far above the saved floor (about 16 degrees)
    public static final File   UP_FILE    = new File(AppUtil.FIRST_FOLDER, "flower_ramp_up.txt");   // written by Ramp Test (Y)
    public static final File   DOWN_FILE  = new File(AppUtil.FIRST_FOLDER, "flower_ramp_down.txt"); // written by Ramp Test (A)

    private final ServoImplEx servo;
    private final ServoImplEx servo2;
    private final ElapsedTime timer = new ElapsedTime();
    private double upPos, downPos;   // all the way up / down: the spots saved by Ramp Test, else UP_POS / DOWN_POS
    private boolean upSaved, downSaved;
    private double pos;              // where we think the ramp is (no sensor: it starts the match folded up)
    private double target;
    private double lastMs = 0;

    public FlowerRamp(HardwareMap hardwareMap) {
        servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(500 - DOWN_EXTRA_US, 2500)); // floor end is widened by DOWN_EXTRA_DEG of travel
        servo2 = hardwareMap.get(ServoImplEx.class, SERVO2_NAME);
        servo2.setPwmRange(new PwmControl.PwmRange(500, 2500 + DOWN_EXTRA_US)); // reversed, so its floor is the top end
        servo2.setDirection(Servo.Direction.REVERSE);          // mirrored: when servo goes one way, servo2 goes the other
        double savedUp = readSaved(UP_FILE), savedDown = readSaved(DOWN_FILE);
        upSaved = !Double.isNaN(savedUp);
        downSaved = !Double.isNaN(savedDown);
        upPos = upSaved ? savedUp : UP_POS;
        downPos = downSaved ? savedDown : DOWN_POS;
        if (upPos - downPos < MIN_TRAVEL) { // saved spots that do not make sense together: use the code's numbers
            upPos = UP_POS;
            downPos = DOWN_POS;
            upSaved = downSaved = false;
        }
        pos = target = upPos;
        // Not commanded here on purpose, so nothing moves during INIT. The first update() sends it up.
    }

    /** Same servos, but with this floor and top instead of the saved / default ones (the "(expir)" autos use it). */
    public FlowerRamp(HardwareMap hardwareMap, double down, double up) {
        this(hardwareMap);
        downPos = down;
        upPos = up;
        upSaved = downSaved = false;
        pos = target = upPos;
    }

    /** A position Ramp Test saved on the hub, or NaN if there is none or it is not a number from 0 to 1. */
    static double readSaved(File file) {
        if (!file.exists()) return Double.NaN;
        try {
            double v = Double.parseDouble(ReadWriteFile.readFile(file).trim()); // readFile returns "" on a read error
            return v >= 0 && v <= 1 ? v : Double.NaN;
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }

    /** Go all the way down to the floor. Safe to call every loop. */
    public void lower() {
        target = downPos;
    }

    /** Go back all the way up. Safe to call every loop. */
    public void raise() {
        target = upPos;
    }

    /** Call every loop: moves the ramp smoothly toward the target and holds it there. */
    public void update() {
        double now = timer.milliseconds();
        double dt = (now - lastMs) / 1000.0;
        lastMs = now;
        double step = SPEED * dt;
        if (pos < target) pos = Math.min(target, pos + step);
        else if (pos > target) pos = Math.max(target, pos - step);
        pos = Range.clip(pos, 0, 1); // the servo's own range
        servo.setPosition(pos);
        servo2.setPosition(pos);
    }

    public boolean isDown() {
        return pos == downPos;
    }

    public String status() {
        String state = pos != target ? (target < pos ? "going down" : "going up")
                : pos == downPos ? "down" : pos == upPos ? "up" : "held";
        return String.format("%s, position %.2f (floor %.2f, top %.2f)", state, pos, downPos, upPos);
    }

    /* ---------------- Ramp Test only ---------------- */

    /** Put the ramp at p (anywhere in the servo's range) on the next update(). */
    public void moveTo(double p) {
        pos = target = Range.clip(p, 0, 1);
    }

    /** Save where the ramp is now as the top, here and for every OpMode (file on the hub). False if too close to the floor. */
    public boolean saveUp() {
        if (pos - downPos < MIN_TRAVEL) return false;
        ReadWriteFile.writeFile(UP_FILE, String.format(java.util.Locale.US, "%.3f", pos));
        upPos = pos;
        upSaved = true;
        return true;
    }

    /** Save where the ramp is now as the floor, here and for every OpMode (file on the hub). False if too close to the top. */
    public boolean saveDown() {
        if (upPos - pos < MIN_TRAVEL) return false;
        ReadWriteFile.writeFile(DOWN_FILE, String.format(java.util.Locale.US, "%.3f", pos));
        downPos = pos;
        downSaved = true;
        return true;
    }

    /** Delete both saved spots, so every OpMode goes back to DOWN_POS and UP_POS. */
    public void forgetSaved() {
        UP_FILE.delete();
        DOWN_FILE.delete();
        upPos = UP_POS;
        downPos = DOWN_POS;
        upSaved = downSaved = false;
    }

    public double position() { return pos; }
    public double upPosition() { return upPos; }
    public double downPosition() { return downPos; }
    public boolean upIsSaved() { return upSaved; }
    public boolean downIsSaved() { return downSaved; }
}

package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.HOOD_PULSE_MAX_US;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.HOOD_PULSE_MIN_US;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.HOOD_START_POS;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_SERVO_NAME;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Hood Test - find how far down and up the hood (turretServo) can go. It shows the lines to copy into RobotConfig.
 *
 * CONTROLS (gamepad 2)
 *   B               : hood servo ON / OFF. Starts OFF. Press it right away if the hood jams, buzzes or gets hot.
 *   D-pad up / down : number up / down a little (0.01)
 *   RB / LB         : number up / down a lot (0.05)
 *   A               : mark this spot as ALL THE WAY DOWN
 *   Y               : mark this spot as ALL THE WAY UP
 *
 * While the servo is OFF the D-pad and bumpers only change the number. When it is turned ON the hood jumps to that number at
 * full speed. The limits in RobotConfig are ignored here, so it can push the hood into its stops: use small steps near the
 * ends, and if it buzzes go back one small step before marking.
 * The servo is set up the same way as in Red TeleOp, so the numbers mean the same there.
 *
 * 0.00 and 1.00 are the two ends of the servo's own travel (about 300 degrees on a standard goBILDA servo). No code can turn it
 * further. If the hood needs more:
 *   it reaches one end but not the other : the gear sits on the servo at the wrong angle. Refit it with the servo at 0.50 and
 *                                          the hood halfway.
 *   it reaches neither end               : the servo turns too little. Use a 5-turn servo.
 *   it never stops turning               : the servo is in continuous mode and has no positions, so auto hood cannot work.
 */
@TeleOp(name = "Hood Test", group = "Test")
public class HoodTest extends OpMode {
    static final double SMALL_STEP = 0.01, BIG_STEP = 0.05;

    ServoImplEx hood;
    double pos = Math.round(HOOD_START_POS * 100) / 100.0; // whole hundredths, so the number on the screen is exactly what was sent
    double down = Double.NaN, up = Double.NaN; // NaN = not marked yet
    boolean on = false;
    boolean upHeld, downHeld, rbHeld, lbHeld, aHeld, bHeld, yHeld;
    String message = "The servo is OFF. Keep hands clear, then press B: the hood jumps to the number below.";

    @Override
    public void init() {
        hood = hardwareMap.get(ServoImplEx.class, TURRET_SERVO_NAME);
        hood.setPwmRange(new PwmControl.PwmRange(HOOD_PULSE_MIN_US, HOOD_PULSE_MAX_US)); // moves nothing
        telemetry.addLine("Hood Test: press START. The hood does not move until gamepad 2 B.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double step = 0;
        if (gamepad2.dpad_up && !upHeld) step = SMALL_STEP;
        if (gamepad2.dpad_down && !downHeld) step = -SMALL_STEP;
        if (gamepad2.right_bumper && !rbHeld) step = BIG_STEP;
        if (gamepad2.left_bumper && !lbHeld) step = -BIG_STEP;
        boolean toggled = gamepad2.b && !gamepad2.start && !bHeld, // START + B pairs the gamepad
                 markDown = gamepad2.a && !aHeld, markUp = gamepad2.y && !yHeld;
        upHeld = gamepad2.dpad_up;
        downHeld = gamepad2.dpad_down;
        rbHeld = gamepad2.right_bumper;
        lbHeld = gamepad2.left_bumper;
        aHeld = gamepad2.a;
        bHeld = gamepad2.b;
        yHeld = gamepad2.y;

        pos = Range.clip(pos + step, 0, 1);
        if (step > 0 && pos == 1 || step < 0 && pos == 0) {
            message = String.format("%.2f is the end of the servo's travel: it cannot turn further this way.", pos);
        }
        if (toggled) {
            on = !on;
            message = on ? "Step to each end. A = all the way down, Y = all the way up." : "Servo OFF. B turns it on again.";
        }
        if (on && (toggled || step != 0)) {
            hood.setPosition(pos);
            hood.setPwmEnable(); // setPosition alone does not turn it back on if the number is the same as before
        } else if (toggled) {
            hood.setPwmDisable();
        }

        if ((markDown || markUp) && !on) {
            message = "Not marked: turn the servo on with B first.";
        } else if (markDown) {
            down = pos;
            message = String.format("Marked %.2f as all the way down.", pos);
        } else if (markUp) {
            up = pos;
            message = String.format("Marked %.2f as all the way up.", pos);
        }

        telemetry.addLine(message);
        telemetry.addData("Hood", "%.2f, servo %s", pos, on ? "ON" : "OFF");
        telemetry.addData("All the way down (A)", Double.isNaN(down) ? "not marked" : String.format("%.2f", down));
        telemetry.addData("All the way up (Y)", Double.isNaN(up) ? "not marked" : String.format("%.2f", up));
        if (Math.abs(up - down) >= SMALL_STEP / 2) { // false while one is not marked
            telemetry.addLine("Copy these numbers into RobotConfig:");
            telemetry.addLine(String.format("HOOD_MIN_POS = %.2f", Math.min(up, down)));
            telemetry.addLine(String.format("HOOD_MAX_POS = %.2f", Math.max(up, down)));
            telemetry.addLine(String.format("HOOD_UP_SIGN = %.1f", up > down ? 1.0 : -1.0));
        }
        telemetry.addLine("B = servo on/off, D-pad = small step, bumpers = big step, A = mark down, Y = mark up.");
        telemetry.update();
    }
}

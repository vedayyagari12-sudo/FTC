package org.firstinspires.ftc.teamcode.testing;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;

/**
 * Ramp Test - find the flower ramp's floor ("all the way down") and top ("all the way up") and save them on the Control Hub.
 * After that, every OpMode (TeleOps and autos) holds the ramp at the top, lowers it to the floor while the left trigger is
 * held, and brings it back to the top when the trigger is let go. The saved spots stay on the hub when new code is installed.
 *
 * CONTROLS (gamepad 2)
 *   D-pad up / down : move the ramp up / down a little (0.01, about 3 degrees)
 *   RB / LB         : move the ramp up / down a lot (0.05, about 16 degrees)
 *   A               : save where the ramp is now as the FLOOR (all the way down)
 *   Y               : save where the ramp is now as the TOP (all the way up)
 *   LEFT TRIGGER    : hold = go down to the floor at match speed, let go = back up to the top (to check both)
 *   X               : delete both saved spots (back to FLOWER_RAMP_DOWN_POS and FLOWER_RAMP_UP_POS in RobotConfig)
 *
 * Nothing moves during INIT. At START the ramp goes to the current top.
 * At the floor and at the top, stop as soon as the ramp gets there: past that the servos push against the ground or the
 * frame, buzz and get hot. If they buzz, step back one small step before saving.
 */
@TeleOp(name = "Ramp Test", group = "Test")
public class RampTest extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds
    static final double SMALL_STEP = 0.01, BIG_STEP = 0.05;

    FlowerRamp ramp;
    boolean checking = false; // true after the trigger was used, until the next D-pad or bumper move
    boolean upHeld, downHeld, rbHeld, lbHeld, aHeld, yHeld, xHeld;
    String message = "Move the ramp with the D-pad / bumpers. A saves the floor, Y saves the top.";

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        ramp = new FlowerRamp(hardwareMap);
        telemetry.addLine("Press START: the ramp goes to the top.");
        addSpots();
        telemetry.update();
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        double step = 0;
        if (gamepad2.dpad_up && !upHeld) step = SMALL_STEP;
        if (gamepad2.dpad_down && !downHeld) step = -SMALL_STEP;
        if (gamepad2.right_bumper && !rbHeld) step = BIG_STEP;
        if (gamepad2.left_bumper && !lbHeld) step = -BIG_STEP;
        upHeld = gamepad2.dpad_up;
        downHeld = gamepad2.dpad_down;
        rbHeld = gamepad2.right_bumper;
        lbHeld = gamepad2.left_bumper;

        if (step != 0) {
            ramp.moveTo(ramp.position() + step);
            checking = false;
        } else if (gamepad2.left_trigger > FlowerRamp.TRIGGER) {
            ramp.lower();
            checking = true;
        } else if (checking) {
            ramp.raise();
        }

        if (gamepad2.a && !aHeld) {
            message = ramp.saveDown() ? String.format("Saved %.2f as the floor.", ramp.downPosition())
                                      : "Too close to the top, not saved as the floor.";
        }
        if (gamepad2.y && !yHeld) {
            message = ramp.saveUp() ? String.format("Saved %.2f as the top.", ramp.upPosition())
                                    : "Too close to the floor, not saved as the top.";
        }
        if (gamepad2.x && !xHeld) {
            ramp.forgetSaved();
            message = "Deleted both saved spots. Using the code's floor and top.";
        }
        aHeld = gamepad2.a;
        yHeld = gamepad2.y;
        xHeld = gamepad2.x;

        ramp.update();

        telemetry.addLine(message);
        telemetry.addData("Ramp position", "%.2f", ramp.position());
        addSpots();
        telemetry.addLine("D-pad = small step, bumpers = big step, A = save floor, Y = save top, hold LT = test, X = delete saved.");
        telemetry.update();
    }

    void addSpots() {
        telemetry.addData("Floor (all the way down)", "%.2f (%s)", ramp.downPosition(), ramp.downIsSaved() ? "saved on hub" : "code default");
        telemetry.addData("Top (all the way up)", "%.2f (%s)", ramp.upPosition(), ramp.upIsSaved() ? "saved on hub" : "code default");
    }
}

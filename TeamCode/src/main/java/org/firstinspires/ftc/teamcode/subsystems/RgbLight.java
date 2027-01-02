package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * goBILDA RGB Indicator Light on a servo port. Shows the next color every RGB_INTERVAL_SEC seconds.
 * The servo position picks the color. If the light is not in the robot config, this does nothing.
 */
public class RgbLight {

    // red, orange, yellow, sage, green, azure, blue, indigo, violet, white
    private static final double[] COLORS = {0.277, 0.333, 0.388, 0.444, 0.500, 0.555, 0.611, 0.666, 0.722, 1.0};

    private final Servo light;
    private final long startNanos = System.nanoTime();
    private double shown = -1;
    private double held = -1;   // -1 = cycle through the colors

    public RgbLight(HardwareMap hardwareMap) {
        light = hardwareMap.tryGet(Servo.class, RGB_LIGHT_NAME);
        update();
    }

    /** Stay on one color until release() is called. */
    public void hold(double position) {
        held = position;
    }

    /** Go back to cycling through the colors. */
    public void release() {
        held = -1;
    }

    /** Call this every loop. */
    public void update() {
        if (light == null) return;
        double seconds = (System.nanoTime() - startNanos) / 1e9;
        double position = held >= 0 ? held : COLORS[(int) (seconds / RGB_INTERVAL_SEC) % COLORS.length];
        if (position != shown) {
            light.setPosition(position);
            shown = position;
        }
    }
}

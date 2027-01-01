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
    private int shown = -1;

    public RgbLight(HardwareMap hardwareMap) {
        light = hardwareMap.tryGet(Servo.class, RGB_LIGHT_NAME);
        update();
    }

    /** Call this every loop. */
    public void update() {
        if (light == null) return;
        double seconds = (System.nanoTime() - startNanos) / 1e9;
        int color = (int) (seconds / RGB_INTERVAL_SEC) % COLORS.length;
        if (color != shown) {
            light.setPosition(COLORS[color]);
            shown = color;
        }
    }
}

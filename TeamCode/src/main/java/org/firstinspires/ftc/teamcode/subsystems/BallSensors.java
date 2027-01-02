package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The top and bottom color sensors. The robot is full when both see yellow for FULL_CONFIRM_SEC.
 * If a sensor is not in the robot config, the robot is never full.
 */
public class BallSensors {

    private static final double READ_EVERY_SEC = 0.1;   // a reading holds up the loop that aims the turret and runs the flywheel

    private final Eye top, bottom;
    private final ElapsedTime sinceRead = new ElapsedTime();
    private long bothSinceNanos = 0;   // 0 = not both yellow
    private boolean full = false;

    public BallSensors(HardwareMap hardwareMap) {
        top = new Eye(hardwareMap, TOP_COLOR_NAME, TOP_YELLOW_MIN_HUE, TOP_YELLOW_MAX_HUE);
        bottom = new Eye(hardwareMap, BOTTOM_COLOR_NAME, BOTTOM_YELLOW_MIN_HUE, BOTTOM_YELLOW_MAX_HUE);
    }

    /** Call once every loop. */
    public void update() {
        if (sinceRead.seconds() < READ_EVERY_SEC) return;
        sinceRead.reset();
        top.read();
        bottom.read();
        if (top.yellow && bottom.yellow) {
            if (bothSinceNanos == 0) bothSinceNanos = System.nanoTime();
            full = (System.nanoTime() - bothSinceNanos) / 1e9 >= FULL_CONFIRM_SEC;
        } else {
            bothSinceNanos = 0;
            full = false;
        }
    }

    public boolean isFull() {
        return full;
    }

    public void addTelemetry(Telemetry telemetry) {
        top.show(telemetry, "Top color");
        bottom.show(telemetry, "Bottom color");
        telemetry.addData("Robot", full ? "FULL" : "not full");
    }

    private static class Eye {
        private final NormalizedColorSensor sensor;
        private final double minHue, maxHue;
        private final float[] hsv = new float[3];
        private float light = 0;
        boolean yellow = false;

        Eye(HardwareMap hardwareMap, String name, double minHue, double maxHue) {
            sensor = hardwareMap.tryGet(NormalizedColorSensor.class, name);
            if (sensor != null) sensor.setGain(COLOR_GAIN);
            this.minHue = minHue;
            this.maxHue = maxHue;
        }

        void read() {
            if (sensor == null) return;
            NormalizedRGBA c = sensor.getNormalizedColors();
            light = Math.max(c.red, Math.max(c.green, c.blue));
            if (light <= 0) {
                yellow = false;
                return;
            }
            // scaled so the strongest color is 255: the hue stays accurate even when the reading is dim
            Color.RGBToHSV((int) (c.red / light * 255), (int) (c.green / light * 255), (int) (c.blue / light * 255), hsv);
            yellow = light >= YELLOW_MIN_LIGHT && hsv[1] >= YELLOW_MIN_SAT && hsv[0] >= minHue && hsv[0] <= maxHue;
        }

        void show(Telemetry telemetry, String label) {
            if (sensor == null) {
                telemetry.addData(label, "NOT IN CONFIG");
                return;
            }
            telemetry.addData(label, "%s  (hue %.0f, sat %.2f, light %.3f)", yellow ? "YELLOW" : "nothing", hsv[0], hsv[1], light);
        }
    }
}

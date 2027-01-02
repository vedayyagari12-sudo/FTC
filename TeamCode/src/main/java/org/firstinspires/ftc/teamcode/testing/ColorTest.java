package org.firstinspires.ftc.teamcode.testing;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;

/**
 * Color Test - shows what every color sensor in the robot config reads. Use it to check the wiring.
 * Hold something red, then blue, about 1 cm from the sensor: the numbers and the hue should change.
 * For a TCS34725 board the config type must be the Adafruit color sensor, not a REV one.
 */
@TeleOp(name = "Color Test", group = "Test")
public class ColorTest extends OpMode {

    private static final float GAIN = 4; // raise it if all the numbers are tiny

    private RgbLight rgbLight;   // color changes every 3 seconds

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        for (NormalizedColorSensor sensor : hardwareMap.getAll(NormalizedColorSensor.class)) {
            sensor.setGain(GAIN);
        }
    }

    @Override
    public void init_loop() {
        rgbLight.update();
        show();
    }

    @Override
    public void loop() {
        rgbLight.update();
        show();
    }

    private void show() {
        int count = 0;
        float[] hsv = new float[3];
        for (NormalizedColorSensor sensor : hardwareMap.getAll(NormalizedColorSensor.class)) {
            NormalizedRGBA c = sensor.getNormalizedColors();
            Color.colorToHSV(c.toColor(), hsv);
            telemetry.addData("Sensor", hardwareMap.getNamesOf(sensor));
            telemetry.addData("Red / Green / Blue", "%.3f / %.3f / %.3f", c.red, c.green, c.blue);
            telemetry.addData("Brightness", "%.3f", c.alpha);
            telemetry.addData("Hue", "%.0f", hsv[0]);
            count++;
        }
        if (count == 0) telemetry.addLine("No color sensor in the robot config.");
        telemetry.update();
    }
}

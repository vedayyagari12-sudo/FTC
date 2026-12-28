package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Arrays;
import java.util.List;

/**
 * AprilTag Testing (Blue) - exactly AprilTagTestingRed, but it centers the turret on the BLUE HIVE
 * ("BLUE AUDIENCE" = tags 38-41, "BLUE SCORING" = tags 42-45). Change behaviour in AprilTagTestingRed.
 */
@TeleOp(name = "AprilTag Testing Blue")
public class AprilTagTestingBlue extends AprilTagTestingRed {
    @Override
    List<String> hiveClusters() { return Arrays.asList("BLUE AUDIENCE", "BLUE SCORING"); }

    @Override
    String allianceName() { return "Blue"; }
}

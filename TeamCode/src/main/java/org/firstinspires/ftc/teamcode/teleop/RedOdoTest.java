package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.clearSavedPoses;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.FieldMap;
import org.firstinspires.ftc.teamcode.subsystems.AutoAim;

/**
 * Red Odo Test - Red TeleOp that always starts in the corner next to our parking, with extra lines on top of the Driver Hub: where
 * odometry says the robot is on the FieldMap, and every HIVE tag the camera sees. Every control is Red TeleOp's.
 * Blue Odo Test is the same for blue. They need the real field positions; odoAimTest is the one for the practice hive.
 *
 * HOW TO TEST (flywheel off)
 *   1. Robot in the corner: BACK flat on our own wall, LEFT side flat on the end wall, turret straight ahead. INIT, then START.
 *   2. Gamepad 2, press the RIGHT stick: the turret turns about 41 degrees right, to the CELL on this half. 74 in away.
 *   3. Leave the corner forward and to the right, not straight ahead: a FLOWER sticks out of the end wall 26 in in front of it.
 *      Drive over the halfway line with the robot's back at least 8 in off our wall: a FLOWER sticks out of that one just past the
 *      line. 2 in past the line, the turret swings to our other CELL.
 *   4. Gamepad 2, press the LEFT stick: the camera is off and odometry aims alone. The turret must stay on the CELL.
 *   5. Push the robot back into the corner. MAP must show the numbers from step 1 again. If not, that is how far odometry drifted.
 */
@TeleOp(name = "Red Odo Test")
public class RedOdoTest extends RedTeleOp {
    private static final String[] FACING = {"blue wall", "far wall", "red wall", "audience"}; // heading 0, 90, 180, 270

    @Override
    public void init() {
        clearSavedPoses(); // start in the corner, also after an auto
        super.init();
    }

    @Override
    public void loop() {
        Pose p = follower.pose();
        telemetry.addData("MAP", "x %.1f, y %.1f, facing the %s (%.0f deg), %s half", p.x(), p.y(),
                FACING[(int) Math.round(Math.toDegrees(p.heading()) / 90) & 3], Math.toDegrees(p.heading()),
                p.y() < FieldMap.HALFWAY_Y ? "audience" : "far");
        double flower = Double.POSITIVE_INFINITY;
        for (double[] f : FieldMap.FLOWERS) flower = Math.min(flower, p.distance(new Pose(f[0], f[1])));
        telemetry.addData("From the robot's center", "parking spot %.0f in, nearest flower %.0f in", p.distance(FieldMap.park(alliance())), flower);
        if (tags != null) tags.addTelemetry(telemetry, detections, AutoAim.cellNames(alliance()));
        super.loop();
    }
}

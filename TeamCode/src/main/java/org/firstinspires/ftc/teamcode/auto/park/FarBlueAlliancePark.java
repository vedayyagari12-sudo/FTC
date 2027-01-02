package org.firstinspires.ftc.teamcode.auto.park;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.FieldMap;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretMotor;

/**
 * Far Blue Dead Auto  -  drives to the parking zone and stops. No flywheel, no intake.
 * Place the robot in the corner next to our parking before INIT, like TeleOp (FieldMap.start). It slides sideways into the
 * LOADING ZONE (PARK) and stops 4 in off the wall (LEAVE).
 * Edit the points below if the robot parks in the wrong spot.
 */
@Autonomous(name = "Far Blue Dead Auto", group = "Auto")
public class FarBlueAlliancePark extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    /* ---------------- START POSE ---------------- */
    static final double START_X = FAR_BLUE_START_X;
    static final double START_Y = FAR_BLUE_START_Y;
    static final double START_HEADING_DEG = FAR_BLUE_START_HEADING_DEG;

    /* ---------------- DELAY BEFORE MOVING (milliseconds) ---------------- */
    static final double START_DELAY_MS = 0;

    /* ---------------- PATH POINTS ---------------- */
    static final double[] P1 = {131, 36, 180, 180}; // x, y, start heading, end heading

    private static final double[][] POINTS = {P1};

    private Follower follower;
    private Path[] paths;
    private int step = 0;
    private boolean started = false;
    private long startTimeMs;

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        follower = Constants.create(hardwareMap);
        TurretMotor.initAndZero(hardwareMap); // the turret must face straight ahead now; it brakes and does not move

        Pose start = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        follower.setPose(start);

        paths = new Path[POINTS.length];
        Pose from = start;
        for (int i = 0; i < POINTS.length; i++) {
            double[] p = POINTS[i];
            Pose to = new Pose(p[0], p[1], Math.toRadians(p[3]));
            paths[i] = line(from, to).linear(Math.toRadians(p[2]), Math.toRadians(p[3]));
            from = to;
        }

        telemetry.addLine("Far Blue Dead Auto ready.");
        telemetry.addData("Start pose", "(%.0f, %.0f) heading %.0f deg", START_X, START_Y, START_HEADING_DEG);
        telemetry.addLine(FieldMap.START_NOTE);
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        follower.update();
        step = 0;
        started = false;
        startTimeMs = System.currentTimeMillis();
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        follower.update();

        if (!started && System.currentTimeMillis() - startTimeMs >= START_DELAY_MS) {
            started = true;
            follower.follow(paths[0]);
        }

        if (started && step < paths.length && follower.atParametricEnd()) {
            step++;
            if (step < paths.length) follower.follow(paths[step]);
        }

        Pose pose = follower.pose();
        telemetry.addData("Path step", "%d of %d", Math.min(step + 1, paths.length), paths.length);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            saveAutoEndPose(follower.pose()); // TeleOp starts from here
            follower.stop();
            follower.update();
        }
    }
}

package org.firstinspires.ftc.teamcode.auto.park;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretMotor;

/**
 * Close Red Dead Auto  -  drives to the parking zone and stops. No flywheel, no intake.
 * It stops partly in the LOADING ZONE (PARK), about 5 in off the wall (LEAVE), where the full auto ends.
 * Place the robot at the start pose before INIT: (61, 9) facing 90 degrees (CLOSE_RED_START_* in RobotConfig).
 * Edit the points below if the robot parks in the wrong spot.
 */
@Autonomous(name = "Close Red Dead Auto", group = "Auto")
public class CloseRedAlliancePark extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    /* ---------------- START POSE ---------------- */
    static final double START_X = CLOSE_RED_START_X;
    static final double START_Y = CLOSE_RED_START_Y;
    static final double START_HEADING_DEG = CLOSE_RED_START_HEADING_DEG;

    /* ---------------- DELAY BEFORE MOVING (milliseconds) ---------------- */
    static final double START_DELAY_MS = 0;

    /* ---------------- PATH POINTS ---------------- */
    // The robot first CURVES wide around the hive support pole, then drives straight FORWARD to the park spot.
    static final double CURVE_CONTROL_X = 15, CURVE_CONTROL_Y = 16; // pulls the curve outward
    static final double WAYPOINT_X = 15, WAYPOINT_Y = 54;   // where the curve ends (clear of the hive and of the FLOWER on the wall)
    static final double PARK_X = 12, PARK_Y = 97;            // park spot
    static final double HEADING_DEG = 90;                                  // heading is held the whole way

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

        Pose control = new Pose(CURVE_CONTROL_X, CURVE_CONTROL_Y, Math.toRadians(HEADING_DEG));
        Pose waypoint = new Pose(WAYPOINT_X, WAYPOINT_Y, Math.toRadians(HEADING_DEG));
        Pose park = new Pose(PARK_X, PARK_Y, Math.toRadians(HEADING_DEG));

        paths = new Path[] {
                // 1) curve around the pole
                curve(start, control, waypoint).constant(Math.toRadians(HEADING_DEG)),
                // 2) straight forward into the park zone
                line(waypoint, park).constant(Math.toRadians(HEADING_DEG))
        };

        telemetry.addLine("Close Red Dead Auto ready.");
        telemetry.addData("Start pose", "(%.0f, %.0f) heading %.0f deg", START_X, START_Y, START_HEADING_DEG);
        telemetry.addLine("Place the robot at the start pose, then press Start.");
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

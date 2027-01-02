package org.firstinspires.ftc.teamcode.auto.park;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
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
 * Red Auto Dead - drives FORWARD_IN inches straight ahead from wherever the robot is placed, then stops and holds there.
 * No flywheel, no intake, no ramp. BlueAutoDead does exactly the same; it only gives the blue alliance its own name.
 *
 * The field position is unknown (the move is measured from where the robot starts), so this auto clears the saved
 * auto end pose: TeleOp then starts in the corner (FieldMap.start), like a practice run.
 */
@Autonomous(name = "Red Auto Dead", group = "Auto")
public class RedAutoDead extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    static final double FORWARD_IN = 46.0;

    // Any pose works because only the move matters; heading 0 = facing +x, so +x is straight ahead.
    static final Pose START = new Pose(72, 72, 0);
    static final Pose END = new Pose(72 + FORWARD_IN, 72, 0);

    private Follower follower;
    private Path path;

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        follower = Constants.create(hardwareMap);
        TurretMotor.initAndZero(hardwareMap); // the turret must face straight ahead now; it brakes and does not move
        follower.setPose(START);
        path = line(START, END).constant(0);
        telemetry.addLine(getClass().getSimpleName() + " ready: drives " + FORWARD_IN + " in forward, then stops.");
        telemetry.update();
    }

    @Override
    public void start() {
        clearSavedPoses(); // field position unknown: TeleOp starts in the corner
        follower.setPose(START);
        follower.update();
        follower.follow(path);
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        follower.update(); // after the path ends, the follower holds the end point (the robot stays stopped there)
        telemetry.addData("Driven", "%.1f of %.0f in", follower.pose().x() - START.x(), FORWARD_IN);
        telemetry.addData("Status", follower.atParametricEnd() ? "done, stopped" : "driving");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.update();
        }
    }
}

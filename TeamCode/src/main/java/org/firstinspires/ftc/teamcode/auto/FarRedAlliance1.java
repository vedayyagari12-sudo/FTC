package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.FieldMap;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPIDF;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.subsystems.TurretMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Far Red Alliance 1  -  the field is rotated 180 degrees from blue: x -> 144 - x, y -> 144 - y, heading + 180.
 *
 * Path (field inches):
 *   Start   (9, 136.75), the corner next to our parking, heading 0 (same as TeleOp: FieldMap.start)
 *   Path 1  -> (57, 113)      turning right to face the HIVE, then shoot for AUTO_SHOOT_MS
 *   Path 2  -> (48, 122)      turning around to face the FLOWER, intake
 *   Path 3  -> (57, 113)      shoot for AUTO_SHOOT_MS
 *   Path 4  -> (12, 112.3), partly in the LOADING ZONE (PARK) and off the wall (LEAVE)
 *
 * Order: wait 5 s (partner shoots first) -> flywheel revs up (robot waits) -> Path 1 -> shoot -> Path 2 -> intake (wait for the
 * ramp, 5 in forward into the flower, 2 s, 5 in back) -> Path 3 -> shoot -> Path 4 -> 3 in back -> 3 in left.
 *
 * !! HEADINGS: the screenshot did not show the start/end headings. Change the per-path values below to match your .pp file.
 * !! What happens at each stop (shoot / intake) is my guess - change the times below.
 */
@Autonomous(name = "Far Red Alliance 1", group = "Auto")
public class FarRedAlliance1 extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    /* ---------------- START POSE ---------------- */
    static final double START_X = FAR_RED_START_X;
    static final double START_Y = FAR_RED_START_Y;

    /* ---------------- HEADINGS (degrees) - EDIT TO MATCH YOUR .pp ---------------- */
    static final double START_HEADING_DEG = FAR_RED_START_HEADING_DEG;
    static final double P1_HEADING_DEG = 270;
    static final double P2_HEADING_DEG = 90;   // turns around (180) so the robot's BACK faces the flower
    static final double P3_HEADING_DEG = 270;   // turns back around
    static final double P4_HEADING_DEG = 270;

    /* ---------------- PATH POINTS ---------------- */
    static final double P1_X = 57,    P1_Y = 113;
    static final double P2_X = FieldMap.FLOWERS[0][0], P2_Y = FieldMap.SIZE - FLOWER_STOP_IN; // (48, 122), in front of the far wall's FLOWER
    static final double P3_X = 57,    P3_Y = 113;
    static final double P4_X = 12,    P4_Y = 112.3;  // in the LOADING ZONE, off the wall

    /* ---------------- WAIT AFTER EACH PATH (milliseconds) ---------------- */
    // Path 1 = shoot, Path 2 = intake, Path 3 = shoot, Path 4 = nothing.
    static final double[] WAIT_AFTER_MS = {AUTO_SHOOT_MS, 0, AUTO_SHOOT_MS, 200}; // the flower (Path 2) uses INTAKE_MS below

    /* ---------------- START DELAY: let the alliance partner shoot first ---------------- */
    /* ---------------- AT THE FLOWER ---------------- */
    static final double FLOWER_REACH_IN = 5;    // the ramp lands about 3 in short of the flower: drive this far in, then back out
    static final double INTAKE_MS = 2000;       // intake time after reaching into the flower (2026-12-13)
    static final double RAMP_WAIT_MS = 2500;    // wait at most this long for the ramp to be all the way down before reaching in
    static final double MOVE_TIMEOUT_MS = 1000; // a small move gives up after this long (a wall or the flower stops it)
    static final double END_BACK_IN = 3, END_LEFT_IN = 3; // at the very end: back up, then move left

    static final double START_DELAY_MS = 5000;
    // Start Path 4 no later than this, even in the middle of the second shot, so the robot is parked when auto ends at 30 s.
    static final double PARK_BY_S = 26;

    /* ---------------- MECHANISMS (names, powers and flywheel numbers are in RobotConfig.java) ---------------- */
    static final int ALLIANCE = TurretAim.RED;           // which HIVE the robot shoots at

    private enum State { START_DELAY, REV_WAIT, DRIVING, RAMP_WAIT, FLOWER_FORWARD, FLOWER_INTAKE, FLOWER_BACK, WAITING, END_BACK, END_LEFT, DONE }

    private Follower follower;
    private DcMotorEx flywheel;
    private FlywheelPIDF flywheelPID; // tuned PIDF, same controller as the TeleOps
    private FlowerRamp ramp;         // flower ramp: down while the intake runs at the flower, up otherwise
    private boolean flywheelOn = false;
    private double targetRpm; // SHOT_TABLE RPM for the distance from the shooting spot to the CELL
    private double shotDistanceIn;
    private DcMotor intakeMotor;
    private Servo blockerServo;
    private TurretAim.Result aim; // latest distance to the CELL, shown in telemetry
    private Path[] paths;
    private int step = 0;
    private State state = State.DONE;
    private final ElapsedTime waitTimer = new ElapsedTime();
    private final ElapsedTime driveTimer = new ElapsedTime();
    private double driveLimitMs;
    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        follower = Constants.create(hardwareMap);

        Pose start = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        Pose p1 = new Pose(P1_X, P1_Y, Math.toRadians(P1_HEADING_DEG));
        Pose p2 = new Pose(P2_X, P2_Y, Math.toRadians(P2_HEADING_DEG));
        Pose p3 = new Pose(P3_X, P3_Y, Math.toRadians(P3_HEADING_DEG));
        Pose p4 = new Pose(P4_X, P4_Y, Math.toRadians(P4_HEADING_DEG));

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        // FlywheelPIDF sets the power itself; reverse so shooting = positive power and positive RPM.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setDirection(FLYWHEEL_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);
        flywheelPID = new FlywheelPIDF(flywheel, hardwareMap.voltageSensor.iterator().next());
        ramp = new FlowerRamp(hardwareMap); // nothing moves during INIT; the first update() (at START) sends it all the way up
        // Pedro drives to the shooting spot by odometry; rev to the RPM for that spot's distance to the CELL.
        shotDistanceIn = TurretAim.aim(P1_X, P1_Y, Math.toRadians(P1_HEADING_DEG), ALLIANCE).distanceIn;
        targetRpm = AUTO_FLYWHEEL_PERCENT / 100 * FLYWHEEL_MAX_RPM; // same as that percent in TeleOp
        intakeMotor = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setPower(0);
        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);

        TurretMotor.initAndZero(hardwareMap); // the turret must face straight ahead now; it brakes and does not move

        follower.setPose(start);


        paths = new Path[] {
                line(start, p1).linear(Math.toRadians(START_HEADING_DEG), Math.toRadians(P1_HEADING_DEG)),
                line(p1, p2).linear(Math.toRadians(P1_HEADING_DEG), Math.toRadians(P2_HEADING_DEG)),
                line(p2, p3).linear(Math.toRadians(P2_HEADING_DEG), Math.toRadians(P3_HEADING_DEG)),
                line(p3, p4).linear(Math.toRadians(P3_HEADING_DEG), Math.toRadians(P4_HEADING_DEG))
        };

        telemetry.addLine("Far Red Alliance 1 ready.");
        telemetry.addData("Start pose", "(%.0f, %.0f) heading %.0f deg", START_X, START_Y, START_HEADING_DEG);
        telemetry.addLine(FieldMap.START_NOTE);
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        follower.update();
        updateAim();
        step = 0;
        // Wait first so the alliance partner can shoot, then rev the flywheel and drive.
        autoTimer.reset();
        waitTimer.reset();
        state = State.START_DELAY;
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        follower.update();
        flywheel.setPower(flywheelPID.pidf(flywheelOn ? targetRpm : 0)); // every loop
        ramp.update(); // every loop
        updateAim();

        if (step < 3 && autoTimer.seconds() >= PARK_BY_S) { // out of time: drop everything and go park
            blockerServo.setPosition(BLOCKER_CLOSED_POS);
            intakeMotor.setPower(0);
            flywheelOn = false;
            ramp.raise();
            step = 3;
            Pose now = follower.pose();
            drive(line(now, new Pose(P4_X, P4_Y, Math.toRadians(P4_HEADING_DEG))).linear(now.heading(), Math.toRadians(P4_HEADING_DEG)));
        }

        switch (state) {
            case START_DELAY:
                if (waitTimer.milliseconds() >= START_DELAY_MS) {
                    flywheelOn = true;
                    waitTimer.reset();
                    state = State.REV_WAIT;
                }
                break;

            case REV_WAIT: {
                double t = waitTimer.milliseconds();
                boolean atSpeed = Math.abs(flywheelRpm() - targetRpm) < FLYWHEEL_RPM_TOLERANCE;
                if ((atSpeed && t >= REV_MIN_MS) || t >= REV_TIMEOUT_MS) {
                    drive(paths[0]);
                }
                break;
            }

            case DRIVING:
                if (driveDone()) {
                    runActionAfterPath(step);
                    waitTimer.reset();
                    if (step == 1) {
                        // At the flower: intake on, ramp going down. Wait for the ramp, then reach in.
                        state = State.RAMP_WAIT;
                    } else {
                        state = State.WAITING;
                    }
                }
                break;

            case RAMP_WAIT:
                // The ramp lands about 3 in short of the flower: once it is down, reach in.
                if (ramp.isDown() || waitTimer.milliseconds() >= RAMP_WAIT_MS) {
                    followRobotRelative(FLOWER_REACH_IN, 0, P2_HEADING_DEG);
                    waitTimer.reset();
                    state = State.FLOWER_FORWARD;
                }
                break;

            case FLOWER_FORWARD:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    waitTimer.reset();
                    state = State.FLOWER_INTAKE;
                }
                break;

            case FLOWER_INTAKE:
                if (waitTimer.milliseconds() >= INTAKE_MS) {
                    followRobotRelative(-FLOWER_REACH_IN, 0, P2_HEADING_DEG); // back out of the flower
                    waitTimer.reset();
                    state = State.FLOWER_BACK;
                }
                break;

            case FLOWER_BACK:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    stopActionAfterPath(step); // intake off, ramp up
                    step++;
                    drive(paths[step]);
                }
                break;

            case END_BACK:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    followRobotRelative(0, END_LEFT_IN, P4_HEADING_DEG);
                    waitTimer.reset();
                    state = State.END_LEFT;
                }
                break;

            case END_LEFT:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    state = State.DONE;
                }
                break;

            case WAITING:
                if (waitTimer.milliseconds() >= WAIT_AFTER_MS[step]) {
                    stopActionAfterPath(step);
                    step++;
                    if (step < paths.length) {
                        drive(paths[step]);
                    } else {
                        followRobotRelative(-END_BACK_IN, 0, P4_HEADING_DEG); // last: 3 in back, then 3 in left
                        waitTimer.reset();
                        state = State.END_BACK;
                    }
                }
                break;

            case DONE:
                // Pedro keeps holding the last pose.
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Distance", "%.1f in to the %s CELL", aim.distanceIn, aim.targetFar ? "far" : "audience");
        telemetry.addData("Path step", "%d of %d", Math.min(step + 1, paths.length), paths.length);
        telemetry.addData("Flywheel RPM", "%.0f (target %.0f for %.1f in)", flywheelRpm(), targetRpm, shotDistanceIn);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    /** Short straight move from where the robot is, forward/left in inches from the ROBOT's point of view. */
    private void followRobotRelative(double forwardIn, double leftIn, double headingDeg) {
        Pose now = follower.pose();
        double h = Math.toRadians(headingDeg);
        double dx = forwardIn * Math.cos(h) - leftIn * Math.sin(h);
        double dy = forwardIn * Math.sin(h) + leftIn * Math.cos(h);
        Pose from = new Pose(now.x(), now.y(), h);
        Pose to = new Pose(now.x() + dx, now.y() + dy, h);
        follower.follow(line(from, to).constant(h));
    }

    /** Distance to the HIVE CELL from where the robot is right now (see TurretAim.java). The shooter is fixed; no turret. */
    private void updateAim() {
        Pose p = follower.pose();
        aim = TurretAim.aim(p.x(), p.y(), p.heading(), ALLIANCE);
    }

    /** Starts a drive with a time limit (see AUTO_DRIVE_* in RobotConfig). */
    private void drive(Path path) {
        follower.follow(path);
        driveLimitMs = autoDriveLimitMs(path.curve.length());
        driveTimer.reset();
        state = State.DRIVING;
    }

    /** True when the drive is over. If it ran out of time (blocked?), the robot stops pushing and stays where it is. */
    private boolean driveDone() {
        if (follower.atParametricEnd()) return true;
        if (driveTimer.milliseconds() < driveLimitMs) return false;
        follower.hold(follower.pose());
        return true;
    }

    private double flywheelRpm() {
        return flywheelPID.rpm();
    }

    /** Starts the mechanism for this path. It runs during the wait after the path. */
    private void runActionAfterPath(int pathIndex) {
        switch (pathIndex) {
            case 1: // intake
                intakeMotor.setPower(INTAKE_MOTOR_POWER);
                ramp.lower();
                break;
            case 0:
            case 2: // shoot: flywheel is already running, so feed the balls in (blocker open + intake on, like the TeleOp right trigger)
                blockerServo.setPosition(BLOCKER_OPEN_POS);
                intakeMotor.setPower(INTAKE_MOTOR_POWER);
                break;
            default: // 3: nothing
                break;
        }
    }

    /** Turns the mechanism off when the wait is over. */
    private void stopActionAfterPath(int pathIndex) {
        switch (pathIndex) {
            case 0: // first shot finished
                blockerServo.setPosition(BLOCKER_CLOSED_POS);
                intakeMotor.setPower(0);
                break;
            case 1:
                intakeMotor.setPower(0);
                ramp.raise();
                break;
            case 2: // second shot finished
                flywheelOn = false;
                blockerServo.setPosition(BLOCKER_CLOSED_POS);
                intakeMotor.setPower(0);
                break;
        }
    }

    @Override
    public void stop() {
        if (follower != null) {
            saveAutoEndPose(follower.pose()); // TeleOp starts from here
            follower.stop();
            follower.update();
        }
        if (flywheel != null) flywheel.setPower(0);
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (blockerServo != null) blockerServo.setPosition(BLOCKER_CLOSED_POS);
    }
}

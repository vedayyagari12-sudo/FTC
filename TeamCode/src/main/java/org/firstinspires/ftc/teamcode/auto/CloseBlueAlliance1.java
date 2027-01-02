package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.auto.expir.ExpirAuto.turn;
import static com.pedropathing.api.Paths.curve;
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
 * Close Blue Alliance 1  -  converted from close_blue_allience_1_1.pp (Pedro visualizer v1.5.0).
 *
 * Path (field coordinates in inches, headings in degrees):
 *   Start   (83, 135)  heading 270
 *   Path 1  -> (83, 110)   heading 270 -> 270   shoot for AUTO_SHOOT_MS
 *   Path 2  -> (130.5, 94)   heading 270 -> 0     curves around the HIVE to the blue wall's FLOWER (y 96, where the 2 in left move ends)
 *   Path 3  -> (128, 50) heading 0   -> 180   wait 200 ms after
 *   Then 3 in back and 3 in left: ends at (131, 47), partly in the LOADING ZONE (PARK) and off the wall (LEAVE).
 *
 * Order: flywheel revs up (robot waits) -> Path 1 -> shoot -> Path 2 -> intake while moving
 * 2 in left, wait for the ramp, 5 in forward into the flower, intake 2 s, 5 in back -> Path 3 -> back up 3 in -> 3 in left.
 *
 * Left / forward / backward are from the ROBOT's point of view (using the heading at that point).
 *
 * HOW TO RUN: Driver Station -> Autonomous -> "Close Blue Alliance 1" -> INIT -> Start.
 * Put the robot at the START pose below before pressing INIT.
 *
 * The start heading is 270 so the robot does NOT spin at the beginning: it starts already facing the
 * way Path 1 wants. Place the robot facing 270 degrees (toward the bottom of the field in the visualizer)
 * at the start point before pressing INIT.
 */
@Autonomous(name = "Close Blue Alliance 1", group = "Auto")
public class CloseBlueAlliance1 extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    /* ---------------- START POSE ---------------- */
    static final double START_X = CLOSE_BLUE_START_X;
    static final double START_Y = CLOSE_BLUE_START_Y;
    static final double START_HEADING_DEG = CLOSE_BLUE_START_HEADING_DEG;  // matches Path 1 start heading, so no turn at the beginning

    /* ---------------- PATH POINTS ---------------- */
    // Path 1
    static final double P1_X = 83,  P1_Y = 110;
    static final double P1_START_DEG = 270, P1_END_DEG = 270;
    // Path 2
    static final double FLOWER_Y = FieldMap.FLOWERS[1][1]; // middle of the blue wall's FLOWER (96)
    static final double FLOWER_LEFT_IN = 2;     // stop this far beside it, then slide left onto it
    static final double P2_X = 130.5, P2_Y = FLOWER_Y - FLOWER_LEFT_IN;
    static final double P2_CURVE_X = 105, P2_CURVE_Y = 120; // pulls the path away from the HIVE
    static final double P2_START_DEG = 270, P2_END_DEG = 0;
    // Path 3
    static final double P3_X = 128, P3_Y = 50;     // BACKUP_IN and END_LEFT_IN come after this
    static final double P3_START_DEG = 0,   P3_END_DEG = 180;

    /* ---------------- WAIT AFTER EACH PATH (milliseconds) ---------------- */
    // Path 1 wait = AUTO_SHOOT_MS (RobotConfig), Path 2 wait = intake time, Path 3 = 200.
    static final double INTAKE_MS   = 2000;   // intake time after reaching into the flower (2026-12-13)
    static final double WAIT_AFTER_PATH3_MS = 200;

    /* ---------------- SMALL MOVES (inches, robot's point of view) ---------------- */
    static final double FLOWER_REACH_IN = 5;    // the ramp lands about 3 in short of the flower: drive this far in, then back out
    static final double RAMP_WAIT_MS = 2500;    // wait at most this long for the ramp to be all the way down before reaching in
    static final double MOVE_TIMEOUT_MS = 1000; // a small move gives up after this long (a wall or the flower stops it)
    static final double BACKUP_IN = 3;          // at the very end: back up this far ...
    static final double END_LEFT_IN = 3;        // ... then move this far left

    /* ---------------- MECHANISMS (names, powers and flywheel numbers are in RobotConfig.java) ---------------- */
    static final int ALLIANCE = TurretAim.BLUE;           // which HIVE the robot shoots at

    private DcMotorEx flywheel;
    private FlywheelPIDF flywheelPID; // tuned PIDF, same controller as the TeleOps
    private FlowerRamp ramp;         // flower ramp: down while the intake runs at the flower, up otherwise
    private boolean flywheelOn = false;
    private double targetRpm; // SHOT_TABLE RPM for the distance from the shooting spot to the CELL
    private double shotDistanceIn;
    private DcMotor intakeMotor;
    private Servo blockerServo;
    private TurretAim.Result aim; // latest distance to the CELL, shown in telemetry

    private enum State { REV_WAIT, DRIVING, WAITING, RAMP_WAIT, FLOWER_FORWARD, INTAKE_WAIT, FLOWER_BACK, BACKUP, END_LEFT, DONE }

    private Follower follower;
    private Path[] paths;
    private int step = 0;
    private State state = State.DONE;
    private final ElapsedTime intakeTimer = new ElapsedTime();
    private final ElapsedTime waitTimer = new ElapsedTime();
    private final ElapsedTime driveTimer = new ElapsedTime();
    private double driveLimitMs;

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        follower = Constants.create(hardwareMap);

        Pose start = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        Pose p1 = new Pose(P1_X, P1_Y, Math.toRadians(P1_END_DEG));
        Pose p2 = new Pose(P2_X, P2_Y, Math.toRadians(P2_END_DEG));
        Pose p3 = new Pose(P3_X, P3_Y, Math.toRadians(P3_END_DEG));

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        // FlywheelPIDF sets the power itself; reverse so shooting = positive power and positive RPM.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setDirection(FLYWHEEL_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);
        flywheelPID = new FlywheelPIDF(flywheel, hardwareMap.voltageSensor.iterator().next());
        ramp = new FlowerRamp(hardwareMap); // nothing moves during INIT; the first update() (at START) sends it all the way up
        // Pedro drives to the shooting spot by odometry; rev to the RPM for that spot's distance to the CELL.
        shotDistanceIn = TurretAim.aim(P1_X, P1_Y, Math.toRadians(P1_END_DEG), ALLIANCE).distanceIn;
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
                line(start, p1).linear(Math.toRadians(P1_START_DEG), Math.toRadians(P1_END_DEG)),
                curve(p1, new Pose(P2_CURVE_X, P2_CURVE_Y), p2).linear(Math.toRadians(P2_START_DEG), Math.toRadians(P2_END_DEG)),
                // turn around only between 30% and 90% of the way, clear of the FLOWER
                line(p2, p3).heading(turn(Math.toRadians(P3_START_DEG), Math.toRadians(P3_END_DEG), 0.3, 0.9))
        };

        telemetry.addLine("Close Blue Alliance 1 ready.");
        telemetry.addData("Start pose", "(%.0f, %.0f) heading %.0f deg", START_X, START_Y, START_HEADING_DEG);
        telemetry.addLine("Place the robot at the start pose, then press Start.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        follower.update();
        updateAim();
        step = 0;
        // Spin the flywheel up FIRST and wait for it before driving Path 1.
        startFlywheel();
        waitTimer.reset();
        state = State.REV_WAIT;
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

        switch (state) {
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
                    waitTimer.reset();
                    if (step == 0) {
                        // Path 1 done: flywheel is already at speed. Feed the balls in for AUTO_SHOOT_MS
                        // (blocker open + intake on, like the TeleOp right trigger).
                        blockerServo.setPosition(BLOCKER_OPEN_POS);
                        intakeMotor.setPower(INTAKE_MOTOR_POWER);
                        state = State.WAITING;
                    } else if (step == 1) {
                        // At the flower: intake on, ramp down, slide left onto the FLOWER's middle line (a spot on the map, so
                        // the drive's leftover error is gone before the robot reaches in).
                        intakeMotor.setPower(INTAKE_MOTOR_POWER);
                        ramp.lower();
                        follower.hold(new Pose(P2_X, FLOWER_Y, Math.toRadians(P2_END_DEG)));
                        intakeTimer.reset();
                        state = State.RAMP_WAIT;
                    } else {
                        state = State.WAITING;
                    }
                }
                break;

            case WAITING:
                if (step == 0 && waitTimer.milliseconds() >= AUTO_SHOOT_MS) {
                    flywheelOn = false;
                    blockerServo.setPosition(BLOCKER_CLOSED_POS);
                    intakeMotor.setPower(0);
                    step = 1;
                    drive(paths[1]);
                } else if (step == 2 && waitTimer.milliseconds() >= WAIT_AFTER_PATH3_MS) {
                    followRobotRelative(-BACKUP_IN, 0, P3_END_DEG); // back up 3 in
                    waitTimer.reset();
                    state = State.BACKUP;
                }
                break;

            case RAMP_WAIT:
                // The ramp lands about 3 in short of the flower: once it is down, reach in.
                if (ramp.isDown() || intakeTimer.milliseconds() >= RAMP_WAIT_MS) {
                    followRobotRelative(FLOWER_REACH_IN, 0, P2_END_DEG);
                    waitTimer.reset();
                    state = State.FLOWER_FORWARD;
                }
                break;

            case FLOWER_FORWARD:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    waitTimer.reset();
                    state = State.INTAKE_WAIT;
                }
                break;

            case INTAKE_WAIT:
                if (waitTimer.milliseconds() >= INTAKE_MS) {
                    followRobotRelative(-FLOWER_REACH_IN, 0, P2_END_DEG); // back out of the flower
                    waitTimer.reset();
                    state = State.FLOWER_BACK;
                }
                break;

            case FLOWER_BACK:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    intakeMotor.setPower(0);
                    ramp.raise();
                    step = 2;
                    drive(paths[2]);
                }
                break;

            case BACKUP:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    followRobotRelative(0, END_LEFT_IN, P3_END_DEG); // then 3 in left
                    waitTimer.reset();
                    state = State.END_LEFT;
                }
                break;

            case END_LEFT:
                if (follower.atParametricEnd() || waitTimer.milliseconds() >= MOVE_TIMEOUT_MS) {
                    state = State.DONE;
                }
                break;

            case DONE:
                // Pedro keeps holding the last pose.
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Distance", "%.1f in to the %s CELL", aim.distanceIn, aim.targetFar ? "far" : "audience");
        telemetry.addData("Flywheel RPM", "%.0f (target %.0f for %.1f in)", flywheelRpm(), targetRpm, shotDistanceIn);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    /**
     * Drives a short straight line from where the robot is now, measured from the ROBOT's point of view
     * (forward / left, in inches), keeping the heading fixed at headingDeg.
     */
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

    private void startFlywheel() {
        flywheelOn = true;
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

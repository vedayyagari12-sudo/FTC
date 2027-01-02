package org.firstinspires.ftc.teamcode.auto.expir;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPIDF;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretMotor;

import java.util.ArrayList;
import java.util.List;

/**
 * ExpirAuto - the engine behind the experimental "(expir)" autos. It is separate from the older autos: they do not use
 * it, and nothing here changes them.
 *
 * An auto is a list of steps, written in order in route():
 *   start(x, y, heading)             where the robot is placed
 *   drive(name, x, y, heading)       drive there in a straight line, turning to that heading on the way
 *       .via(x, y)                   ... along a curve pulled toward this point (to go around the HIVE)
 *       .turnBetween(from, by)       ... turning only between these fractions of the path (0 to 1; normally 0.2 to 0.7)
 *       .revFlywheel()               ... with the flywheel spinning up for a shot at the end
 *       .rampDown()                  ... lowering the flower ramp near the end
 *       .maxSpeed(inPerSecond)       ... no faster than this (for drives that end close to a wall or the HIVE)
 *   shoot(name)                      wait until the robot has stopped and the flywheel is at speed, then feed the balls
 *   intake(name).left(2)             intake at a flower: optional alignment moves (robot's view), wait for the ramp,
 *                                    reach 5 in into the flower, intake, back out 5 in
 *   move(name, forward, left)        a small straight move, robot's view (negative = back / right)
 *   pause(name, ms)                  do nothing
 *   park(name, x, y, heading)        the last drive. With parkBy(seconds) the robot drops what it is doing at that time
 *                                    and starts this drive, so it is parked when auto ends
 *
 * Coordinates are Pedro field inches and degrees: origin bottom-left, audience wall y = 0, blue wall x = 144.
 * A mirrored auto writes its route in BLUE coordinates and the engine turns it 180 degrees about the field center for
 * red (x -> 144 - x, y -> 144 - y, heading + 180), the same rule as the older autos.
 *
 * What it does differently from the older autos: every step has a time limit, so a blocked robot moves on instead of
 * waiting forever; each drive starts from where the robot really is; a shot waits for the robot to stop and for the
 * flywheel to reach speed; shooting opens the blocker AND runs the intake (like the TeleOp trigger); the flower ramp uses
 * EXPIR_RAMP_DOWN_POS / EXPIR_RAMP_UP_POS (RobotConfig) and starts lowering on the way to the flower.
 */
public abstract class ExpirAuto extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    /* ---------------- NUMBERS TO TUNE (all the "(expir)" autos share them) ---------------- */
    // The blocker is open and the intake runs this long per shot. 2026-12-13 flywheel log: 3 balls reached the wheel 1.2, 3.3 and 4.0 s after
    // feeding started. Raise it if balls are left in the robot, lower it to save time.
    public static final double SHOOT_MS  = 3500;
    public static final double INTAKE_MS = 2000;   // intake time at a flower after reaching in
    static final double FLOWER_REACH_IN = 5;       // the ramp lands about 3 in short of the flower: reach this far in, then back out
    static final double RAMP_WAIT_MS = 2500;       // wait at most this long (from arriving) for the ramp to be down before reaching in
    static final double SETTLE_TIMEOUT_MS = 800;   // before feeding: wait at most this long for "stopped, facing the HIVE, flywheel at speed"
    static final double HEADING_TOL_DEG = 3;       // "facing the HIVE" = within this many degrees
    static final double SPEED_TOL_IN_S  = 4;       // "stopped" = slower than this ...
    static final double SPOT_TOL_IN     = 1.5;     // ... and this close to the shooting spot
    static final double DRIVE_IN_PER_S  = 25;      // slowest average speed a drive is allowed: its time limit is 1 s + length / this
    static final double NUDGE_TIMEOUT_MS = 1000;   // time limit for each small move at a flower
    static final double TURN_FROM = 0.2;           // a drive keeps its old heading for this fraction of its path (clear of the wall or HIVE it leaves) ...
    static final double TURN_BY   = 0.7;           // ... and has finished turning by this fraction, so it arrives facing the right way
    static final double RAMP_LOWER_WITHIN_IN = 30; // .rampDown() starts lowering this close to the flower ...
    static final double RAMP_LOWER_AFTER_IN  = 10; // ... but not before the robot has driven this far (ramp clear of the HIVE)
    static final double MIN_PATH_IN = 0.5;         // shorter than this is not a path: hold the target instead

    protected final int alliance;   // TurretAim.RED or TurretAim.BLUE: which HIVE the robot shoots at
    protected final boolean mirror; // true = route() is written in BLUE coordinates and the robot plays red

    private Follower follower;
    private DcMotorEx flywheel;
    private FlywheelPIDF flywheelPID; // tuned PIDF, same controller as the TeleOps
    private DcMotor intakeMotor;
    private Servo blockerServo;
    private FlowerRamp ramp;
    private boolean flywheelOn;
    private double targetRpm;

    private final List<Step> steps = new ArrayList<>();
    private Pose startPose, lastTarget; // lastTarget = where the last drive was going (shots and flower moves use its heading)
    private int index;                  // the step that is running; steps.size() when the route is finished
    private int parkIndex = -1;
    private double parkBySeconds = Double.MAX_VALUE;
    private final ElapsedTime autoTimer = new ElapsedTime(), stepTimer = new ElapsedTime();

    protected ExpirAuto(int alliance, boolean mirror) {
        this.alliance = alliance;
        this.mirror = mirror;
    }

    /** The route: call start(...) once, then the steps in order. */
    protected abstract void route();

    /* ---------------- WORDS FOR route() ---------------- */

    protected void start(double x, double y, double headingDeg) {
        startPose = field(x, y, headingDeg);
    }

    protected Drive drive(String name, double x, double y, double headingDeg) {
        Drive d = new Drive(name, field(x, y, headingDeg));
        steps.add(d);
        return d;
    }

    protected void shoot(String name) {
        steps.add(new Shoot(name));
    }

    protected Intake intake(String name) {
        Intake i = new Intake(name);
        steps.add(i);
        return i;
    }

    /** A small straight move, robot's point of view (negative forward = back, negative left = right). */
    protected void move(String name, double forward, double left) {
        steps.add(new Move(name, forward, left));
    }

    protected void pause(String name, double ms) {
        steps.add(new Step(name, ms) {});
    }

    protected Drive park(String name, double x, double y, double headingDeg) {
        parkIndex = steps.size();
        return drive(name, x, y, headingDeg);
    }

    /** Start the park(...) drive no later than this many seconds into auto, whatever the robot is doing. */
    protected void parkBy(double seconds) {
        parkBySeconds = seconds;
    }

    private Pose field(double x, double y, double headingDeg) {
        return mirror ? new Pose(144 - x, 144 - y, Math.toRadians(headingDeg + 180))
                      : new Pose(x, y, Math.toRadians(headingDeg));
    }

    /* ---------------- STEPS ---------------- */

    /** One thing the robot does: begin() once, then done() every loop until it is true or timeoutMs has passed, then end() once. */
    protected abstract class Step {
        final String name;
        double timeoutMs;

        Step(String name, double timeoutMs) {
            this.name = name;
            this.timeoutMs = timeoutMs;
        }

        void begin() {}
        boolean done() { return false; } // false = the step ends when its time is up
        void end() {}
    }

    protected class Drive extends Step {
        private final Pose target;
        private Pose via, from;
        private boolean rev, rampDown;
        private double turnFrom = TURN_FROM, turnBy = TURN_BY, maxSpeed;

        Drive(String name, Pose target) {
            super(name, NUDGE_TIMEOUT_MS);
            this.target = target;
        }

        /** Curve instead of a straight line: the path bends toward this point (it does not pass through it). */
        public Drive via(double x, double y) {
            via = field(x, y, 0);
            return this;
        }

        /** Keep the old heading until `from`, turn until `by`, then keep the new heading (fractions of the path, 0 to 1). */
        public Drive turnBetween(double from, double by) {
            if (!(0 <= from && from < by && by <= 1)) throw new IllegalArgumentException("turnBetween needs 0 <= from < by <= 1");
            turnFrom = from;
            turnBy = by;
            return this;
        }

        /** Speed limit for this drive, in inches per second. For drives that end close to a wall or the HIVE. */
        public Drive maxSpeed(double inPerSecond) {
            maxSpeed = inPerSecond;
            return this;
        }

        public Drive revFlywheel() {
            rev = true;
            return this;
        }

        public Drive rampDown() {
            rampDown = true;
            return this;
        }

        @Override
        void begin() {
            from = follower.pose();
            lastTarget = target;
            if (rev) spinUpFor(target);
            if (from.distance(target) < MIN_PATH_IN) {
                follower.hold(target);
                return;
            }
            Path path = via == null ? line(from, target) : curve(from, via, target);
            timeoutMs = 1000 + 1000 * path.curve.length() / DRIVE_IN_PER_S;
            path = path.heading(turn(from.heading(), target.heading(), turnFrom, turnBy));
            if (maxSpeed > 0) path = path.with(Constants.foresightConfig.maxVelocityConstraint.at(maxSpeed));
            follower.follow(path);
        }

        @Override
        boolean done() {
            Pose now = follower.pose();
            if (rampDown && now.distance(target) < RAMP_LOWER_WITHIN_IN && now.distance(from) > RAMP_LOWER_AFTER_IN) ramp.lower();
            return follower.atParametricEnd();
        }
    }

    protected class Shoot extends Step {
        private boolean feeding;
        private final ElapsedTime feedTimer = new ElapsedTime();

        Shoot(String name) {
            super(name, SETTLE_TIMEOUT_MS + SHOOT_MS + 500);
        }

        @Override
        void begin() {
            feeding = false;
            spinUpFor(lastTarget); // already spinning after .revFlywheel(); this covers a shot with no drive before it
        }

        @Override
        boolean done() {
            if (!feeding) {
                boolean ready = settled() && Math.abs(flywheelPID.rpm() - targetRpm) < FLYWHEEL_RPM_TOLERANCE;
                if (!ready && stepTimer.milliseconds() < SETTLE_TIMEOUT_MS) return false;
                blockerServo.setPosition(BLOCKER_OPEN_POS); // blocker open + intake on, like the TeleOp right trigger
                intakeMotor.setPower(INTAKE_MOTOR_POWER);
                feedTimer.reset();
                feeding = true;
            }
            return feedTimer.milliseconds() >= SHOOT_MS;
        }

        @Override
        void end() {
            blockerServo.setPosition(BLOCKER_CLOSED_POS);
            intakeMotor.setPower(0);
            flywheelOn = false;
        }
    }

    /**
     * At a flower: intake on and ramp down, then the alignment moves (.left / .forward), then wait for the ramp to be all
     * the way down, reach FLOWER_REACH_IN forward into the flower (the ramp lands about 3 in short of it), intake for
     * INTAKE_MS, back out the same distance, ramp up and intake off.
     */
    protected class Intake extends Step {
        private final List<double[]> moves = new ArrayList<>(); // {forward, left} inches from the robot's point of view
        private int move;                                       // index into moves; the reach in and back out come after them
        private boolean reaching, holding, backing;
        private final ElapsedTime moveTimer = new ElapsedTime();

        Intake(String name) {
            super(name, 0);
        }

        public Intake forward(double inches) {
            moves.add(new double[] {inches, 0});
            return this;
        }

        public Intake left(double inches) {
            moves.add(new double[] {0, inches});
            return this;
        }

        @Override
        void begin() {
            timeoutMs = (moves.size() + 2) * NUDGE_TIMEOUT_MS + RAMP_WAIT_MS + INTAKE_MS + 500;
            intakeMotor.setPower(INTAKE_MOTOR_POWER);
            ramp.lower();
            move = -1;
            reaching = holding = backing = false;
            nextMove();
        }

        @Override
        boolean done() {
            boolean moved = follower.atParametricEnd() || moveTimer.milliseconds() >= NUDGE_TIMEOUT_MS;
            if (move < moves.size()) {
                if (moved) nextMove();
            } else if (!reaching) {
                if (ramp.isDown() || stepTimer.milliseconds() >= RAMP_WAIT_MS) { // ramp is down: reach into the flower
                    moveBy(FLOWER_REACH_IN, 0);
                    reaching = true;
                }
            } else if (!holding) {
                if (moved) {
                    holding = true;
                    moveTimer.reset();
                }
            } else if (!backing) {
                if (moveTimer.milliseconds() >= INTAKE_MS) {
                    moveBy(-FLOWER_REACH_IN, 0); // back out of the flower
                    backing = true;
                }
            } else {
                return moved;
            }
            return false;
        }

        private void nextMove() {
            move++;
            if (move < moves.size()) moveBy(moves.get(move)[0], moves.get(move)[1]);
        }

        @Override
        void end() {
            intakeMotor.setPower(0);
            ramp.raise();
        }
    }

    /** A small straight move, robot's point of view, from where the last move was aiming. Used by move(...) in routes. */
    protected class Move extends Step {
        private final double forward, left;

        Move(String name, double forward, double left) {
            super(name, NUDGE_TIMEOUT_MS);
            this.forward = forward;
            this.left = left;
        }

        @Override
        void begin() {
            moveBy(forward, left);
        }

        @Override
        boolean done() {
            return follower.atParametricEnd();
        }
    }

    /**
     * Drive a short straight line `forward` / `left` inches (robot's point of view) from where the last drive or move was
     * aiming (not from where the robot is: a drive ends a little early and still moving), keeping that heading.
     */
    private void moveBy(double forward, double left) {
        double h = lastTarget.heading();
        lastTarget = new Pose(lastTarget.x() + forward * Math.cos(h) - left * Math.sin(h),
                              lastTarget.y() + forward * Math.sin(h) + left * Math.cos(h), h);
        Pose now = follower.pose();
        if (now.distance(lastTarget) < MIN_PATH_IN) follower.hold(lastTarget);
        else follower.follow(line(now, lastTarget).constant(h));
        if (currentIntake() != null) currentIntake().moveTimer.reset();
    }

    private Intake currentIntake() {
        return index < steps.size() && steps.get(index) instanceof Intake ? (Intake) steps.get(index) : null;
    }

    /* ---------------- HELPERS ---------------- */

    /** Flywheel on, at the auto shooting speed (AUTO_FLYWHEEL_PERCENT in RobotConfig). The pose is not used any more. */
    private void spinUpFor(Pose p) {
        targetRpm = AUTO_FLYWHEEL_PERCENT / 100 * FLYWHEEL_MAX_RPM; // same as that percent in TeleOp (RobotConfig)
        flywheelOn = true;
    }

    /** True when the last drive is over and the robot is on its target, nearly stopped and facing the way the drive asked for. */
    private boolean settled() {
        Pose now = follower.pose();
        Velocity v = follower.velocity();
        double offDeg = Math.toDegrees(Math.IEEEremainder(now.heading() - lastTarget.heading(), 2 * Math.PI));
        return follower.atParametricEnd() && now.distance(lastTarget) < SPOT_TOL_IN
                && Math.hypot(v.vx, v.vy) < SPEED_TOL_IN_S && Math.abs(offDeg) < HEADING_TOL_DEG;
    }

    /** Heading plan for a drive: keep h0 until `from`, turn the short way to h1 until `by`, then keep h1. */
    public static Interpolator turn(double h0, double h1, double from, double by) {
        PiecewiseInterpolator p = Interpolator.piecewise();
        if (from > 0) p.until(from, Interpolator.constant(h0));
        p.until(by, Interpolator.linear(h0, h1));
        if (by < 1) p.until(1, Interpolator.constant(h1));
        return p;
    }

    private void allOff() {
        flywheelOn = false;
        blockerServo.setPosition(BLOCKER_CLOSED_POS);
        intakeMotor.setPower(0);
        ramp.raise();
    }

    private void beginStep() {
        if (index >= steps.size()) return;
        stepTimer.reset();
        steps.get(index).begin();
    }

    /* ---------------- OPMODE ---------------- */

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        follower = Constants.create(hardwareMap);
        TurretMotor.initAndZero(hardwareMap); // the turret must face straight ahead now; it brakes and does not move

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // FlywheelPIDF sets the power itself
        flywheel.setDirection(FLYWHEEL_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);
        flywheelPID = new FlywheelPIDF(flywheel, hardwareMap.voltageSensor.iterator().next());
        intakeMotor = hardwareMap.dcMotor.get(INTAKE_MOTOR_NAME);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setPower(0);
        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);
        blockerServo.setPosition(BLOCKER_CLOSED_POS);
        ramp = new FlowerRamp(hardwareMap, EXPIR_RAMP_DOWN_POS, EXPIR_RAMP_UP_POS); // nothing moves during INIT; the first update() sends it up

        route();
        if (startPose == null || steps.isEmpty()) throw new IllegalStateException("route() must call start(...) and add steps");
        follower.setPose(startPose);
        lastTarget = startPose;

        telemetry.addLine(getClass().getSimpleName() + " ready, " + steps.size() + " steps.");
        telemetry.addData("Start pose", "(%.0f, %.0f) heading %.0f deg", startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addLine("Place the robot at the start pose, then press Start.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        follower.update();
        autoTimer.reset();
        index = 0;
        beginStep();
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

        if (index < steps.size()) {
            Step step = steps.get(index);
            if (index < parkIndex && autoTimer.seconds() >= parkBySeconds) { // out of time: drop this step and go park
                step.end();
                allOff();
                index = parkIndex;
                beginStep();
            } else {
                boolean done = step.done();
                if (done || stepTimer.milliseconds() >= step.timeoutMs) {
                    step.end();
                    index++;
                    if (index < steps.size()) {
                        beginStep(); // done() of the new step is first asked next loop, after follower.update() has seen its path
                    } else {
                        allOff();
                        if (!done) follower.hold(follower.pose()); // ran out of time (blocked?): stop pushing, stay here
                    }
                }
            }
        }

        Pose pose = follower.pose();
        telemetry.addData("Step", index < steps.size() ? (index + 1) + " of " + steps.size() + ": " + steps.get(index).name : "finished");
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Flywheel RPM", "%.0f (target %.0f)", flywheelPID.rpm(), flywheelOn ? targetRpm : 0);
        telemetry.addData("Ramp", ramp.status());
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
        if (flywheel != null) flywheel.setPower(0);
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (blockerServo != null) blockerServo.setPosition(BLOCKER_CLOSED_POS);
    }
}

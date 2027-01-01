package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import org.firstinspires.ftc.teamcode.subsystems.RgbLight;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.HiveTags;
import org.firstinspires.ftc.teamcode.subsystems.TurretGuard;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Arrays;
import java.util.List;

/**
 * AprilTag Testing (Red) - reads the HIVE AprilTags with the "Webcam" camera and turns the turret to center on the
 * middle of the open CELL's 4 tags. AprilTagTestingBlue extends this class; only the HIVE it aims at differs.
 * Camera, tag IDs and the centering math are in HiveTags.java.
 *
 * ASSUMES the camera rides on the turret and looks where the shooter shoots.
 *
 * CONTROLS
 *   Gamepad 1 left stick / right stick : drive / turn (Pedro, same as Red TeleOp)
 *   Gamepad 2 right stick X            : turn the turret by hand (overrides the auto-centering while pushed)
 *   Gamepad 2 Y                        : auto-centering ON / OFF (starts ON)
 * The turret encoder is zeroed at INIT (turret facing the start) and never turns past TurretGuard's limits.
 * If the encoder is not counting, the turret stops until the OpMode is restarted.
 */
@TeleOp(name = "AprilTag Testing Red")
public class AprilTagTestingRed extends OpMode {

    private RgbLight rgbLight;   // color changes every 3 seconds

    // The two CELLs on this alliance's HIVE. AprilTagTestingBlue overrides these two.
    List<String> hiveClusters() { return Arrays.asList("RED SCORING", "RED AUDIENCE"); }
    String allianceName() { return "Red"; }

    HiveTags tags;
    DcMotorEx turretMotor;
    Follower follower;

    final TurretGuard guard = new TurretGuard();
    boolean autoAim = true;
    boolean yReady = true;

    @Override
    public void init() {
        rgbLight = new RgbLight(hardwareMap);
        tags = new HiveTags(hardwareMap);

        turretMotor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turretMotor.setDirection(TURRET_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // the turret must face the start when INIT is pressed
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setPower(0);

        follower = Constants.create(hardwareMap); // Pedro 3, drive only

        telemetry.addLine("AprilTag Testing " + allianceName() + " ready. Turret must face straight ahead now. "
                + "Aims at " + hiveClusters() + ". GP2: right stick X turret by hand, Y auto-centering on/off.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        rgbLight.update();
    }

    @Override
    public void loop() {
        rgbLight.update();
        /* -------- DRIVE (gamepad1), same as Red TeleOp -------- */
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * TURN_SCALE);
        follower.update();

        /* -------- READ THE TAGS -------- */
        List<AprilTagDetection> detections = tags.detections();
        HiveTags.Cell target = tags.bestCell(hiveClusters(), detections);

        /* -------- TURRET -------- */
        if (!gamepad2.y) yReady = true;
        if (gamepad2.y && yReady) {
            autoAim = !autoAim;
            yReady = false;
        }
        int ticks = turretMotor.getCurrentPosition();
        double turretDeg = ticks / TURRET_TICKS_PER_DEG;
        double stickX = gamepad2.right_stick_x;
        double power;
        String mode;
        if (Math.abs(stickX) > TURRET_STICK_DEADZONE) {
            power = Math.signum(stickX) * TURRET_MOTOR_POWER;
            mode = "by hand";
        } else if (autoAim && target != null) {
            power = HiveTags.aimPower(target.bearingDeg);
            mode = power == 0 ? "CENTERED" : "centering";
        } else {
            power = 0;
            mode = autoAim ? "no HIVE tags in view" : "auto-centering OFF";
        }
        power = guard.limit(power, turretDeg, ticks, getRuntime()); // never past the limits, also by hand
        if (guard.atLimit) mode += " (at the limit)";
        if (guard.encoderDead) mode = TurretGuard.DEAD_MESSAGE;
        turretMotor.setPower(power);

        /* -------- TELEMETRY -------- */
        telemetry.addData("Turret", "%s, %.0f deg from start, power %.2f", mode, turretDeg, power);
        telemetry.addData("Target", target == null ? "none"
                : String.format("%s, middle of %d of 4 tags at %.1f deg (+ = left)", target.name, target.tagsSeen, target.bearingDeg));
        tags.addTelemetry(telemetry, detections, hiveClusters());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turretMotor != null) turretMotor.setPower(0);
        if (follower != null) { follower.stop(); follower.update(); }
        if (tags != null) tags.close();
    }
}

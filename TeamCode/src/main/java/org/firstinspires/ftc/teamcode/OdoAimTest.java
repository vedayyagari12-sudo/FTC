package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

/**
 * odoAimTest - Red TeleOp with the turret aiming itself at one fixed point on the field, using odometry only.
 * Every other control (drive, flywheel, intake, shooting, flower ramp, backspin ramp, ...) is exactly Red TeleOp's,
 * because this class extends RedTeleOp and only replaces updateTurret().
 *
 * HOW IT WORKS
 *   The Pinpoint gives the robot's x, y and heading. The angle from the robot to (AIM_X, AIM_Y) minus the robot
 *   heading is where the turret must point. The turret encoder is zeroed at INIT, so the turret must face straight
 *   ahead (the robot's front) when INIT is pressed, with the robot on the TeleOp start spot (72, 12, heading 90).
 *
 * WHERE THE AIM POINT CAME FROM
 *   2026-12-16: robot driven from the park corner start (72, 12) to under the HIVE read x -8.5, y 74.0 on the
 *   Driver Hub. The HIVE top is about 40 in above the turret: that matters for flywheel speed, not for the turret angle.
 *
 * TURRET CONTROLS (the rest are Red TeleOp's, see RedTeleOp.java)
 *   Gamepad 2 RIGHT STICK BUTTON: aim ON / OFF (starts ON)
 *   Gamepad 2 right stick X     : turn the turret by hand, ONLY while the aim is OFF
 */
@TeleOp(name = "odoAimTest")
public class OdoAimTest extends RedTeleOp {

    /* ---------------- AIM POINT (field inches, same coordinates as "Robot pose" on the Driver Hub) ---------------- */
    static final double AIM_X = -8.5;
    static final double AIM_Y = 74.0;
    // 2026-12-16 test: at -1.0 the turret turned AWAY from the HIVE, so back to 1.0. Use -1.0 if it turns away again.
    static final double AIM_SIGN = 1.0;
    // How far the turret may turn each way from the start in this test. The wires are too short for 180, so this is
    // smaller than RobotConfig.TURRET_MAX_DEG. Raise it only if the wires allow.
    static final double AIM_LIMIT_DEG = 90.0;

    boolean aimOn = true;
    boolean aimToggleReady = true;

    @Override
    public void init() {
        super.init();
        telemetry.addLine(String.format("odoAimTest: turret aims at (%.1f, %.1f). Turret must face straight ahead now.", AIM_X, AIM_Y));
        telemetry.update();
    }

    @Override
    void updateTurret(Pose pose) {
        if (!gamepad2.right_stick_button) aimToggleReady = true;
        if (gamepad2.right_stick_button && aimToggleReady) {
            aimOn = !aimOn;
            aimToggleReady = false;
        }

        // Turret angle, + = LEFT (counter-clockwise). The encoder counts up turning RIGHT (positive power).
        double turretLeftDeg = -turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;

        // Field angle to the aim point, minus the robot heading = turret angle needed (+ = left), wrapped to -180..180.
        // Measure from the turret pivot, not the robot center (TurretAim.PIVOT_*: 5.5 in behind center, TODO re-measure).
        double h = pose.heading();
        double px = pose.x() + TurretAim.PIVOT_FORWARD_IN * Math.cos(h) - TurretAim.PIVOT_LEFT_IN * Math.sin(h);
        double py = pose.y() + TurretAim.PIVOT_FORWARD_IN * Math.sin(h) + TurretAim.PIVOT_LEFT_IN * Math.cos(h);
        double dx = AIM_X - px;
        double dy = AIM_Y - py;
        double fieldDeg = Math.toDegrees(Math.atan2(dy, dx));
        double wanted = AIM_SIGN * wrapDeg(fieldDeg - Math.toDegrees(pose.heading()));
        double targetLeftDeg = Range.clip(wanted, -AIM_LIMIT_DEG, AIM_LIMIT_DEG);
        double distanceIn = Math.hypot(dx, dy);

        double power;
        String mode;
        if (aimOn) {
            power = HiveTags.aimPower(targetLeftDeg - turretLeftDeg); // positive power turns RIGHT; the stick is ignored
            mode = power == 0 ? "AIM ON, on target" : "AIM ON, aiming";
        } else if (Math.abs(gamepad2.right_stick_x) > TURRET_STICK_DEADZONE) {
            power = Math.signum(gamepad2.right_stick_x) * TURRET_MOTOR_POWER;
            mode = "AIM OFF (R-stick button), by hand";
        } else {
            power = 0;
            mode = "AIM OFF (R-stick button), stick to turn";
        }
        // Never past +-AIM_LIMIT_DEG from the start (also by hand), so the wires are not pulled.
        if ((power > 0 && -turretLeftDeg >= AIM_LIMIT_DEG) || (power < 0 && -turretLeftDeg <= -AIM_LIMIT_DEG)) {
            power = 0;
            mode += " (at the limit)";
        }
        turretMotor.setPower(power);

        telemetry.addData("Turret", "%s, now %.1f deg, target %.1f deg (+ = left), power %.2f", mode, turretLeftDeg, targetLeftDeg, power);
        telemetry.addData("Aim point", "(%.1f, %.1f), %.1f in away", AIM_X, AIM_Y, distanceIn);
    }

    /** Wraps an angle in degrees to -180..180. */
    static double wrapDeg(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }
}

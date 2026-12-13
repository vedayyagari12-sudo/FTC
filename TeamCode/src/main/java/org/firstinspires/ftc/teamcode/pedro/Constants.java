package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit; // needed by AutoTune's Pinpoint output

import java.util.OptionalDouble; // needed if you ever use a Custom pod type

/**
 * Pedro Pathing 3 constants for the BIOBUZZ drivetrain.
 *
 * Three blocks below get REPLACED by AutoTune output (open the "Java" tab in AutoTune and
 * paste over the whole block, from "public static ..." to the closing ");"):
 *   1) drivetrainConfig  <- Mecanum Procedure
 *   2) localizerConfig   <- Pinpoint Procedure
 *   3) foresightConfig   <- Foresight Procedure
 *
 * See PEDRO_TUNING_CHECKLIST.md in the project root for the full step-by-step.
 */
public class Constants {

    // ===================== 1) DRIVETRAIN  (paste Mecanum Procedure output here) =====================
    // CONFIRMED by AutoTune Mecanum Procedure (2026-10-11). Names match physical wheel positions.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("FrontLeft");
                c.backLeftName.set("BackLeft");
                c.frontRightName.set("FrontRight");
                c.backRightName.set("BackRight");

                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

                // Pasted AutoTune output will not include this line - keep it so teleop holds with brake.
                c.manualBrakeMode.set(true);
            }
    );

    // ===================== 2) LOCALIZER  (paste Pinpoint Procedure output here) =====================
    // goBILDA Swing Arm pods, Pinpoint named "pinpoint" on Control Hub I2C port 1.
    // Offsets measured by hand. Localization test: x goes up pushing forward, y goes up pushing left,
    // and x/y stay within about 5 in during a full spin (2026-10-17).
    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
                c.xPodOffset.set(3.625); // re-measured 2026-12-09: forward pod ~3.625 in LEFT of center (positive = left)
                c.yPodOffset.set(-7.0); // re-measured 2026-12-09: sideways pod ~7 in BEHIND center (negative = behind)
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // re-verified 2026-12-10 after moving pods: x goes UP when pushed forward
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // verify with Localization Test: y must go UP when pushed LEFT, DOWN when pushed right
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );

    // ===================== 3) FORESIGHT  (paste Foresight Procedure output here) =====================
    // From AutoTune Foresight Procedure (re-run 2026-12-10 after fixing the y pod direction).
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.11509059072735804);
                Controller secondaryTranslationalForward = Controller.proportional(0.042522897996536364);
                Controller primaryTranslationalLateral = Controller.proportional(0.20673636548390428);
                Controller secondaryTranslationalLateral = Controller.proportional(0.07638356294887814);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012019751249614742));
                c.brake.set(Controller.proportionalFeedforward(0.01021678856217253));

                c.headingFeedback.set(Controller.proportional(3.3172075542235797));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03395883834155211, 0.006885311946117536));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0489950722810584, 0.05299810825875766));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.096503877706545E-4, 8.914862701253535E-4));

                c.maxAchievableForwardVelocity.set(84.96199324565673);
                c.maxAchievableStrafeVelocity.set(73.96525882881136);
                c.naturalForwardDeceleration.set(77.46974879076974);
                c.naturalStrafeDeceleration.set(101.97905356945174);
            }
    );

    // ===================== Follower factory (do not edit) =====================
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
//
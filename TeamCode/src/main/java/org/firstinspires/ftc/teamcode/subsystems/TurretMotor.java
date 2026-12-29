package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_DIRECTION;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.TURRET_MOTOR_NAME;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * TurretMotor - sets up the turret motor and decides when its encoder is zeroed (zero = turret facing straight ahead).
 *
 * The limits in TurretGuard are only right if the zero is right. Zeroing at every TeleOp INIT was wrong when TeleOp was
 * restarted in a match with the turret turned: 100 deg right became the new "straight ahead", and the 150 deg limit
 * let it turn to 250. The hub keeps counting between OpModes, so now:
 *   - every auto zeroes at INIT (the turret faces straight ahead at the start of a match),
 *   - every other OpMode keeps that zero, tests too. They only zero if nothing has since the Robot Controller app started.
 *     To zero by hand: Red / Blue TeleOp, gamepad 2 X between INIT and START.
 */
public class TurretMotor {
    private static boolean zeroed = false; // lives as long as the Robot Controller app, like RobotConfig.autoEndPose

    /** For autos: the turret must face straight ahead when INIT is pressed. The motor brakes and does not move. */
    public static DcMotorEx initAndZero(HardwareMap hardwareMap) {
        DcMotorEx motor = setUp(hardwareMap);
        zero(motor);
        return motor;
    }

    /** For TeleOps: keeps the zero from the auto or the last TeleOp, so a restart does not move the limits. */
    public static DcMotorEx initKeepZero(HardwareMap hardwareMap) {
        DcMotorEx motor = setUp(hardwareMap);
        if (!zeroed) zero(motor);
        return motor;
    }

    /** Makes the way the turret faces now "straight ahead". */
    public static void zero(DcMotorEx motor) {
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        zeroed = true;
    }

    private static DcMotorEx setUp(HardwareMap hardwareMap) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        motor.setDirection(TURRET_DIRECTION < 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // does not change the encoder count
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }
}

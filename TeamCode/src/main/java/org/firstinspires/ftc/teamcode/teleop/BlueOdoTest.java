package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/** Blue Odo Test - exactly Red Odo Test (read how to test there), for the blue HIVE and the blue corner. */
@TeleOp(name = "Blue Odo Test")
public class BlueOdoTest extends RedOdoTest {
    @Override
    int alliance() { return TurretAim.BLUE; }
}

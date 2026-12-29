package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * Blue TeleOp - exactly RedTeleOp (same controls, hardware and shooter); only auto-aim and the distance
 * readout use the BLUE HIVE (x = 84.75 in TurretAim). Change behaviour in RedTeleOp and both alliances get it.
 */
@TeleOp(name = "Blue TeleOp")
public class BlueTeleOp extends RedTeleOp {
    @Override
    int alliance() { return TurretAim.BLUE; }
}

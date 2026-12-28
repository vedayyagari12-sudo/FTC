package org.firstinspires.ftc.teamcode.auto.expir;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * Close Red 2 Tip (expir) - exactly Close Blue 2 Tip (expir), turned 180 degrees about the field center for red
 * (x -> 144 - x, y -> 144 - y, heading + 180). Change the route in CloseBlue2TipExpir and both alliances get it.
 *
 * Red points: start (61, 8) facing 90, shot 1 (61, 34), flower 1 (13.5, 52) on the red wall, shots 2 and 3 (57, 113),
 * flower 2 (47.4, 131.4) on the far wall, park (11, 109) in the red box.
 *
 * Place the robot at (61, 8) facing 90 (away from the audience) before INIT.
 */
@Autonomous(name = "Close Red 2 Tip (expir)", group = "Auto")
public class CloseRed2TipExpir extends CloseBlue2TipExpir {

    public CloseRed2TipExpir() {
        super(TurretAim.RED, true);
    }
}

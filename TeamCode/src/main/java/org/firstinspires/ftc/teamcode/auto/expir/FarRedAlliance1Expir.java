package org.firstinspires.ftc.teamcode.auto.expir;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * Far Red Alliance 1 (expir) - the Far Red path from the team's Pedro Path Visualizer picture (2026-12-13),
 * run by the ExpirAuto engine. The older "Far Red Alliance 1" is untouched.
 *
 * Points measured off the picture, good to about 1 inch:
 *   Start   (64, 135) heading 270
 *   Path 1  -> (57, 113)      shoot
 *   Path 2  -> (47.4, 131.4)  the flower on the far wall: reach 5 in into the flower, intake, back out
 *   Path 3  -> (57, 113)      shoot again
 *   Path 4  -> (6.1, 112.3)   the red box on the red wall
 * Changed from the picture: Path 4 ends at x = 10, because an 18 in robot's center cannot get closer than 9 in to
 * the wall. The picture shows no headings: they are the older auto's (270 to shoot, 90 at the flower, 270 to park).
 * As in the older auto, the robot waits 5 s first so the partner can tip the HIVE.
 *
 * Place the robot at the start pose, facing 270 (toward the audience), before INIT.
 */
@Autonomous(name = "Far Red Alliance 1 (expir)", group = "Auto")
public class FarRedAlliance1Expir extends ExpirAuto {

    public FarRedAlliance1Expir() {
        super(TurretAim.RED, false);
    }

    @Override
    protected void route() {
        start(64, 135, 270);
        pause("Wait for the partner to shoot", 5000);
        drive("Path 1: to the shooting spot", 57, 113, 270).revFlywheel();
        shoot("Shoot 1");
        drive("Path 2: to the flower", 47.4, 131.4, 90).rampDown();
        intake("Intake at the flower");
        drive("Path 3: back to the shooting spot", 57, 113, 270).revFlywheel();
        shoot("Shoot 2");
        park("Path 4: park in the red box", 10, 112.3, 270).maxSpeed(30);
        move("End: 3 in back", -3, 0);
        move("End: 3 in left", 0, 3);
    }
}

package org.firstinspires.ftc.teamcode.auto.expir;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * Close Blue Alliance 1 (expir) - the Close Blue path from the team's Pedro Path Visualizer picture (2026-12-13),
 * run by the ExpirAuto engine. The older "Close Blue Alliance 1" is untouched.
 *
 * Points measured off the picture, good to about 1 inch:
 *   Start   (83, 136) heading 270
 *   Path 1  -> (83, 110)     shoot
 *   Path 2  -> (130.5, 92)   the flower on the blue wall: 2 in left, reach 5 in into the flower, intake, back out
 *   Path 3  -> (135.2, 40.6) the blue box on the blue wall
 * Changed from the picture:
 *   - Path 2 is a gentle curve, not a straight line, and the robot turns in its second half. Straight, with an 18 in
 *     robot, a corner passes about 2 in from the corner of the HIVE structure as the picture draws it.
 *   - Path 3 ends at x = 134: an 18 in robot's center cannot get closer than 9 in to the wall.
 * The picture shows no headings: the robot faces the blue wall (0) at the flower, as in the older auto, and keeps
 * facing it on Path 3 so it never turns next to the wall.
 *
 * Place the robot at the start pose, facing 270 (toward the audience), before INIT.
 */
@Autonomous(name = "Close Blue Alliance 1 (expir)", group = "Auto")
public class CloseBlueAlliance1Expir extends ExpirAuto {

    public CloseBlueAlliance1Expir() {
        super(TurretAim.BLUE, false);
    }

    @Override
    protected void route() {
        start(83, 136, 270);
        drive("Path 1: to the shooting spot", 83, 110, 270).maxSpeed(30).revFlywheel();
        shoot("Shoot");
        drive("Path 2: to the flower", 130.5, 92, 0).via(105, 120).turnBetween(0.5, 0.9).rampDown();
        intake("Intake at the flower").left(2);
        park("Path 3: park in the blue box", 134, 40.6, 0).maxSpeed(40);
        move("End: 3 in back", -3, 0);
        move("End: 3 in left", 0, 3);
    }
}

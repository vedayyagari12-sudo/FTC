package org.firstinspires.ftc.teamcode.auto.expir;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * Close Blue 2 Tip (expir) - experimental auto that tries to tip the blue HIVE twice. Separate from every other auto.
 * "Close Red 2 Tip (expir)" runs this same route turned 180 degrees for red.
 *
 * The near CELL of the HIVE (blue: the far-wall end) starts raised with 3 nectars in it. The plan, in blue coordinates:
 *   1. Shoot the preload into the near CELL from (83, 110). That should tip the HIVE: near CELL down, other CELL up.
 *   2. Intake at the flower on the side wall (130.5, 92).
 *   3. Drive around the HIVE to its other end and shoot into the CELL that is now raised, from (87, 31).
 *   4. Intake at the flower on the end wall (96.6, 12.6), come back to (87, 31) and shoot again for the second tip.
 *   5. Park in the alliance's box (133, 35), sliding in sideways at low speed, then 3 in back and 3 in left.
 * At each flower the robot waits for the ramp, reaches 5 in into the flower, intakes 2 s and backs out.
 *
 * Where the points come from: the start, the first shot, flower 1 and the blue box are the Close Blue points in the
 * team's Pedro Path Visualizer picture (2026-12-13). The second shooting spot and flower 2 are the Far Red points in
 * that picture, turned 180 degrees for blue. The red version therefore uses the picture's Far Red points as drawn.
 *
 * The flower ramp goes down to EXPIR_RAMP_DOWN_POS (in RobotConfig) for each flower and back to EXPIR_RAMP_UP_POS after it.
 * If time runs short, the robot starts parking 27 s into auto, whatever it is doing.
 *
 * Place the robot at (83, 136) facing 270 (toward the audience) before INIT.
 */
@Autonomous(name = "Close Blue 2 Tip (expir)", group = "Auto")
public class CloseBlue2TipExpir extends ExpirAuto {

    public CloseBlue2TipExpir() {
        this(TurretAim.BLUE, false);
    }

    protected CloseBlue2TipExpir(int alliance, boolean mirror) {
        super(alliance, mirror);
    }

    @Override
    protected void route() {
        start(83, 136, 270);
        parkBy(27);

        drive("To shot 1", 83, 110, 270).maxSpeed(30).revFlywheel();
        shoot("Shot 1: near CELL, first tip");

        // A gentle curve that turns in its second half: a straight line passes about 2 in from the HIVE's corner.
        drive("To flower 1 (side wall)", 130.5, 92, 0).via(105, 120).turnBetween(0.5, 0.9).rampDown();
        intake("Flower 1").left(2);

        // The curve runs down the side wall and comes in at the HIVE's other end; the robot turns after it has left the wall.
        drive("Around the HIVE to shot 2", 87, 31, 90).via(116, 15).turnBetween(0.4, 0.8).revFlywheel();
        shoot("Shot 2: other CELL");

        drive("To flower 2 (end wall)", 96.6, 12.6, 270).rampDown();
        intake("Flower 2");

        drive("Back to the shooting spot", 87, 31, 90).revFlywheel();
        shoot("Shot 3: other CELL, second tip");

        park("Park in the box", 133, 35, 90).maxSpeed(30);
        move("End: 3 in back", -3, 0);
        move("End: 3 in left", 0, 3);
    }
}

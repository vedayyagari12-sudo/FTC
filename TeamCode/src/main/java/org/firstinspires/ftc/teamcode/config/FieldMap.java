package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * FieldMap - the BIOBUZZ field as a coordinate plane, in inches. Picture: doc/field-map.svg
 *
 *   (0, 144)  far wall, opposite the audience    (144, 144)
 *     +-------------------F---------------------------+
 *     |RED start >                                    |
 *     |                                               |
 *     P red parking                                   |
 *     |               red CELL    blue CELL           F
 *     | - - - - - - - - halfway, y = 72 - - - - - - - |
 *     F               red CELL    blue CELL           |
 *     |                                  blue parking P
 *     |                                               |
 *     |                                   < BLUE start|
 *     +---------------------------F-------------------+
 *   (0, 0)            audience wall              (144, 0)
 *
 * x = 0 is the red wall, x = 144 the blue wall. Heading: 0 faces the blue wall, 90 the far wall, 180 the red wall, 270 the audience.
 * Red's side is blue's turned half way round: x -> 144 - x, y -> 144 - y, heading + 180.
 * Odometry (follower.pose()) is where the robot's CENTER is on this map. TeleOp and the Far autos start in the corner (start()
 * below); the Close autos start on the other end wall (RobotConfig).
 *
 * From the Competition Manual (section 9 TU06, section 10 TU14). The official field can be 1 in off: measure yours if the aim is off.
 */
public class FieldMap {
    public static final double SIZE = 144;      // wall to wall, both ways
    public static final double HALFWAY_Y = 72;  // the HIVEs tip over this line: each has one CELL on both sides of it

    /* ---------------- HIVES: only the raised CELL scores, and each opening faces its own half of the field ---------------- */
    public static final double HIVE_SEP = 12.75;  // red HIVE x = 72 - 12.75, blue HIVE x = 72 + 12.75
    public static final double CELL_OFF = 16.5;   // CELL opening center is this far from the halfway line (derived - measure your field)
    public static final double CELL_Z   = 58.3;   // CELL opening center height in inches (derived - measure your field)

    /* ---------------- FLOWERS: the middle of each ball hole, about 2.5 in from its wall ---------------- */
    public static final double[][] FLOWERS = {{48, 141.5}, {141.5, 96}, {96, 2.5}, {2.5, 48}}; // far, blue, audience, red wall
    public static final double FLOWER_DEPTH_IN = 5; // how far a FLOWER sticks out from its wall (manual drawings)

    /* ---------------- ROBOT ---------------- */
    public static final double ROBOT_WIDTH_IN  = 14.5;  // front and back. Count anything that sticks out and touches the wall first
    public static final double ROBOT_LENGTH_IN = 18;    // sides

    public static final String START_NOTE =
            "Put the robot in the corner next to our parking: BACK flat on our own wall, LEFT side flat on the end wall.";

    /**
     * START: the corner next to our parking. Back (14.5 in) flat on our own wall, where our drivers stand, and left side (18 in)
     * flat on the end wall, so the front points straight across the field. Facing this way the turret can follow the HIVE on our
     * whole side of the field, over the halfway line too, without turning the robot. (Stay 8 in off our wall there: a FLOWER.)
     */
    public static Pose start(int alliance) {
        return alliance == TurretAim.RED
                ? new Pose(ROBOT_LENGTH_IN / 2, SIZE - ROBOT_WIDTH_IN / 2, 0)                       // (9, 136.75), faces the blue wall
                : new Pose(SIZE - ROBOT_LENGTH_IN / 2, ROBOT_WIDTH_IN / 2, Math.toRadians(180));    // (135, 7.25), faces the red wall
    }

    /**
     * END: parked, back still on our own wall. That is the start moved to the robot's right, into the middle of our LOADING ZONE
     * (red x 0 to 11, y 96 to 120; blue x 133 to 144, y 24 to 48). This is for the end of TELEOP: the LEAVE points need the robot off
     * the wall when AUTO ends, so the autos stop about 4 in out from the wall, still partly in the zone.
     */
    public static Pose park(int alliance) {
        return alliance == TurretAim.RED
                ? new Pose(ROBOT_LENGTH_IN / 2, 108, 0)
                : new Pose(SIZE - ROBOT_LENGTH_IN / 2, 36, Math.toRadians(180));
    }
}

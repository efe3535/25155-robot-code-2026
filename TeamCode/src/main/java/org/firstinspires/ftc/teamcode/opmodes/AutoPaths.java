package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * The autonomous route, written for RED. {@link Alliance} turns every pose 180 degrees about the field
 * center for BLUE, so only the red numbers live here.
 *
 * The robot's shooter faces its BACK, the intake its FRONT.
 *
 *   start: shoot the preload without moving
 *   -> toGarden (straight off the wall, turn to 180, then down next to the audience wall)
 *   -> intoGarden (intake on, along the wall into the GARDEN POLLEN) -> gardenToShoot -> shoot them
 *   -> shootToCollect1 -> intoCollect1 (intake on, left-wall FLOWER) -> collect1ToShoot -> shoot 1
 *   -> intoCollect2 (intake on, rear-wall FLOWER) -> collect2ToShoot -> shoot 2
 *
 * Every heading change is spread over a whole path, so the robot never spins on the spot, and never
 * turns within reach of a wall. Routes past the HIVE go through extra waypoints; all were checked with
 * the robot's full footprint (441 x 400 mm) to stay >= 1 in from the walls and >= 3.5 in from the HIVE.
 */
@Configurable
public class AutoPaths {
    private static final PoseFactory RED = PoseFactory.degrees();

    // ---------------------------------------------------------------- STARTING POSE ----
    /**
     * Where the robot is placed at the start, preloaded: front against the audience wall (G304: touching
     * the perimeter wall), shooter toward the HIVE.
     */
    public static final Pose STARTING_POSE = RED.of(58, Field.ROBOT_FRONT, -90);
    // ------------------------------------------------------------------------------------

    /**
     * Straight out from the start, still at -90: far enough from the audience wall (> 12 in, the
     * robot's center-to-corner reach) to turn without a corner touching it.
     */
    private static final Pose WALL_EXIT = RED.of(58, 16.9314, -90);

    /**
     * GARDEN pickup: the robot drives along the audience wall toward the left wall, intake first
     * (heading 180), sweeping up the line of GARDEN POLLEN (centers 1.4 in off the wall, x = 1.4 to
     * 9.8). Both gaps below are read when the auto is INITialized, so they can be changed in Panels.
     */
    /**
     * Gap between the robot's left side and the audience wall while sweeping, inches. Negative aims
     * that far into the wall, so the robot leans on it and slides along it: it can't go in, and the
     * follower keeps pushing it gently against the wall.
     */
    public static double GARDEN_WALL_GAP = -1.0;
    /** Gap left between the robot's front and the left wall where the sweep stops, inches. */
    public static double GARDEN_END_GAP = 0.5;
    /** Turned from -90 to 180 here, far enough from the walls that the corners can't touch them. */
    private static final Pose GARDEN_TURN = RED.of(30, 16.9314, 180);
    /** Away from the walls and 9 in clear of the left-wall FLOWER, before turning toward SHOOT. */
    private static final Pose GARDEN_EXIT = RED.of(24, 76, 180);

    /** West of the HIVE, so leaving SHOOT for the left-wall FLOWER doesn't clip the HIVE's corner. */
    private static final Pose TO_COLLECT_1 = RED.of(21.6698, 96, 180);
    /** Facing 180 so the intake leads into the left-wall FLOWER. */
    private static final Pose COLLECT_1_APPROACH = RED.of(21.6698, 47.0, 180);
    private static final Pose COLLECT_1 = RED.of(11.3348, 47.0, 180);         // at the left-wall FLOWER
    private static final Pose SHOOT_POSITION = RED.of(46.39, 123.4902, 0);    // heading computed below
    private static final Pose COLLECT_2 = RED.of(46.39, 129.9884, 90);        // at the rear-wall FLOWER

    /** Every shot after the preload: the shooter points at the rear-side CELL. ~106.7 degrees. */
    public static final Pose SHOOT = SHOOT_POSITION.withHeading(
            Field.shooterHeading(SHOOT_POSITION, Field.RED_REAR_CELL));

    public final Pose start, wallExit, gardenTurn, gardenStart, garden, gardenExit;
    public final Pose toCollect1, collect1Approach, collect1, shoot, collect2;

    public AutoPaths(Alliance alliance) {
        double gardenY = Field.ROBOT_HALF_WIDTH + GARDEN_WALL_GAP;
        // Down next to the audience wall, front ~6 in short of the balls.
        Pose gardenStartRed = RED.of(26, gardenY, 180);
        Pose gardenRed = RED.of(Field.ROBOT_FRONT + GARDEN_END_GAP, gardenY, 180);

        start = alliance.apply(STARTING_POSE);
        wallExit = alliance.apply(WALL_EXIT);
        gardenTurn = alliance.apply(GARDEN_TURN);
        gardenStart = alliance.apply(gardenStartRed);
        garden = alliance.apply(gardenRed);
        gardenExit = alliance.apply(GARDEN_EXIT);
        toCollect1 = alliance.apply(TO_COLLECT_1);
        collect1Approach = alliance.apply(COLLECT_1_APPROACH);
        collect1 = alliance.apply(COLLECT_1);
        shoot = alliance.apply(SHOOT);
        collect2 = alliance.apply(COLLECT_2);
    }

    /**
     * After the preload: straight off the wall holding -90, turns to 180 away from the walls, then
     * slides down next to the audience wall, intake leading.
     */
    public Path toGarden() {
        return Paths.path(
                Paths.line(start, wallExit).constant(wallExit),
                Paths.line(wallExit, gardenTurn).linear(wallExit, gardenTurn),
                Paths.line(gardenTurn, gardenStart).constant(gardenStart));
    }

    /** Along the audience wall into the GARDEN POLLEN, intake first. Intake runs. */
    public Path intoGarden() {
        return Paths.line(gardenStart, garden).constant(garden);
    }

    /** Out from the corner still at 180, then to SHOOT, turning on the way. */
    public Path gardenToShoot() {
        return Paths.path(
                Paths.line(garden, gardenExit).constant(gardenExit),
                Paths.line(gardenExit, shoot).linear(gardenExit, shoot));
    }

    /** West to clear the HIVE while turning to 180, then down the left side to the FLOWER approach. */
    public Path shootToCollect1() {
        return Paths.path(
                Paths.line(shoot, toCollect1).linear(shoot, toCollect1),
                Paths.line(toCollect1, collect1Approach).constant(collect1Approach));
    }

    /** Into the left-wall FLOWER along y = 47, intake leading. Intake runs. */
    public Path intoCollect1() {
        return Paths.line(collect1Approach, collect1).constant(collect1);
    }

    /** Up the left side to SHOOT, turning so the shooter faces the CELL. */
    public Path collect1ToShoot() {
        return Paths.line(collect1, shoot).linear(collect1, shoot);
    }

    /** Straight into the rear-wall FLOWER along x = 46.39, turning to face it. Intake runs. */
    public Path intoCollect2() {
        return Paths.line(shoot, collect2).linear(shoot, collect2);
    }

    /** Back out to SHOOT, turning the shooter to the CELL again. */
    public Path collect2ToShoot() {
        return Paths.line(collect2, shoot).linear(collect2, shoot);
    }
}

package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Route of the FLOWER auto, written for RED and turned 180 degrees about the field center for BLUE.
 * The robot starts across the field from the usual start: front against the REAR wall, shooter (back)
 * toward the HIVE, and works the rear-wall FLOWER at (48, 144) right next to it.
 *
 *   start: shoot the preload without moving
 *   -> toFlower (back off the wall to line up below the FLOWER, still facing it)
 *   -> open the servos, intake on -> intoFlower (drive up to it) -> wait to collect
 *   -> flowerToShoot (intake idling) -> shoot -> toPark (LOADING ZONE) -> done
 *
 * No heading changes near a wall except the small 90 -> 107 turn to SHOOT; all checked with the
 * robot's full footprint to stay >= 1.5 in from the walls and >= 18 in from the HIVE.
 */
public class FlowerAutoPaths {
    private static final PoseFactory RED = PoseFactory.degrees();

    /** Front against the rear wall, straight across from the usual start; the back faces the CELL. */
    public static final Pose STARTING_POSE = RED.of(58, 144 - Field.ROBOT_FRONT, 90);
    /** Lined up below the rear-wall FLOWER, facing it, ~11 in short of it. */
    private static final Pose FLOWER_APPROACH = RED.of(46.39, 118, 90);
    /** Up at the FLOWER (the same spot the first auto collects from). */
    private static final Pose FLOWER = RED.of(46.39, 129.9884, 90);
    /** In the LOADING ZONE (left wall, y 96-119): left side 1.5 in off the wall, about half inside. */
    private static final Pose PARK = RED.of(Field.ROBOT_HALF_WIDTH + 1.5, 107.5, 90);

    public final Pose start, flowerApproach, flower, shoot, park;

    public FlowerAutoPaths(Alliance alliance) {
        start = alliance.apply(STARTING_POSE);
        flowerApproach = alliance.apply(FLOWER_APPROACH);
        flower = alliance.apply(FLOWER);
        shoot = alliance.apply(AutoPaths.SHOOT);
        park = alliance.apply(PARK);
    }

    /** Off the wall and over to line up below the FLOWER, still facing it. */
    public Path toFlower() {
        return Paths.line(start, flowerApproach).constant(flowerApproach);
    }

    /** Straight up to the FLOWER, intake first. */
    public Path intoFlower() {
        return Paths.line(flowerApproach, flower).constant(flower);
    }

    /** Back out to SHOOT, turning the shooter to the CELL. */
    public Path flowerToShoot() {
        return Paths.line(flower, shoot).linear(flower, shoot);
    }

    /** Over to the LOADING ZONE to park. */
    public Path toPark() {
        return Paths.line(shoot, park).linear(shoot, park);
    }
}

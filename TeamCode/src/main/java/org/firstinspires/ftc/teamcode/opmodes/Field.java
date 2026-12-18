package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

/**
 * BIOBUZZ field geometry for the red alliance, in Pedro coordinates (inches, radians). Use
 * {@link Alliance#apply} to get the blue equivalent.
 *
 * Coordinates follow the manual's TILE grid (Figure 9-5): the origin is the audience-side corner of
 * column A, x runs from column A to F, y runs from row 1 (audience wall) to row 6 (rear wall).
 * Red owns columns A-C (x < 72) during AUTO (G304, G402) and its drivers stand on the left wall.
 *
 * Measured from the TU11 manual figures, so expect +/- 1-2 in. Check them on a real field.
 */
public final class Field {
    private Field() {}

    // Robot frame, measured from the wheelbase center (the point Pedro tracks): 231 mm to the front
    // edge, 210 mm to the back edge (441 mm long overall).
    public static final double ROBOT_FRONT = 231 / 25.4;
    public static final double ROBOT_BACK = 210 / 25.4;
    // About 400 mm wide, so 200 mm from the center to each side.
    public static final double ROBOT_HALF_WIDTH = 200 / 25.4;

    // HIVE frame footprint (9.6.1: 49.46 in wide, 38.95 in deep, centered on the field).
    public static final double HIVE_MIN_X = 47.3, HIVE_MAX_X = 96.7;
    public static final double HIVE_MIN_Y = 52.5, HIVE_MAX_Y = 91.5;

    // Red's two CELLS sit in column C, centered at x ~59, 18.8 in apart about the pivot at y = 72
    // (9.6.2). The audience-side one starts upward; each TIP swaps which one is up. An upward CELL's
    // opening (20 in wide, ~53-66 in off the floor) faces its own end of the field.
    public static final Pose RED_AUDIENCE_CELL = new Pose(59, 72 - 9.4);
    public static final Pose RED_REAR_CELL = new Pose(59, 72 + 9.4);

    // Red GARDEN: the audience-wall strip in the corner by the red ALLIANCE AREA (x = 0), ~23 in long.
    // Its 4 POLLEN (2.8 in balls) start in a line along the audience wall from that corner (10.3.1),
    // centers at y = 1.4 and x = 1.4, 4.2, 7.0, 9.8.
    public static final double POLLEN_DIAMETER = 2.8;
    public static final double GARDEN_POLLEN_END_X = 4 * POLLEN_DIAMETER;

    // Red LOADING ZONE: left wall, ~23 in along the wall by ~11 in deep. PARK = at least partly inside.
    public static final double LOADING_ZONE_MIN_Y = 96, LOADING_ZONE_MAX_Y = 119, LOADING_ZONE_DEPTH = 11;

    /**
     * The heading that points the back of the robot, where the shooter is, at target from position.
     */
    public static double shooterHeading(Pose position, Pose target) {
        double toTarget = Math.atan2(target.y() - position.y(), target.x() - position.x());
        return Angle.normalizeSigned(toTarget + Math.PI);
    }
}

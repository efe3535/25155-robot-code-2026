package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.Prism.Color;

/**
 * Field poses are written once, from the red side, and converted for blue.
 *
 * The BIOBUZZ field is rotationally symmetric: blue's side is red's side turned 180 degrees about the
 * field center (72, 72). Red's LOADING ZONE is on the left wall toward the rear, blue's is on the right
 * wall toward the audience; red's GARDEN is in the audience-left corner, blue's in the rear-right one.
 */
public enum Alliance {
    RED,
    BLUE;

    /** The LED color for this alliance. */
    public Color color() {
        return this == RED ? Color.RED : Color.BLUE;
    }

    /**
     * AprilTag IDs on this alliance's two CELLS (manual 9.9): red 30-33 rear, 34-37 audience side;
     * blue 38-41 audience side, 42-45 rear.
     */
    public int firstTagId() {
        return this == RED ? 30 : 38;
    }

    public int lastTagId() {
        return this == RED ? 37 : 45;
    }

    public Pose apply(Pose redPose) {
        if (this == RED)
            return redPose;
        return new Pose(144 - redPose.x(), 144 - redPose.y(), Angle.normalizeSigned(redPose.heading() + Math.PI));
    }
}

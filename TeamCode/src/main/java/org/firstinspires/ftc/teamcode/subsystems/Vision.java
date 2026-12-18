package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/**
 * Limelight 3A ("limelight" in the robot configuration) finding the AprilTag cluster under a CELL.
 *
 * In BIOBUZZ every CELL has 4 tags in a row on its bottom face (manual 9.9, Figure 9-15):
 *   30-33 red rear, 34-37 red audience side, 38-41 blue audience side, 42-45 blue rear,
 * with the tag centers 6.5 and 2.75 in. either side of the cluster center, in ID order. The target is
 * the cluster center.
 *
 * Default (USE_3D false): from the tags' horizontal angles in the image (tx) only, which doesn't depend
 * on how the camera is tilted, so the tilt needn't be known. tx = 0 means the robot faces the target.
 *   - 2+ different tags in view: fits a line through their angles against their place in the row and
 *     takes it at the row's middle: the cluster center.
 *   - 1 tag: aims at that tag (up to a few degrees off the center, less the farther away).
 * USE_3D true: from the tags' 3D positions instead (see locate3d()); needs the true camera tilt
 * (CAMERA_PITCH_DEG + the servo mount angle) and "Full 3D" on.
 * Only IDs passed to setTagIds() count.
 *
 * Limelight setup (http://limelight.local:5801), pipeline PIPELINE: AprilTag, family 36h11, tag size
 * 82.55 mm ("Full 3D" on for the distance, and for USE_3D).
 *
 * Optional like the LEDs: without "limelight" in the configuration, hasTarget() is always false.
 */
@Configurable
public class Vision {
    public static int PIPELINE = 0;
    /** Results older than this are ignored, in seconds. */
    public static double MAX_RESULT_AGE = 0.25;
    /** Aim from 3D positions instead of image angles. Off: the camera tilt isn't known. */
    public static boolean USE_3D = false;
    /**
     * How far the camera is tilted up from level, in degrees, with its servo mount at 0. Only used with
     * USE_3D. Measured on the robot (2026-12-18): the camera makes 123 degrees with the floor, i.e. it
     * looks 57 up, with the mount at 77 -> 57 - 77 = -20.
     */
    public static double CAMERA_PITCH_DEG = -20;
    /**
     * Added to the target's horizontal angle, in degrees. If the camera isn't mounted pointing exactly
     * where the robot should aim, set this so a target straight ahead of the aim reads 0.
     */
    public static double TX_OFFSET_DEG = 0;

    /** Lowest BIOBUZZ CELL tag ID; clusters are 4 consecutive IDs from here. */
    private static final int FIRST_CELL_TAG = 30;
    private static final int TAGS_PER_CELL = 4;
    /** Each tag's center along the row from the cluster center, in inches, in ID order. */
    private static final double[] TAG_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};
    private static final int CELLS = 4;

    /** How the current target was found, for telemetry. */
    public enum Method { NONE, ANGLE_FIT, ROW_FIT, REMEMBERED_ROW, SINGLE_TAG, ANGLES_ONLY }

    private final Limelight3A limelight;
    private double lastTimestamp = Double.NaN;
    private int minTagId = Integer.MIN_VALUE, maxTagId = Integer.MAX_VALUE;

    // Per CELL: the row's direction (lowest ID toward highest) on the field, as an angle, and its
    // horizontal length per inch along the row (less than 1 when the row is tilted).
    private final double[] rowFieldAngle = new double[CELLS];
    private final double[] rowScale = new double[CELLS];
    private final boolean[] rowKnown = new boolean[CELLS];

    private boolean hasTarget, isNewResult;
    private double txDeg, ageSeconds, distanceIn;
    private int cell = Integer.MIN_VALUE;
    private int tagsSeen;
    private Method method = Method.NONE;

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(PIPELINE);
            limelight.start();
        }
    }

    /** Only tags with IDs in this range (inclusive) are aimed at; others are ignored. */
    public void setTagIds(int min, int max) {
        minTagId = min;
        maxTagId = max;
    }

    /** Camera tilt this loop: CAMERA_PITCH_DEG plus the servo mount's angle. */
    private double pitchDeg = 0;

    /**
     * Reads the newest result. Called by Robot every loop, with the robot's field heading (radians),
     * used to remember which way each CELL's tag row runs, and the camera mount's tilt (degrees).
     */
    public void update(double headingRad, double mountDeg) {
        pitchDeg = CAMERA_PITCH_DEG + mountDeg;
        isNewResult = false;
        hasTarget = false;
        if (limelight == null)
            return;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid())
            return;

        ageSeconds = (result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency()) / 1000;
        if (ageSeconds > MAX_RESULT_AGE)
            return;

        List<LLResultTypes.FiducialResult> tags = cellTags(result.getFiducialResults());
        if (tags.isEmpty())
            return;

        locate(tags, headingRad);
        hasTarget = true;
        isNewResult = result.getTimestamp() != lastTimestamp;
        lastTimestamp = result.getTimestamp();
    }

    private static int cellOf(int tagId) {
        return Math.floorDiv(tagId - FIRST_CELL_TAG, TAGS_PER_CELL);
    }

    private boolean allowed(int tagId) {
        return tagId >= minTagId && tagId <= maxTagId
                && tagId >= FIRST_CELL_TAG && tagId < FIRST_CELL_TAG + CELLS * TAGS_PER_CELL;
    }

    /**
     * Picks one CELL and returns its tags in view. Keeps the CELL it saw last if it's still in view, so
     * it doesn't jump between CELLS; otherwise takes the one nearest the middle of the image.
     */
    private List<LLResultTypes.FiducialResult> cellTags(List<LLResultTypes.FiducialResult> all) {
        List<LLResultTypes.FiducialResult> picked = new ArrayList<>();
        if (all == null)
            return picked;

        int best = Integer.MIN_VALUE;
        double bestAbsTx = Double.MAX_VALUE;
        boolean lastCellInView = false;
        for (LLResultTypes.FiducialResult tag : all) {
            int id = tag.getFiducialId();
            if (!allowed(id))
                continue;
            if (cellOf(id) == cell)
                lastCellInView = true;
            if (Math.abs(tag.getTargetXDegrees()) < bestAbsTx) {
                bestAbsTx = Math.abs(tag.getTargetXDegrees());
                best = cellOf(id);
            }
        }
        if (lastCellInView)
            best = cell;
        if (best == Integer.MIN_VALUE)
            return picked;

        for (LLResultTypes.FiducialResult tag : all)
            if (allowed(tag.getFiducialId()) && cellOf(tag.getFiducialId()) == best)
                picked.add(tag);
        cell = best;
        return picked;
    }

    /** Sets txDeg, distanceIn and method from the picked CELL's tags. */
    private void locate(List<LLResultTypes.FiducialResult> tags, double headingRad) {
        tagsSeen = tags.size();
        if (USE_3D)
            locate3d(tags, headingRad);
        else
            locateFromAngles(tags);
    }

    /**
     * From image angles only. Within one cluster tx changes almost linearly along the row, so a line
     * fitted through (place in row, tx) gives the center's tx where the place is 0.
     */
    private void locateFromAngles(List<LLResultTypes.FiducialResult> tags) {
        int n = tags.size();
        double meanAlong = 0, meanTx = 0, meanDist = 0;
        int distCount = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            meanAlong += alongOf(tag) / n;
            meanTx += tag.getTargetXDegrees() / n;
            // Straight-line distance to the tag: doesn't depend on the tilt either. 0 without Full 3D.
            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            double d = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (d > 0) {
                meanDist += d;
                distCount++;
            }
        }
        distanceIn = distCount > 0 ? meanDist / distCount : Double.NaN;

        double ss = 0, slope = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            double d = alongOf(tag) - meanAlong;
            ss += d * d;
            slope += d * (tag.getTargetXDegrees() - meanTx);
        }
        if (ss > 0) {
            slope /= ss;
            txDeg = meanTx - meanAlong * slope + TX_OFFSET_DEG;
            method = Method.ANGLE_FIT;
        } else {
            txDeg = meanTx + TX_OFFSET_DEG;
            method = Method.SINGLE_TAG;
        }
    }

    private double alongOf(LLResultTypes.FiducialResult tag) {
        return TAG_OFFSET_IN[tag.getFiducialId() - FIRST_CELL_TAG - cell * TAGS_PER_CELL];
    }

    /** From 3D positions: exact when the camera tilt is known. */
    private void locate3d(List<LLResultTypes.FiducialResult> tags, double headingRad) {
        // Each tag's position level with the floor, in the camera's view: forward and right, inches.
        int n = 0;
        double[] fwd = new double[tags.size()], right = new double[tags.size()], along = new double[tags.size()];
        double pitch = Math.toRadians(pitchDeg);
        for (LLResultTypes.FiducialResult tag : tags) {
            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            // Limelight camera space: x right, y down, z out of the lens. All zero without Full 3D.
            if (p.x == 0 && p.y == 0 && p.z == 0)
                continue;
            fwd[n] = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
            right[n] = p.x;
            along[n] = alongOf(tag);
            n++;
        }

        if (n == 0) {
            double sum = 0;
            for (LLResultTypes.FiducialResult tag : tags)
                sum += tag.getTargetXDegrees();
            txDeg = sum / tags.size() + TX_OFFSET_DEG;
            distanceIn = Double.NaN;
            method = Method.ANGLES_ONLY;
            return;
        }

        double centerFwd, centerRight;
        boolean differentTags = false;
        for (int i = 1; i < n; i++)
            differentTags |= along[i] != along[0];

        if (differentTags) {
            // Least-squares line through the tags: position = center + along * row.
            double meanAlong = 0, meanFwd = 0, meanRight = 0;
            for (int i = 0; i < n; i++) {
                meanAlong += along[i] / n;
                meanFwd += fwd[i] / n;
                meanRight += right[i] / n;
            }
            double ss = 0, rowFwd = 0, rowRight = 0;
            for (int i = 0; i < n; i++) {
                double d = along[i] - meanAlong;
                ss += d * d;
                rowFwd += d * (fwd[i] - meanFwd);
                rowRight += d * (right[i] - meanRight);
            }
            rowFwd /= ss;
            rowRight /= ss;
            centerFwd = meanFwd - meanAlong * rowFwd;
            centerRight = meanRight - meanAlong * rowRight;

            // Remember the row on the field. Right is clockwise, so its field angle subtracts.
            rowFieldAngle[cell] = headingRad + Math.atan2(-rowRight, rowFwd);
            rowScale[cell] = Math.hypot(rowFwd, rowRight);
            rowKnown[cell] = true;
            method = Method.ROW_FIT;
        } else if (rowKnown[cell]) {
            double angle = rowFieldAngle[cell] - headingRad;
            double rowFwd = Math.cos(angle) * rowScale[cell], rowRight = -Math.sin(angle) * rowScale[cell];
            centerFwd = fwd[0] - along[0] * rowFwd;
            centerRight = right[0] - along[0] * rowRight;
            method = Method.REMEMBERED_ROW;
        } else {
            centerFwd = fwd[0];
            centerRight = right[0];
            method = Method.SINGLE_TAG;
        }

        txDeg = Math.toDegrees(Math.atan2(centerRight, centerFwd)) + TX_OFFSET_DEG;
        distanceIn = Math.hypot(centerFwd, centerRight);
    }

    public void stop() {
        if (limelight != null)
            limelight.stop();
    }

    public boolean isConnected() {
        return limelight != null;
    }

    /** A fresh target is in view. */
    public boolean hasTarget() {
        return hasTarget;
    }

    /** True only in the loop a new camera frame with a target arrived. */
    public boolean isNewResult() {
        return isNewResult;
    }

    /** How far right of the aim point the CELL's center is, in degrees (negative = left). */
    public double getTxDeg() {
        return txDeg;
    }

    /**
     * Distance to the CELL's tags, inches; NaN without Full 3D. Straight-line from the camera by default,
     * along the floor with USE_3D.
     */
    public double getDistanceIn() {
        return distanceIn;
    }

    /** How old the current result's image is, in seconds. */
    public double getAgeSeconds() {
        return ageSeconds;
    }

    /** How many of the target CELL's 4 tags are in view. */
    public int getTagsSeen() {
        return tagsSeen;
    }

    public Method getMethod() {
        return method;
    }

    /** The target CELL, for telemetry, e.g. "red rear (30-33)". */
    public String getCellName() {
        int first = FIRST_CELL_TAG + cell * TAGS_PER_CELL;
        String name;
        switch (cell) {
            case 0: name = "red rear"; break;
            case 1: name = "red audience"; break;
            case 2: name = "blue audience"; break;
            case 3: name = "blue rear"; break;
            default: name = "tags";
        }
        return String.format("%s (%d-%d)", name, first, first + TAGS_PER_CELL - 1);
    }
}

package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * One POLLEN shot, the same in AUTO and TELEOP. The intake feeds the shooter through the gate:
 *
 *   SPIN_UP    the shooter runs up to SHOOT_RPM; the gate stays closed. The intake turns at
 *              IDLE_INTAKE_RPM from the start of the shot until feeding, so the balls it holds don't
 *              drop back out.
 *   OPEN_GATE  once the shooter is READY and the OpMode says it's clear to feed (TeleOp: aimed at the
 *              tag), the gate opens.
 *   FEED       once it's open, the intake goes straight from IDLE_INTAKE_RPM to FEED_RPM, never
 *              stopping in between, for FEED_ROTATIONS (AUTO) or until cancel() (startHeld(), TeleOp:
 *              for as long as the button is held).
 *   then the gate closes, the shooter stops and the intake goes back to IDLE_INTAKE_RPM: done.
 *
 * If it can't start feeding within WAIT_TIMEOUT_SECONDS (shooter not READY, or not aimed), it feeds
 * anyway rather than stall.
 *
 * Shooter speed: from the distance table when the Limelight has seen the CELL's tags in the last
 * DISTANCE_MEMORY_SECONDS, otherwise SHOOT_RPM. The table maps the camera's straight-line distance to
 * the tags (inches, as shown in telemetry) to RPM, in matching order, sorted by distance; between rows
 * it's interpolated, past the ends the end value is used. To fill it: set USE_DISTANCE_TABLE false,
 * shoot from a few distances changing SHOOT_RPM in Panels, and note the distance and the RPM that
 * scores each time.
 *
 * LED colors for the shooter (ledColor(), used by AUTO and TELEOP):
 *   ORANGE   shooter spinning up, not at its target speed yet
 *   YELLOW   at speed, waiting to be aimed at the CELL (TeleOp only)
 *   GREEN    at speed and clear: the gate is opening
 *   MAGENTA  feeding: the balls are going through
 *   (shooter off: whatever the OpMode shows, the alliance color)
 *
 * Not a subsystem: it only calls the shooter, gate and intake subsystems. Call update() every loop
 * while it's busy.
 */
@Configurable
public class Shot {
    /** POLLEN shooter speed for every shot, flywheel RPM. */
    public static double SHOOT_RPM = 2600;
    /** Intake rotations that feed all the balls through the shooter. */
    public static double FEED_ROTATIONS = 40;
    /** Intake shaft speed while feeding, RPM. */
    public static double FEED_RPM = 1000;
    /** Intake shaft speed when it isn't collecting or feeding, RPM. The intake never stops. */
    public static double IDLE_INTAKE_RPM = 200;
    /** Feed anyway if not ready to by this long after the shot started. */
    public static double WAIT_TIMEOUT_SECONDS = 1.5;

    public static boolean USE_DISTANCE_TABLE = true;
    /**
     * Camera-to-tags distance, inches, measured on the robot (2026-12-18). Closer than the first row uses
     * the first RPM, farther than the last uses the last.
     */
    public static double[] TABLE_DISTANCE_IN = {156 / 2.54, 64, 72};
    /** Shooter RPM for each distance above. */
    public static double[] TABLE_RPM = {2575, 2600, 2680};
    /** Keep using the last seen distance this long after the tags drop out of view. */
    public static double DISTANCE_MEMORY_SECONDS = 1.0;

    public enum Stage { IDLE, SPIN_UP, OPEN_GATE, FEED }

    private final Robot robot;
    private final ElapsedTime timer = new ElapsedTime();
    private Stage stage = Stage.IDLE;
    private double lastDistanceIn = Double.NaN;
    private final ElapsedTime sinceDistance = new ElapsedTime();
    private double targetRpm = SHOOT_RPM;
    private boolean lastClearToFeed = true;
    private boolean held = false;
    private double feedStartRotations;
    /** Added to every shot's RPM, set from the driver's gamepad in TeleOp. */
    private double rpmOffset = 0;
    private boolean useDistance = true;

    public Shot(Robot robot) {
        this.robot = robot;
    }

    /** Spins the shooter up ahead of a shot, e.g. while driving to it. Call again to follow the distance. */
    public void spinUp() {
        robot.pollenShooter.setRpm(updateTargetRpm());
    }

    /** The speed to shoot at now: from the distance table if the distance is known, else SHOOT_RPM. */
    private double updateTargetRpm() {
        if (useDistance && robot.vision.hasTarget() && !Double.isNaN(robot.vision.getDistanceIn())) {
            lastDistanceIn = robot.vision.getDistanceIn();
            sinceDistance.reset();
        }
        boolean distanceKnown = !Double.isNaN(lastDistanceIn) && sinceDistance.seconds() < DISTANCE_MEMORY_SECONDS;
        targetRpm = (USE_DISTANCE_TABLE && distanceKnown ? tableRpm(lastDistanceIn) : SHOOT_RPM) + rpmOffset;
        return targetRpm;
    }

    /** Always shoot at SHOOT_RPM, never from the distance table (e.g. an AUTO that ignores AprilTags). */
    public void ignoreDistance() {
        useDistance = false;
        lastDistanceIn = Double.NaN;
    }

    /** Raises (or lowers, negative) every shot's RPM by this much from now on. */
    public void adjustRpm(double delta) {
        rpmOffset += delta;
    }

    public void resetRpmOffset() {
        rpmOffset = 0;
    }

    public double getRpmOffset() {
        return rpmOffset;
    }

    /** Linear interpolation in the table; the end values past either end. */
    static double tableRpm(double distanceIn) {
        int n = Math.min(TABLE_DISTANCE_IN.length, TABLE_RPM.length);
        if (n == 0)
            return SHOOT_RPM;
        if (distanceIn <= TABLE_DISTANCE_IN[0])
            return TABLE_RPM[0];
        for (int i = 1; i < n; i++) {
            if (distanceIn <= TABLE_DISTANCE_IN[i]) {
                double d0 = TABLE_DISTANCE_IN[i - 1], d1 = TABLE_DISTANCE_IN[i];
                double t = d1 > d0 ? (distanceIn - d0) / (d1 - d0) : 1;
                return TABLE_RPM[i - 1] + t * (TABLE_RPM[i] - TABLE_RPM[i - 1]);
            }
        }
        return TABLE_RPM[n - 1];
    }

    /** Starts a shot that feeds FEED_ROTATIONS, then finishes. Does nothing if one is already running. */
    public void start() {
        start(false);
    }

    /** Starts a shot that keeps feeding until cancel(). Does nothing if one is already running. */
    public void startHeld() {
        start(true);
    }

    private void start(boolean held) {
        if (isBusy())
            return;
        this.held = held;
        robot.intake.setRpm(IDLE_INTAKE_RPM);
        spinUp();
        stage = Stage.SPIN_UP;
        timer.reset();
    }

    /**
     * Runs the shot; call every loop while isBusy(). clearToFeed: anything besides the shooter speed
     * that must be true before feeding (true if nothing). Returns true in the loop the shot finishes.
     */
    public boolean update(boolean clearToFeed) {
        lastClearToFeed = clearToFeed;
        switch (stage) {
            case SPIN_UP:
                // Keep the target current: it follows the distance and Panels changes while waiting.
                spinUp();
                boolean ready = robot.pollenShooter.isReady() && clearToFeed;
                if (ready || timer.seconds() > WAIT_TIMEOUT_SECONDS) {
                    robot.gate.open();
                    stage = Stage.OPEN_GATE;
                }
                return false;
            case OPEN_GATE:
                if (robot.gate.isDone()) {
                    // Straight from idle to feed speed: a stop here lets balls drop back.
                    robot.intake.setRpm(FEED_RPM);
                    feedStartRotations = robot.intake.getRotations();
                    stage = Stage.FEED;
                }
                return false;
            case FEED:
                // Follow the distance and Panels changes while feeding.
                spinUp();
                robot.intake.setRpm(FEED_RPM);
                if (held || robot.intake.getRotations() - feedStartRotations < FEED_ROTATIONS)
                    return false;
                // Done: finish() takes the intake straight back to idle speed, again without stopping.
                finish();
                return true;
            case IDLE:
            default:
                return false;
        }
    }

    /** Stops a shot part-way: gate closed, shooter off, intake back to idle. */
    public void cancel() {
        if (isBusy())
            finish();
    }

    private void finish() {
        robot.gate.close();
        robot.pollenShooter.stop();
        robot.intake.setRpm(IDLE_INTAKE_RPM);
        stage = Stage.IDLE;
    }

    public boolean isBusy() {
        return stage != Stage.IDLE;
    }

    /** True from the moment the balls start going through. */
    public boolean isFeeding() {
        return stage == Stage.OPEN_GATE || stage == Stage.FEED;
    }

    public Stage getStage() {
        return stage;
    }

    /** The LED color for where the shooter is (see the class comment), or null if the shooter is off. */
    public Color ledColor() {
        if (stage == Stage.FEED)
            return Color.MAGENTA;
        if (stage == Stage.OPEN_GATE)
            return Color.GREEN;
        if (!robot.pollenShooter.isOn())
            return null;
        if (!robot.pollenShooter.isReady())
            return Color.ORANGE;
        return stage == Stage.SPIN_UP && !lastClearToFeed ? Color.YELLOW : Color.GREEN;
    }

    /** For telemetry: the speed it's aiming for and where it came from. */
    public String getRpmStatus() {
        boolean fromTable = USE_DISTANCE_TABLE && !Double.isNaN(lastDistanceIn)
                && sinceDistance.seconds() < DISTANCE_MEMORY_SECONDS;
        String offset = rpmOffset == 0 ? "" : String.format(", %+.0f driver", rpmOffset);
        return fromTable ? String.format("%.0f RPM (table, %.0f in%s)", targetRpm, lastDistanceIn, offset)
                : String.format("%.0f RPM (SHOOT_RPM%s)", targetRpm, offset);
    }
}

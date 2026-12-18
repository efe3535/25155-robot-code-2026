package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.Robot;

/**
 * Path-following test: starts at the field center facing forward (+y, toward the rear wall), drives
 * around a rectangle centered on the start, then returns to the start. Heading never changes, so the
 * robot strafes the sideways legs.
 *
 * Run it on open floor: on a real BIOBUZZ field the center is under the HIVE.
 */
@Autonomous(name = "Rectangle Test", group = "Test")
@Configurable
public class RectangleTestAuto extends OpMode {
    // Rectangle size in inches: WIDTH along x (sideways), HEIGHT along y (forward).
    public static double WIDTH = 48;
    public static double HEIGHT = 48;
    // How long to sit at each corner so you can see how close it got.
    public static double PAUSE_SECONDS = 1.0;
    // Skip to the next corner if one isn't reached in this long.
    public static double PATH_TIMEOUT_SECONDS = 5.0;

    private static final double HEADING = Math.toRadians(90);
    private static final Pose START = new Pose(72, 72, HEADING);
    private static final String[] NAMES = {"front left", "front right", "back right", "back left", "front left", "start"};

    private final Timer stateTimer = new Timer();
    private Robot robot;
    private Follower follower;
    private Pose[] targets;
    private String[] results;
    private int target;
    private boolean pausing;
    private boolean done;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        follower = robot.follower;
        follower.setPose(START);

        double halfW = WIDTH / 2, halfH = HEIGHT / 2;
        targets = new Pose[] {
                new Pose(72 - halfW, 72 + halfH, HEADING), // front left
                new Pose(72 + halfW, 72 + halfH, HEADING), // front right
                new Pose(72 + halfW, 72 - halfH, HEADING), // back right
                new Pose(72 - halfW, 72 - halfH, HEADING), // back left
                new Pose(72 - halfW, 72 + halfH, HEADING), // front left again, closing the rectangle
                START,
        };
        results = new String[targets.length];
    }

    @Override
    public void init_loop() {
        telemetry.addData("Start", "Field center (72, 72), facing forward");
        telemetry.addData("Rectangle", "%.0f in wide x %.0f in deep", WIDTH, HEIGHT);
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void start() {
        goTo(0);
    }

    @Override
    public void loop() {
        robot.update();

        if (!done) {
            if (!pausing && (!follower.isBusy() || stateTimer.seconds() > PATH_TIMEOUT_SECONDS)) {
                pausing = true;
                stateTimer.reset();
            } else if (pausing && stateTimer.seconds() > PAUSE_SECONDS) {
                results[target] = describeError(follower.pose(), targets[target]);
                if (target + 1 < targets.length)
                    goTo(target + 1);
                else
                    done = true;
            }
        }

        Pose pose = follower.pose();
        Pose goal = targets[target];
        telemetry.addData("Target", "%d of %d %s", target + 1, targets.length, done ? "(done)" : "");
        telemetry.addData("Goal", goal);
        telemetry.addData("Pose", pose);
        telemetry.addData("Position error", "%.2f in", pose.distance(goal));
        telemetry.addData("Error now", describeError(pose, goal));
        telemetry.addLine("Error at the end of each pause (+forward = short of the goal ahead, +left = goal is to the left):");
        for (int i = 0; i < targets.length; i++)
            telemetry.addData("  " + (i + 1) + " " + NAMES[i], results[i] == null ? "-" : results[i]);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null)
            robot.stop();
    }

    /**
     * How far the goal still is from the robot, in the robot's own frame: forward/left inches and
     * heading degrees. A positive forward value means the robot stopped short of the goal ahead of it.
     */
    private static String describeError(Pose pose, Pose goal) {
        double dx = goal.x() - pose.x(), dy = goal.y() - pose.y();
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double forward = dx * cos + dy * sin;
        double left = -dx * sin + dy * cos;
        double heading = Math.toDegrees(Angle.normalizeSigned(goal.heading() - pose.heading()));
        return String.format(Locale.US, "fwd %+.2f in, left %+.2f in, heading %+.1f deg", forward, left, heading);
    }

    private void goTo(int index) {
        Pose from = follower.pose().withHeading(HEADING);
        target = index;
        pausing = false;
        stateTimer.reset();
        follower.follow(line(from, targets[index]).constant(HEADING));
    }
}

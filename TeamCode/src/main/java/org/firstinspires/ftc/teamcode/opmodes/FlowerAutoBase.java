package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * The FLOWER auto, following {@link FlowerAutoPaths}:
 *
 *   1. Shoot the preload from the start, without moving.
 *   2. Line up below the rear-wall FLOWER.
 *   3. Open the FLOWER servos (servo1/servo2) and start the intake.
 *   4. Drive up to the FLOWER and give it FLOWER_COLLECT_SECONDS to collect.
 *   5. Back out to SHOOT with the intake idling (closing the servos if CLOSE_SERVOS_AFTER_FLOWER).
 *   6. Shoot.
 *   7. Park in the LOADING ZONE.
 *
 * No AprilTags: every shot is at Shot.SHOOT_RPM, the robot aimed by where it's placed and driven to.
 * Shots, intake speeds and LED colors are the same as the other auto and TeleOp (see Shot).
 */
@Configurable
public abstract class FlowerAutoBase extends OpMode {
    /** Time at the FLOWER with the intake running. TODO: unknown how long it needs, set on the robot. */
    public static double FLOWER_COLLECT_SECONDS = 2.0;
    /** Close the FLOWER servos when leaving it. */
    public static boolean CLOSE_SERVOS_AFTER_FLOWER = true;
    /** Give up on a path that hasn't finished in this long (e.g. blocked by a partner). */
    public static double PATH_TIMEOUT_SECONDS = 5.0;

    private enum State {
        SHOOT_PRELOAD,
        TO_FLOWER, OPEN_SERVOS, INTO_FLOWER, COLLECT_FLOWER,
        FLOWER_TO_SHOOT, SHOOT,
        TO_PARK,
        DONE
    }

    private final Alliance alliance;
    private final Timer matchTimer = new Timer();
    private final Timer stateTimer = new Timer();
    private Robot robot;
    private Follower follower;
    private Shot shot;
    private FlowerAutoPaths paths;
    private Path toFlower, intoFlower, flowerToShoot, toPark;
    private State state;

    protected FlowerAutoBase(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        follower = robot.follower;
        shot = new Shot(robot);
        shot.ignoreDistance();

        paths = new FlowerAutoPaths(alliance);
        toFlower = paths.toFlower();
        intoFlower = paths.intoFlower();
        flowerToShoot = paths.flowerToShoot();
        toPark = paths.toPark();

        robot.gate.close();
        follower.setPose(paths.start);
        PoseStorage.pose = paths.start;
        robot.leds.setChaser(alliance.color());
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Start", paths.start);
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        robot.servos.close();
        // The preload is shot from right here; the robot only moves once it's done. Shot starts the
        // intake at idle speed.
        shot.start();
        setState(State.SHOOT_PRELOAD);
    }

    @Override
    public void loop() {
        robot.update();

        switch (state) {
            case SHOOT_PRELOAD:
                if (shot.update(true))
                    drive(toFlower, State.TO_FLOWER);
                break;
            case TO_FLOWER:
                if (pathDone()) {
                    robot.servos.open();
                    robot.intake.intake();
                    setState(State.OPEN_SERVOS);
                }
                break;
            case OPEN_SERVOS:
                if (robot.servos.isDone())
                    drive(intoFlower, State.INTO_FLOWER);
                break;
            case INTO_FLOWER:
                if (pathDone())
                    setState(State.COLLECT_FLOWER);
                break;
            case COLLECT_FLOWER:
                if (stateTimer.seconds() > FLOWER_COLLECT_SECONDS) {
                    // Keep turning so nothing drops out; spin the shooter up on the way.
                    robot.intake.setRpm(Shot.IDLE_INTAKE_RPM);
                    if (CLOSE_SERVOS_AFTER_FLOWER)
                        robot.servos.close();
                    shot.spinUp();
                    drive(flowerToShoot, State.FLOWER_TO_SHOOT);
                }
                break;
            case FLOWER_TO_SHOOT:
                if (pathDone()) {
                    shot.start();
                    setState(State.SHOOT);
                }
                break;
            case SHOOT:
                if (shot.update(true))
                    drive(toPark, State.TO_PARK);
                break;
            case TO_PARK:
                if (pathDone())
                    setState(State.DONE);
                break;
            case DONE:
                break;
        }

        PoseStorage.pose = follower.pose();

        // Shooter stage while it runs (see Shot), the alliance color otherwise.
        Color shooterColor = shot.ledColor();
        robot.leds.setSolid(shooterColor != null ? shooterColor : alliance.color());

        telemetry.addData("Alliance", alliance);
        telemetry.addData("State", state);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        if (shot.isBusy())
            telemetry.addData("Shot", shot.getStage());
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) {
            PoseStorage.pose = follower.pose();
            robot.stop();
        }
    }

    private void drive(Path path, State next) {
        follower.follow(path);
        setState(next);
    }

    private boolean pathDone() {
        return !follower.isBusy() || stateTimer.seconds() > PATH_TIMEOUT_SECONDS;
    }

    private void setState(State state) {
        this.state = state;
        stateTimer.reset();
    }
}

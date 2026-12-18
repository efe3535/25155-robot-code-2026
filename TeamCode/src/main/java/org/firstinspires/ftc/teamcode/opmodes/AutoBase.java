package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * BIOBUZZ autonomous for both alliances, following {@link AutoPaths}: 4 shots.
 *
 *   1. Shoot the preload from the starting spot, without moving.
 *   2. toGarden, then intoGarden with the intake running to pick up the GARDEN POLLEN.
 *   3. gardenToShoot and shoot them.
 *   4. shootToCollect1, then intoCollect1 into the left-wall FLOWER with the intake running.
 *   5. collect1ToShoot and shoot.
 *   6. intoCollect2 into the rear-wall FLOWER with the intake running.
 *   7. collect2ToShoot and shoot.
 *
 * Each pickup is shot before the next one: G407 allows at most 4 SCORING ELEMENTS at a time.
 *
 * Shooting is {@link Shot}, the same as in TeleOp (its settings are in Panels under Shot). The shooter
 * spins up while driving to each shot, so it's usually ready on arrival. The gate is closed from INIT
 * and stays closed while collecting, so balls can't reach the shooter early.
 *
 * The intake never stops: outside pickups and feeding it turns slowly at Shot.IDLE_INTAKE_RPM.
 */
@Configurable
public abstract class AutoBase extends OpMode {
    // Keep the intake running this long after arriving at a pickup so it can pull the balls in.
    public static double COLLECT_SECONDS = 0.5;
    // Give up on a path that hasn't finished in this long (e.g. blocked by a partner).
    public static double PATH_TIMEOUT_SECONDS = 5.0;

    private enum State {
        SHOOT_PRELOAD,
        TO_GARDEN, INTO_GARDEN, COLLECT_GARDEN,
        GARDEN_TO_SHOOT, SHOOT_GARDEN,
        SHOOT_TO_COLLECT_1, INTO_COLLECT_1, COLLECT_1,
        COLLECT_1_TO_SHOOT, SHOOT_1,
        INTO_COLLECT_2, COLLECT_2,
        COLLECT_2_TO_SHOOT, SHOOT_2,
        DONE
    }

    private final Alliance alliance;
    private final Timer matchTimer = new Timer();
    private final Timer stateTimer = new Timer();
    private Robot robot;
    private Follower follower;
    private AutoPaths paths;
    private Path toGarden, intoGarden, gardenToShoot;
    private Path shootToCollect1, intoCollect1, collect1ToShoot, intoCollect2, collect2ToShoot;
    private State state;
    private Shot shot;

    protected AutoBase(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        follower = robot.follower;

        paths = new AutoPaths(alliance);
        toGarden = paths.toGarden();
        intoGarden = paths.intoGarden();
        gardenToShoot = paths.gardenToShoot();
        shootToCollect1 = paths.shootToCollect1();
        intoCollect1 = paths.intoCollect1();
        collect1ToShoot = paths.collect1ToShoot();
        intoCollect2 = paths.intoCollect2();
        collect2ToShoot = paths.collect2ToShoot();

        shot = new Shot(robot);
        robot.vision.setTagIds(alliance.firstTagId(), alliance.lastTagId());
        robot.gate.close();
        follower.setPose(paths.start);
        PoseStorage.pose = paths.start;
        robot.leds.setChaser(alliance.color());
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Start", paths.start);
        telemetry.addData("Shoot heading", "%.1f deg", Math.toDegrees(paths.shoot.heading()));
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        robot.leds.setSolid(alliance.color());
        robot.cameraMount.hold();
        robot.intake.setRpm(Shot.IDLE_INTAKE_RPM);
        // The preload is shot from right here; the robot only moves once it's done.
        shoot(State.SHOOT_PRELOAD);
    }

    @Override
    public void loop() {
        robot.update();

        switch (state) {
            case SHOOT_PRELOAD:
                if (shotDone())
                    drive(toGarden, State.TO_GARDEN);
                break;
            case TO_GARDEN:
                if (pathDone())
                    collectAlong(intoGarden, State.INTO_GARDEN);
                break;
            case INTO_GARDEN:
                if (pathDone())
                    setState(State.COLLECT_GARDEN);
                break;
            case COLLECT_GARDEN:
                if (stateTimer.seconds() > COLLECT_SECONDS)
                    finishCollecting(gardenToShoot, State.GARDEN_TO_SHOOT);
                break;
            case GARDEN_TO_SHOOT:
                if (pathDone())
                    shoot(State.SHOOT_GARDEN);
                break;
            case SHOOT_GARDEN:
                if (shotDone())
                    drive(shootToCollect1, State.SHOOT_TO_COLLECT_1);
                break;
            case SHOOT_TO_COLLECT_1:
                if (pathDone())
                    collectAlong(intoCollect1, State.INTO_COLLECT_1);
                break;
            case INTO_COLLECT_1:
                if (pathDone())
                    setState(State.COLLECT_1);
                break;
            case COLLECT_1:
                if (stateTimer.seconds() > COLLECT_SECONDS)
                    finishCollecting(collect1ToShoot, State.COLLECT_1_TO_SHOOT);
                break;
            case COLLECT_1_TO_SHOOT:
                if (pathDone())
                    shoot(State.SHOOT_1);
                break;
            case SHOOT_1:
                if (shotDone())
                    collectAlong(intoCollect2, State.INTO_COLLECT_2);
                break;
            case INTO_COLLECT_2:
                if (pathDone())
                    setState(State.COLLECT_2);
                break;
            case COLLECT_2:
                if (stateTimer.seconds() > COLLECT_SECONDS)
                    finishCollecting(collect2ToShoot, State.COLLECT_2_TO_SHOOT);
                break;
            case COLLECT_2_TO_SHOOT:
                if (pathDone())
                    shoot(State.SHOOT_2);
                break;
            case SHOOT_2:
                if (shotDone())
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

    /** Drives this path with the intake pulling in. */
    private void collectAlong(Path path, State next) {
        robot.intake.intake();
        drive(path, next);
    }

    /** Slows the intake back down and heads for the shot, spinning the shooter up on the way. */
    private void finishCollecting(Path next, State nextState) {
        robot.intake.setRpm(Shot.IDLE_INTAKE_RPM);
        shot.spinUp();
        drive(next, nextState);
    }

    /** Arrived at a shot: start it; shotDone() runs it. */
    private void shoot(State next) {
        shot.start();
        setState(next);
    }

    /** Runs the shot; true once it's done. Nothing else to wait for in AUTO: the robot is in place. */
    private boolean shotDone() {
        return shot.update(true);
    }

    private boolean pathDone() {
        return !follower.isBusy() || stateTimer.seconds() > PATH_TIMEOUT_SECONDS;
    }

    private void setState(State state) {
        this.state = state;
        stateTimer.reset();
    }
}

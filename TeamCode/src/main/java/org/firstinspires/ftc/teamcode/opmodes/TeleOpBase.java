package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Button;

/**
 * Shared TeleOp for both alliances. Starts from the pose autonomous ended at, if there is one.
 *
 * gamepad1, DRIVER (everything that moves the robot):
 *   Left stick       drive and strafe (robot-centric)
 *   Right stick x    turn. Always wins over aiming: pushing it takes the turning back.
 *   Right bumper     AprilTag lock on/off: while on, the robot keeps turning its shooter to the CELL,
 *                    even while driving.
 *   Left bumper      align once: turn to the CELL, then stop aiming.
 *   Dpad up / down   shooter RPM +RPM_STEP / -RPM_STEP for every shot from now on, for where the
 *                    robot shoots from (on top of the distance table / SHOOT_RPM). Shown in telemetry.
 *   Dpad left        RPM adjustment back to 0
 *
 * gamepad2, OPERATOR (mechanisms):
 *   A (hold)         SHOOT (POLLEN), only while held: spins up, turns the robot to the CELL, and once
 *                    the shooter is at speed and the robot is aimed, opens the gate and feeds with the
 *                    intake. Let go at any point: the gate closes and the shooter stops. With no tag in
 *                    view it feeds as soon as the shooter is at speed: aim by hand.
 *   B                idle intake on/off: while on, the intake turns slowly in (Shot.IDLE_INTAKE_RPM)
 *                    when no trigger is pressed; off, it stops. Off when TeleOp starts.
 *   X                POLLEN shooter spin-up on/off, to be ready sooner (A works either way). While on, its
 *                    speed follows the distance to the CELL like a shot does.
 *   Y                NECTAR shooter on/off (spins only: no NECTAR feeding yet)
 *   Right trigger    intake in, faster the further it's pressed
 *   Left trigger     intake out
 *                    (no trigger: the intake stops, or turns slowly if idle intake is on, see B; during
 *                    a shot it turns at idle speed until the gate opens, then at feed speed)
 *   Dpad right/left  intake 90 degrees in / out
 *   Dpad up          FLOWER shot mechanism (servo1/servo2) open <-> closed: MirroredServos.OPEN_DEG (60)
 *                    / CLOSED_DEG (0). Closed when TeleOp starts.
 *
 * Aiming uses only this alliance's CELL AprilTags (red 30-37, blue 38-45), at the middle of the 4-tag
 * cluster (see Vision). It turns the robot until the CAMERA points at the CELL, so the camera must look
 * the same way as the shooter (out the back). The Limelight's servo holds CameraMount.ANGLE_DEG (77).
 *
 * LEDs: alliance color chasing during init, then steady alliance color; fading green/white while the
 * intake pulls in. While the POLLEN shooter runs, its stage instead (Shot.ledColor()): orange spinning
 * up, yellow at speed waiting for aim, green gate opening, magenta feeding. Off when the OpMode ends.
 */
@Configurable
public abstract class TeleOpBase extends OpMode {
    // Aiming: turn power = AIM_KP * heading error (rad) - AIM_KD * turn rate (rad/s), up to AIM_MAX_TURN.
    public static double AIM_KP = 1.5;
    public static double AIM_KD = 0.15;
    public static double AIM_MAX_TURN = 0.7;
    /** "Aimed": within this many degrees and nearly still. Used by align once and by SHOOT. */
    public static double ALIGN_TOLERANCE_DEG = 1.5;
    /** Give up a one-shot align after this long. */
    public static double ALIGN_TIMEOUT_SECONDS = 2.0;
    /** Keep aiming at where the tag was for this long after losing sight of it. */
    public static double TARGET_MEMORY_SECONDS = 0.5;
    /** Right stick movement that takes turning back from the aiming. */
    public static double STICK_OVERRIDE = 0.2;
    /** Shooter RPM change per press of gamepad1 dpad up / down. */
    public static double RPM_STEP = 50;
    /** Trigger travel that counts as pressed. */
    public static double TRIGGER_DEADZONE = 0.05;

    private final Alliance alliance;
    private Robot robot;
    private Shot shot;
    private boolean preSpin = false;
    private boolean idleIntake = false;

    private boolean aimLock = false;
    private boolean aligning = false;
    private Double aimHeading = null;
    private final Timer sinceTagSeen = new Timer();
    private final Timer alignTimer = new Timer();

    // gamepad1
    private final Button toggleAimLock = new Button();
    private final Button alignOnce = new Button();
    private final Button rpmUp = new Button();
    private final Button rpmDown = new Button();
    private final Button rpmReset = new Button();
    // gamepad2
    private final Button shoot = new Button();
    private final Button toggleIdleIntake = new Button();
    private final Button togglePollenSpin = new Button();
    private final Button toggleNectar = new Button();
    private final Button intakeQuarterIn = new Button();
    private final Button intakeQuarterOut = new Button();
    private final Button toggleServos = new Button();

    protected TeleOpBase(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        shot = new Shot(robot);
        robot.follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : alliance.apply(AutoPaths.STARTING_POSE));
        robot.vision.setTagIds(alliance.firstTagId(), alliance.lastTagId());
        robot.leds.setChaser(alliance.color());
    }

    @Override
    public void start() {
        // Not in init(): G403 forbids powered movement between AUTO and TELEOP, when INIT may be pressed.
        robot.servos.close();
        robot.gate.close();
        robot.cameraMount.hold();
    }

    @Override
    public void loop() {
        robot.update();

        toggleAimLock.update(gamepad1.right_bumper);
        alignOnce.update(gamepad1.left_bumper);
        rpmUp.update(gamepad1.dpad_up);
        rpmDown.update(gamepad1.dpad_down);
        rpmReset.update(gamepad1.dpad_left);
        shoot.update(gamepad2.a);
        toggleIdleIntake.update(gamepad2.b);
        togglePollenSpin.update(gamepad2.x);
        toggleNectar.update(gamepad2.y);
        intakeQuarterIn.update(gamepad2.dpad_right);
        intakeQuarterOut.update(gamepad2.dpad_left);
        toggleServos.update(gamepad2.dpad_up);

        trackTag();
        controlShot();
        drive();
        controlIntake();
        controlShooters();
        controlServos();
        showLeds();

        telemetry.addData("Alliance", alliance);
        telemetry.addData("AprilTag lock", aimLock ? "ON" : "off");
        telemetry.addData("Idle intake", idleIntake ? "ON" : "off");
        telemetry.addData("Shot", shot.isBusy() ? shot.getStage() + (aimed() ? ", aimed" : "") : "-");
        telemetry.addData("Shot speed", shot.getRpmStatus());
        telemetry.addData("Tag", !robot.vision.isConnected() ? "no limelight in config"
                : robot.vision.hasTarget() ? String.format("%s, %d/4 tags (%s), %+.1f deg, %.0f in", robot.vision.getCellName(),
                        robot.vision.getTagsSeen(), robot.vision.getMethod(), robot.vision.getTxDeg(),
                        robot.vision.getDistanceIn())
                : "not seen");
        if (aimHeading != null)
            telemetry.addData("Aim error", "%+.1f deg%s", Math.toDegrees(aimError()), aligning ? " (aligning)" : "");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null)
            robot.stop();
        PoseStorage.pose = null;
    }

    // ---------------------------------------------------------------- aiming ----

    /**
     * Turns each new camera sighting into a field heading to face. Aiming then runs on odometry, which
     * updates much faster than the camera, and keeps working for a moment if the tag drops out of view.
     */
    private void trackTag() {
        if (robot.vision.isNewResult()) {
            // The image is a little old: use the heading the robot had when it was taken.
            double heading = robot.follower.pose().heading();
            double headingAtImage = heading - turnRate() * robot.vision.getAgeSeconds();
            aimHeading = Angle.normalizeSigned(headingAtImage - Math.toRadians(robot.vision.getTxDeg()));
            sinceTagSeen.reset();
        }
    }

    private boolean targetKnown() {
        return aimHeading != null && sinceTagSeen.seconds() < TARGET_MEMORY_SECONDS;
    }

    /** Pointed at the CELL and nearly still. */
    private boolean aimed() {
        return targetKnown() && Math.abs(Math.toDegrees(aimError())) < ALIGN_TOLERANCE_DEG
                && Math.abs(turnRate()) < 0.3;
    }

    /** Heading error to the tag, in radians: positive = the tag is to the left (turn counterclockwise). */
    private double aimError() {
        return Angle.normalizeSigned(aimHeading - robot.follower.pose().heading());
    }

    private double aimTurn() {
        double turn = AIM_KP * aimError() - AIM_KD * turnRate();
        return Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
    }

    /** Counterclockwise turn rate, rad/s. */
    private double turnRate() {
        return robot.follower.velocity().omega;
    }

    // ---------------------------------------------------------------- gamepad1: driving ----

    private void drive() {
        if (toggleAimLock.pressed())
            aimLock = !aimLock;
        if (alignOnce.pressed()) {
            aligning = targetKnown();
            alignTimer.reset();
        }

        boolean driverTurning = Math.abs(gamepad1.right_stick_x) > STICK_OVERRIDE;

        if (aligning && (aimed() || driverTurning || !targetKnown() || alignTimer.seconds() > ALIGN_TIMEOUT_SECONDS))
            aligning = false;

        // A shot aims by itself, so the operator's A is enough.
        boolean aiming = (aimLock || aligning || shot.isBusy()) && targetKnown() && !driverTurning;
        double turn = aiming ? aimTurn() : -gamepad1.right_stick_x;

        robot.follower.manual(new DrivePowers(-gamepad1.left_stick_y, -gamepad1.left_stick_x, turn));
    }

    // ---------------------------------------------------------------- gamepad2: mechanisms ----

    private void controlShot() {
        if (rpmUp.pressed())
            shot.adjustRpm(RPM_STEP);
        if (rpmDown.pressed())
            shot.adjustRpm(-RPM_STEP);
        if (rpmReset.pressed())
            shot.resetRpmOffset();
        if (shoot.pressed())
            shot.startHeld();
        if (!gamepad2.a)
            shot.cancel();
        // Feed once aimed. With no tag in view the driver aims by hand, so don't wait for it.
        if (shot.isBusy())
            shot.update(!targetKnown() || aimed());
    }

    private void controlIntake() {
        if (toggleIdleIntake.pressed())
            idleIntake = !idleIntake;
        // A shot drives the intake while it feeds.
        if (shot.isBusy())
            return;

        double in = gamepad2.right_trigger, out = gamepad2.left_trigger;
        if (in > TRIGGER_DEADZONE || out > TRIGGER_DEADZONE)
            robot.intake.setRpm((in - out) * Intake.MAX_RPM);
        else if (intakeQuarterIn.pressed())
            robot.intake.rotateDegrees(90);
        else if (intakeQuarterOut.pressed())
            robot.intake.rotateDegrees(-90);
        else if (robot.intake.isRotating())
            return;
        else if (idleIntake)
            robot.intake.setRpm(Shot.IDLE_INTAKE_RPM);
        else
            robot.intake.stop();
    }

    private void controlShooters() {
        if (togglePollenSpin.pressed() && !shot.isBusy()) {
            preSpin = !robot.pollenShooter.isOn();
            if (!preSpin)
                robot.pollenShooter.stop();
        }
        // A shot stops the shooter when it ends, which ends the pre-spin too.
        if (preSpin && !shot.isBusy()) {
            if (robot.pollenShooter.isOn() || togglePollenSpin.pressed())
                shot.spinUp();
            else
                preSpin = false;
        }
        if (toggleNectar.pressed()) {
            if (robot.nectarShooter.isOn())
                robot.nectarShooter.stop();
            else
                robot.nectarShooter.spinUp();
        }
    }

    private void controlServos() {
        if (toggleServos.pressed()) {
            if (robot.servos.isOpen())
                robot.servos.close();
            else
                robot.servos.open();
        }
    }

    private void showLeds() {
        Color shooterColor = shot.ledColor();
        if (shooterColor != null)
            robot.leds.setSolid(shooterColor);
        else if (gamepad2.right_trigger > TRIGGER_DEADZONE)
            robot.leds.setPulse(Color.GREEN, Color.WHITE, 400);
        else
            robot.leds.setSolid(alliance.color());
    }
}

package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.CameraMount;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.MirroredServos;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * The whole robot: creates every subsystem and the Pedro follower, and updates them all at once.
 *
 * Rules for everything in here:
 *   - Call update() first in every loop. It refreshes sensor reads and runs each subsystem.
 *   - Nothing may block: no sleep(), no waiting in a while loop. Give a command, check it later.
 *   - Each piece of hardware is driven only by its own subsystem. OpModes call subsystem methods.
 *
 * Adding a subsystem: give it a constructor taking HardwareMap and an update() method, create it in
 * the constructor below, and call its update() in update().
 */
public class Robot {
    public final Follower follower;
    public final Intake intake;
    public final MirroredServos servos;
    public final Leds leds;
    public final Vision vision;
    public final Shooter pollenShooter;
    public final Shooter nectarShooter;
    public final Gate gate;
    public final CameraMount cameraMount;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs;

    public Robot(HardwareMap hardwareMap) {
        // Read every motor/encoder on a hub in one request per loop instead of one per call. AUTO
        // (not MANUAL) so a mode left over in another OpMode, like the Pedro tuners, can never serve
        // stale values.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        servos = new MirroredServos(hardwareMap);
        leds = new Leds(hardwareMap);
        vision = new Vision(hardwareMap);
        pollenShooter = new Shooter(hardwareMap, "polenshooter", Shooter.POLLEN);
        nectarShooter = new Shooter(hardwareMap, "nectarshooter", Shooter.NECTAR);
        gate = new Gate(hardwareMap);
        cameraMount = new CameraMount(hardwareMap);
    }

    /** Updates the follower and every subsystem. Call first in every loop. */
    public void update() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        follower.update();
        intake.update();
        servos.update();
        leds.update();
        cameraMount.update();
        vision.update(follower.pose().heading(), cameraMount.getAngleDeg());
        pollenShooter.update();
        nectarShooter.update();
        gate.update();
    }

    /** Stops everything that moves, turns the LEDs off and stops the camera. Call from stop(). */
    public void stop() {
        follower.stop();
        intake.stop();
        pollenShooter.stop();
        nectarShooter.stop();
        leds.off();
        vision.stop();
    }

    /** Time the last loop took. Should stay well under ~20 ms; if it climbs, something is slow. */
    public double getLoopMs() {
        return loopMs;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Intake", "%.0f RPM, %.1f rotations%s", intake.getRpm(), intake.getRotations(),
                intake.isRotating() ? " (turning)" : "");
        telemetry.addData("Intake last move", "%+.1f deg off, brakes %.1f deg early",
                intake.getLastErrorDeg(), intake.getStopLeadDeg());
        telemetry.addData("Pollen shooter", pollenShooter.getStatus());
        telemetry.addData("Nectar shooter", nectarShooter.getStatus());
        telemetry.addData("Gate", gate.getStatus());
        telemetry.addData("Limelight servo", cameraMount.getStatus());
        telemetry.addData("Servos", "%+.0f deg%s", servos.getTargetDeg(),
                !servos.isEnabled() ? " (off)" : servos.isDone() ? "" : " (moving)");
        telemetry.addData("LEDs", leds.getShowing());
    }
}

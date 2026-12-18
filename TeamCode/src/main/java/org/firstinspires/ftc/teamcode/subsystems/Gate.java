package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The gate between the intake and the shooters: one goBILDA Dual Mode Torque servo ("gate"), in servo
 * mode (300 degrees over 500-2500 us). Closed holds the balls back; open lets the intake feed them into
 * a shooter.
 *
 * A servo can't report where it is, only go where it's told, so "closed" is a fixed servo position,
 * CLOSED_POSITION, found with the Gate Test OpMode. Open is OPEN_DEG from there.
 *
 * Optional like the LEDs: without "gate" in the configuration every method does nothing and isDone()
 * is always true.
 */
@Configurable
public class Gate {
    private static final double RANGE_DEG = 300;

    /** Servo position (0-1) of the closed gate, checked on the robot with Gate Test (2026-12-17). */
    public static double CLOSED_POSITION = 0.5;
    /** How far it turns to open, degrees (checked on the robot). Negative would open the other way. */
    public static double OPEN_DEG = 35;
    /** Servo speed, for isDone(). goBILDA Dual Mode Torque: about 0.2 s per 60 degrees. */
    public static double SECONDS_PER_60_DEG = 0.2;

    private final ServoImplEx servo;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private double moveSeconds = 0;
    private boolean open = false;
    private double position = Double.NaN;

    public Gate(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(ServoImplEx.class, "gate");
        if (servo != null)
            servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // No command yet: the servo stays where it is until open() / close() / setPosition().
    }

    /** Called by Robot every loop. Nothing to do: isDone() is timer-based. */
    public void update() {
    }

    public boolean isConnected() {
        return servo != null;
    }

    public void close() {
        open = false;
        setPosition(CLOSED_POSITION);
    }

    public void open() {
        open = true;
        setPosition(CLOSED_POSITION + OPEN_DEG / RANGE_DEG);
    }

    public boolean isOpen() {
        return open;
    }

    /** Raw servo position 0-1, for the test OpMode. */
    public void setPosition(double newPosition) {
        newPosition = Math.max(0, Math.min(1, newPosition));
        if (servo == null || newPosition == position)
            return;
        // Unknown start (first command): assume the longest move.
        double deg = Double.isNaN(position) ? RANGE_DEG : Math.abs(newPosition - position) * RANGE_DEG;
        moveSeconds = deg / 60 * SECONDS_PER_60_DEG;
        moveTimer.reset();
        servo.setPwmEnable();
        servo.setPosition(newPosition);
        position = newPosition;
    }

    /** Signal off: the servo goes limp and can be turned by hand. Any command turns it back on. */
    public void disable() {
        if (servo == null)
            return;
        servo.setPwmDisable();
        position = Double.NaN;
    }

    /** True once the last move has had time to finish. */
    public boolean isDone() {
        return servo == null || moveTimer.seconds() >= moveSeconds;
    }

    /** The last commanded position, NaN before the first command or after disable(). */
    public double getPosition() {
        return position;
    }

    public String getStatus() {
        if (servo == null)
            return "not connected (no \"gate\" in config)";
        if (Double.isNaN(position))
            return "off";
        return String.format("%s, position %.3f%s", open ? "OPEN" : "closed", position, isDone() ? "" : " (moving)");
    }
}

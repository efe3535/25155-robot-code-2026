package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * The servo that tilts the Limelight ("limelightServo"). Angles are of the camera tilt: 0 = the
 * mount's reference spot (ZERO_POSITION), positive = tilted up.
 *
 * For now it only holds ANGLE_DEG. Its angle is passed to Vision, so distance and aiming math
 * stay right when the tilt changes.
 *
 * Optional like the LEDs: without "limelightServo" in the configuration it does nothing.
 */
@Configurable
public class CameraMount {
    /** Servo travel over 500-2500 us: 300 degrees (goBILDA Dual Mode Speed servo, servo mode). */
    public static double RANGE_DEG = 300;
    /** Servo position (0-1) at 0 degrees, the middle by default. */
    public static double ZERO_POSITION = 0.5;
    /** On this robot a lower servo position tilts the camera further up, so REVERSED. */
    public static boolean REVERSED = true;
    /**
     * The tilt it holds, degrees turned from the 0 spot (servo position 0.5), set on the robot
     * (2026-12-18): 77, servo position 0.243. NOT the camera's angle from the floor: the camera already
     * looked up at the 0 spot, by an unknown amount. Aiming doesn't need it (Vision.USE_3D off).
     */
    public static double ANGLE_DEG = 77;

    private final ServoImplEx servo;
    private double angleDeg = Double.NaN;

    public CameraMount(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(ServoImplEx.class, "limelightServo");
        if (servo != null)
            servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // No command yet: it stays where it is until hold() / setAngle().
    }

    /** Called by Robot every loop: once holding, follows ANGLE_DEG so Panels changes apply live. */
    public void update() {
        if (!Double.isNaN(angleDeg) && ANGLE_DEG != angleDeg)
            setAngle(ANGLE_DEG);
    }

    /** Goes to ANGLE_DEG and keeps it there. */
    public void hold() {
        setAngle(ANGLE_DEG);
    }

    public void setAngle(double deg) {
        angleDeg = deg;
        if (servo == null)
            return;
        double position = ZERO_POSITION + (REVERSED ? -deg : deg) / RANGE_DEG;
        servo.setPosition(Math.max(0, Math.min(1, position)));
    }

    /** Current tilt, degrees (0 before the first command). */
    public double getAngleDeg() {
        return Double.isNaN(angleDeg) ? 0 : angleDeg;
    }

    public String getStatus() {
        if (servo == null)
            return "not connected (no \"limelightServo\" in config)";
        return Double.isNaN(angleDeg) ? "off" : String.format("%+.0f deg", angleDeg);
    }
}

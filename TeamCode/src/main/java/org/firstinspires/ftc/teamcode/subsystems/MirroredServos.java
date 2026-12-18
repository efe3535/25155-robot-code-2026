package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Two goBILDA 5-turn Super Speed servos ("servo1", "servo2") mounted facing each other, each through a
 * 2:1 reduction (half the speed, twice the torque). They always move as mirror images: when servo1's
 * output turns +30 degrees, servo2's turns -30, so together they drive one mechanism.
 *
 * Angles are of the OUTPUT (after the 2:1), with 0 = the middle of the travel. Positive = servo1's
 * output turning clockwise.
 *
 * Servos don't report where they are, so isDone() is a timer estimate from the servo's speed.
 */
@Configurable
public class MirroredServos {
    // 5-turn servo: 1800 degrees over its full signal range. TODO: goBILDA lists 500-2500 us for the
    //  full range; the SDK default is 600-2400 us, which would give only 1620 degrees. Check the
    //  servo's spec sheet if angles come out wrong.
    private static final double SERVO_RANGE_DEG = 1800;
    private static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;

    /** Servo turns per output turn. */
    public static final double REDUCTION = 2.0;
    /** Full travel of each output: 900 degrees (2.5 turns), so -450 to +450 around the middle. */
    public static final double OUTPUT_RANGE_DEG = SERVO_RANGE_DEG / REDUCTION;

    // Software limits for the output, in case the mechanism can't use the full travel. TODO: set once
    //  the mechanism is built.
    public static double MIN_DEG = -OUTPUT_RANGE_DEG / 2;
    public static double MAX_DEG = OUTPUT_RANGE_DEG / 2;

    // Flip if positive angles turn servo1's output counterclockwise. A single gear pair reverses the
    // direction, so this depends on how the reduction is built.
    public static boolean REVERSE = false;

    // Small corrections, in servo-shaft degrees, if a servo's middle isn't exactly where the mechanism
    // needs it (servo splines only fit every few degrees). Positive moves that servo forward.
    public static double SERVO1_TRIM_DEG = 0;
    public static double SERVO2_TRIM_DEG = 0;

    /** FLOWER shot mechanism: output angle when closed (where TeleOp starts) and when open. */
    public static double CLOSED_DEG = 0;
    public static double OPEN_DEG = 60;

    // Servo speed with no load, for isDone(). TODO: estimate; time a big move and adjust.
    public static double SERVO_SECONDS_PER_60_DEG = 0.07;

    private final ServoImplEx servo1, servo2;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private double targetDeg = 0;
    private double moveSeconds = 0;
    private boolean enabled = false;
    private boolean open = false;

    public MirroredServos(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(ServoImplEx.class, "servo1");
        servo2 = hardwareMap.get(ServoImplEx.class, "servo2");
        PwmControl.PwmRange range = new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US);
        servo1.setPwmRange(range);
        servo2.setPwmRange(range);
        // servo2 faces servo1, so the same command must turn it the opposite way.
        servo1.setDirection(REVERSE ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servo2.setDirection(REVERSE ? Servo.Direction.FORWARD : Servo.Direction.REVERSE);
    }

    /** Called every loop. Nothing to do: servos run their own control and isDone() is a timer. */
    public void update() {
    }

    /** Moves both outputs to this angle (mirrored on servo2), within MIN_DEG..MAX_DEG. */
    public void setAngle(double outputDeg) {
        double clamped = Math.max(MIN_DEG, Math.min(MAX_DEG, outputDeg));
        double servoDegMoved = Math.abs(clamped - targetDeg) * REDUCTION;
        // A servo that was off can be anywhere, so give a disabled-to-enabled move the full travel time.
        if (!enabled)
            servoDegMoved = SERVO_RANGE_DEG;
        moveSeconds = servoDegMoved / 60 * SERVO_SECONDS_PER_60_DEG;
        moveTimer.reset();

        targetDeg = clamped;
        servo1.setPosition(toPosition(targetDeg, SERVO1_TRIM_DEG));
        servo2.setPosition(toPosition(targetDeg, SERVO2_TRIM_DEG));
        enable();
    }

    /** Opens the FLOWER shot mechanism (OPEN_DEG). */
    public void open() {
        setAngle(OPEN_DEG);
        open = true;
    }

    /** Closes it (CLOSED_DEG). */
    public void close() {
        setAngle(CLOSED_DEG);
        open = false;
    }

    public boolean isOpen() {
        return open;
    }

    public void changeAngle(double deltaDeg) {
        setAngle(targetDeg + deltaDeg);
    }

    /** The angle last commanded, in output degrees. */
    public double getTargetDeg() {
        return targetDeg;
    }

    /** True once the estimated move time has passed. */
    public boolean isDone() {
        return moveTimer.seconds() >= moveSeconds;
    }

    /** Cuts the signal so both servos go limp and can be turned by hand. Any move turns them back on. */
    public void disable() {
        servo1.setPwmDisable();
        servo2.setPwmDisable();
        enabled = false;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public double getServo1Position() {
        return servo1.getPosition();
    }

    public double getServo2Position() {
        return servo2.getPosition();
    }

    private void enable() {
        if (!enabled) {
            servo1.setPwmEnable();
            servo2.setPwmEnable();
            enabled = true;
        }
    }

    private static double toPosition(double outputDeg, double trimDeg) {
        double servoDeg = outputDeg * REDUCTION + trimDeg;
        return Math.max(0, Math.min(1, 0.5 + servoDeg / SERVO_RANGE_DEG));
    }
}

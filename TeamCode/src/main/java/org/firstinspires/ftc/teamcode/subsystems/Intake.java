package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The intake: one goBILDA 5203 motor ("intake") through a 4.05:1 reduction.
 *
 * Positive values always mean pulling a ball IN, negative pushing it OUT, for every method. Speeds and
 * angles are of the intake shaft, after the reduction.
 *
 * Three ways to drive it, each cancelling the others:
 *   - setPower(): open-loop power, -1 to 1.
 *   - setRpm(): closed-loop speed of the intake shaft.
 *   - rotate() / rotateDegrees(): turn the shaft an exact amount at a steady speed, then brake.
 *
 * Call update() every loop (Robot does): it decides when a rotate() has to brake.
 */
@Configurable
public class Intake {
    // Spinning the shaft clockwise pulls balls in. The SDK's goBILDA 5202/3/4 motor type turns
    // counterclockwise (seen from the shaft end) for positive power when FORWARD, so REVERSE makes
    // positive power clockwise. TODO: check once (see the TeleOp's intake controls); if "in" pushes
    // balls out, use FORWARD.
    public static DcMotorSimple.Direction IN_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // goBILDA 5203: 28 encoder counts per motor revolution, 6000 RPM free speed, both before the
    // reduction.
    private static final double MOTOR_COUNTS_PER_REV = 28;
    private static final double MOTOR_FREE_RPM = 6000;

    /** Motor turns per intake shaft turn. */
    public static final double GEAR_RATIO = 4.05;

    public static final double COUNTS_PER_REV = MOTOR_COUNTS_PER_REV * GEAR_RATIO;
    /** Free speed of the intake shaft. It can't reach this under load. */
    public static final double MAX_RPM = MOTOR_FREE_RPM / GEAR_RATIO;

    /** Speeds used by intake() and outtake(), in intake shaft RPM. */
    public static double INTAKE_RPM = 900;
    public static double OUTTAKE_RPM = 600;

    /**
     * Steady speed of rotate() moves, in intake shaft RPM. Faster moves stop less precisely: the robot
     * only checks the position once per loop, and the shaft covers ~speed x loop time in between.
     */
    public static double ROTATE_RPM = 200;
    /**
     * How far before the target to brake, in degrees, as a starting guess. After every move it corrects
     * itself by half the error it saw, so it settles in after a few moves; see getStopLeadDeg().
     */
    public static double STOP_LEAD_DEG = 10;

    private enum Mode { IDLE, POWER, SPEED, ROTATING, BRAKING }

    private final DcMotorEx motor;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime brakeTimer = new ElapsedTime();
    private double loopSeconds = 0.02;

    private Mode mode = Mode.IDLE;
    private double speedRpm;
    // Where rotate() moves are measured from. Each move is added to the previous target, not to where
    // the shaft happened to stop, so small errors don't pile up over many moves.
    private int targetCounts;
    private boolean haveTarget = false;
    private int direction;
    private double stopLeadDeg = STOP_LEAD_DEG;
    private double lastErrorDeg = 0;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setDirection(IN_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Called by Robot every loop: brakes a rotate() at the right moment. */
    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 0.001 && dt < 0.1)
            loopSeconds = dt;
        checkRotation();
    }

    private void checkRotation() {
        if (mode == Mode.ROTATING) {
            double remaining = (targetCounts - motor.getCurrentPosition()) * direction;
            // Brake now if waiting for the next loop would carry the shaft past the braking point.
            double nextLoopCounts = Math.abs(motor.getVelocity()) * loopSeconds / 2;
            double leadCounts = stopLeadDeg / 360 * COUNTS_PER_REV;
            if (remaining <= leadCounts + nextLoopCounts) {
                motor.setPower(0);
                mode = Mode.BRAKING;
                brakeTimer.reset();
            }
        } else if (mode == Mode.BRAKING) {
            // Once the shaft has stopped, see how far off it ended and correct the braking point.
            if (Math.abs(motor.getVelocity()) < 5 || brakeTimer.seconds() > 0.5) {
                int errorCounts = (targetCounts - motor.getCurrentPosition()) * direction;
                lastErrorDeg = errorCounts / COUNTS_PER_REV * 360;
                // Positive error = stopped short (braked too early), negative = overshot.
                stopLeadDeg = Math.max(0, Math.min(90, stopLeadDeg - lastErrorDeg / 2));
                mode = Mode.IDLE;
            }
        }
    }

    /** Open-loop power, -1 (out) to 1 (in). */
    public void setPower(double power) {
        haveTarget = false;
        mode = Mode.POWER;
        useRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(clamp(power, -1, 1));
    }

    /** Holds the intake shaft at this speed, positive = in. Limited to MAX_RPM. */
    public void setRpm(double rpm) {
        rpm = clamp(rpm, -MAX_RPM, MAX_RPM);
        // Calling this every loop with the same speed is free: skip the repeated hub write.
        if (mode == Mode.SPEED && rpm == speedRpm)
            return;
        haveTarget = false;
        mode = Mode.SPEED;
        speedRpm = rpm;
        useRunMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(rpm / 60 * COUNTS_PER_REV);
    }

    public void intake() {
        setRpm(INTAKE_RPM);
    }

    public void outtake() {
        setRpm(-OUTTAKE_RPM);
    }

    /** Stops spinning and brakes. Does nothing to a rotate() that has already finished. */
    public void stop() {
        if (mode == Mode.IDLE)
            return;
        if (mode == Mode.ROTATING || mode == Mode.BRAKING)
            haveTarget = false;
        mode = Mode.IDLE;
        useRunMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(0);
    }

    /** Turns the intake shaft this many rotations (positive = in) at a steady rpm, then brakes. */
    public void rotate(double rotations, double rpm) {
        int start = haveTarget ? targetCounts : motor.getCurrentPosition();
        targetCounts = start + (int) Math.round(rotations * COUNTS_PER_REV);
        haveTarget = true;

        int toGo = targetCounts - motor.getCurrentPosition();
        if (toGo == 0) {
            motor.setPower(0);
            mode = Mode.IDLE;
            return;
        }
        direction = toGo > 0 ? 1 : -1;
        mode = Mode.ROTATING;
        useRunMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(direction * clamp(Math.abs(rpm), 0, MAX_RPM) / 60 * COUNTS_PER_REV);
        checkRotation();
    }

    public void rotate(double rotations) {
        rotate(rotations, ROTATE_RPM);
    }

    /** Turns the intake shaft this many degrees (positive = in), then brakes. */
    public void rotateDegrees(double degrees, double rpm) {
        rotate(degrees / 360, rpm);
    }

    public void rotateDegrees(double degrees) {
        rotateDegrees(degrees, ROTATE_RPM);
    }

    /** True from rotate() until the shaft has braked to a stop. */
    public boolean isRotating() {
        return mode == Mode.ROTATING || mode == Mode.BRAKING;
    }

    /** Current intake shaft speed, positive = in. */
    public double getRpm() {
        return motor.getVelocity() / COUNTS_PER_REV * 60;
    }

    /** Intake shaft position since startup, in rotations (positive = in). */
    public double getRotations() {
        return motor.getCurrentPosition() / COUNTS_PER_REV;
    }

    public double getDegrees() {
        return getRotations() * 360;
    }

    /** How far the last rotate() ended from its target: + stopped short, - overshot. */
    public double getLastErrorDeg() {
        return lastErrorDeg;
    }

    /** The braking point it has learned so far, in degrees before the target. */
    public double getStopLeadDeg() {
        return stopLeadDeg;
    }

    private void useRunMode(DcMotor.RunMode runMode) {
        if (motor.getMode() != runMode)
            motor.setMode(runMode);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}

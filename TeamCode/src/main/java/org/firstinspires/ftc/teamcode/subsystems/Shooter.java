package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * One flywheel shooter on a goBILDA 5203 motor (1:1, 6000 RPM) driving the flywheel shaft through a belt.
 * The robot has two: "polenshooter" for POLLEN and "nectarshooter" for NECTAR, each with its own
 * settings (POLLEN / NECTAR below). Every RPM here is the flywheel shaft's, after the pulleys.
 *
 * Optional like the LEDs: a shooter missing from the configuration does nothing and isConnected() is
 * false, so one shooter can be tested before the other is wired.
 *
 * Speed control, run in update() every loop:
 *   power = (kS + kV * target RPM) * 12 V / battery voltage  +  kP * (target - measured RPM)
 * The first part is the power that holds that speed, so the wheel gets there fast and stays there as
 * the battery drains; kP only corrects what's left, like the dip when a ball goes through.
 *
 * Tuning (in Panels, Shooter > POLLEN / NECTAR), with kP = 0 first:
 *   1. Set a target, raise kV until the measured RPM settles on it. kS = the smallest power that just
 *      keeps the wheel turning; usually small.
 *   2. Raise kP until it recovers quickly after a shot without oscillating.
 */
@Configurable
public class Shooter {
    // goBILDA 5203 (1:1): 28 encoder counts per motor revolution, 6000 RPM free speed.
    private static final double MOTOR_COUNTS_PER_REV = 28;
    private static final double MOTOR_FREE_RPM = 6000;

    /** No shooter is ever asked to go faster than this, flywheel RPM. */
    public static double MAX_RPM = 3500;
    /** "Ready" = within this many RPM of the target... */
    public static double READY_TOLERANCE_RPM = 75;
    /** ...continuously for this long. */
    public static double READY_SECONDS = 0.1;
    /** The battery voltage is read this often; each read is a separate, slow hub request. */
    public static double VOLTAGE_READ_SECONDS = 0.25;

    public static class Params {
        /** Motor turns per flywheel turn: shaft pulley teeth / motor pulley teeth. Read at init. */
        public double gearRatio;
        /** Flip if the wheel spins backwards (positive must shoot). Read at init. */
        public boolean reversed;
        /** Speed used by spinUp(), RPM. */
        public double shootRpm;
        public double kS;
        /** Power per flywheel RPM at 12 V. Roughly 1 / (6000 / gearRatio), the free speed. */
        public double kV;
        /** Extra power per RPM of error. */
        public double kP;

        public Params(double gearRatio, boolean reversed, double shootRpm, double kS, double kV, double kP) {
            this.gearRatio = gearRatio;
            this.reversed = reversed;
            this.shootRpm = shootRpm;
            this.kS = kS;
            this.kV = kV;
            this.kP = kP;
        }
    }

    // POLLEN: 16-tooth pulley on the motor, 27 on the flywheel shaft -> 1.6875:1, ~3555 RPM free.
    // kV 0.000367 and kP 0.0004 tuned on the robot (2026-12-18). shootRpm is only used by Shooter Test.
    public static Params POLLEN = new Params(27.0 / 16, true, 3000, 0.0, 0.000367, 0.0004);
    // TODO NECTAR: pulleys unknown, so it starts as a copy of POLLEN (same pulleys and gains). Set
    // gearRatio once the pulleys are known; with different pulleys kV changes by the same factor.
    public static Params NECTAR = new Params(27.0 / 16, false, 2000, 0.0, 0.00045, 0.0005);

    private final String name;
    private final Params params;
    private final DcMotorEx motor;
    private final double countsPerRev;
    private final VoltageSensor battery;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime inToleranceTimer = new ElapsedTime();

    private double targetRpm = 0;
    private double measuredRpm = 0;
    private double power = 0;
    private double voltage = 12;

    /** configName: "polenshooter" or "nectarshooter"; params: POLLEN or NECTAR. */
    public Shooter(HardwareMap hardwareMap, String configName, Params params) {
        this.name = configName;
        this.params = params;
        countsPerRev = MOTOR_COUNTS_PER_REV * params.gearRatio;
        battery = hardwareMap.voltageSensor.iterator().next();
        readVoltage();

        motor = hardwareMap.tryGet(DcMotorEx.class, configName);
        if (motor == null)
            return;
        motor.setDirection(params.reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // Coast so the flywheel spins down on its own instead of the motor braking it hard.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Our own control below sets the power; the hub's speed loop stays out of it.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public boolean isConnected() {
        return motor != null;
    }

    /** Called by Robot every loop: measures the speed and sets the power. */
    public void update() {
        if (motor == null)
            return;
        measuredRpm = motor.getVelocity() / countsPerRev * 60;

        if (voltageTimer.seconds() > VOLTAGE_READ_SECONDS)
            readVoltage();

        if (Math.abs(targetRpm - measuredRpm) > READY_TOLERANCE_RPM || targetRpm == 0)
            inToleranceTimer.reset();

        if (targetRpm == 0) {
            setPower(0);
            return;
        }
        double feedforward = (params.kS + params.kV * targetRpm) * 12 / voltage;
        double feedback = params.kP * (targetRpm - measuredRpm);
        // Never drive backwards to slow down: let the flywheel coast down instead.
        setPower(Math.max(0, Math.min(1, feedforward + feedback)));
    }

    /** Spins up to this speed and holds it. Limited to MAX_RPM; 0 stops. */
    public void setRpm(double rpm) {
        targetRpm = Math.max(0, Math.min(MAX_RPM, rpm));
    }

    /** Spins up to this shooter's shootRpm. */
    public void spinUp() {
        setRpm(params.shootRpm);
    }

    /** Cuts power; the flywheel coasts to a stop. */
    public void stop() {
        setRpm(0);
        setPower(0);
    }

    public boolean isOn() {
        return motor != null && targetRpm > 0;
    }

    /** At the target speed, steadily: safe to feed a ball. */
    public boolean isReady() {
        return isOn() && inToleranceTimer.seconds() >= READY_SECONDS;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getRpm() {
        return measuredRpm;
    }

    public double getPower() {
        return power;
    }

    /** For telemetry, e.g. "polenshooter 2980 / 3000 RPM, 0.56 power, READY". */
    public String getStatus() {
        if (motor == null)
            return String.format("not connected (no \"%s\" in config)", name);
        if (targetRpm == 0)
            return String.format("%s off (%.0f RPM)", name, measuredRpm);
        return String.format("%s %.0f / %.0f RPM, %.2f power%s", name, measuredRpm, targetRpm, power,
                isReady() ? ", READY" : "");
    }

    private void readVoltage() {
        double v = battery.getVoltage();
        if (v > 6)
            voltage = v;
        voltageTimer.reset();
    }

    private void setPower(double newPower) {
        // Skip unchanged writes: each one is a hub request.
        if (motor != null && newPower != power) {
            motor.setPower(newPower);
            power = newPower;
        }
    }
}

package org.firstinspires.ftc.teamcode.opmodes.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.OTOSTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.OctoQuadTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.Tests;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.ThreeWheelIMUTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.ThreeWheelTuner;
import org.firstinspires.ftc.teamcode.opmodes.pedro.procedures.TwoWheelTuner;

/**
 * Registers the AutoTune procedures. Run them in this order and paste each result into
 * {@link Constants}: Mecanum Tuner, your localizer's tuner, Foresight Tuner, then Tests.
 */
public class Tuning {
    @Tuner(name = "1. Mecanum Tuner")
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner(name = "2. Pinpoint Tuner")
    public static Procedure pinpoint() {
        return new PinpointTuner();
    }

    @Tuner(name = "2. OTOS Tuner")
    public static Procedure otos() {
        return new OTOSTuner();
    }

    @Tuner(name = "2. OctoQuad Tuner")
    public static Procedure octoQuad() {
        return new OctoQuadTuner();
    }

    @Tuner(name = "2. Two Wheel Tuner")
    public static Procedure twoWheel() {
        return new TwoWheelTuner();
    }

    @Tuner(name = "2. Three Wheel Tuner")
    public static Procedure threeWheel() {
        return new ThreeWheelTuner();
    }

    @Tuner(name = "2. Three Wheel IMU Tuner")
    public static Procedure threeWheelIMU() {
        return new ThreeWheelIMUTuner();
    }

    @Tuner(name = "3. Foresight Tuner")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

    @Tuner(name = "4. Tests")
    public static Procedure tests() {
        return new Tests(Constants::drivetrain, Constants::localizer, Constants::algorithm);
    }
}

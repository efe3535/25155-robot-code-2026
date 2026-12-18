package org.firstinspires.ftc.teamcode.opmodes.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Robot configuration for Pedro Pathing.
 *
 * Fill these in, in order, by running the procedures in {@link Tuning} and pasting the code each one
 * generates over the matching config below:
 *   1. Mecanum Tuner   -> drivetrainConfig
 *   2. Pinpoint Tuner  -> localizerConfig
 *   3. Foresight Tuner -> foresightConfig
 *
 * Until a config is filled in, anything that uses it throws "Config variable has not been set"
 * instead of driving with made-up values.
 */
public class Constants {
    // TODO: replace with the Mecanum Tuner output.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    // Pod offsets are measured from the CAD drawing (cizim), relative to the wheelbase center:
    //  - xPodOffset: how far LEFT of center the forward (X) pod is. It is 96 mm to the right.
    //  - yPodOffset: how far FORWARD of center the strafe (Y) pod is. It is 6.75 mm forward.
    // The Pinpoint Tuner's offsets (+2.30 in, +2.88 in) disagreed with the drawing and were dropped.
    // Encoder directions are the tuner's: X must count up driving forward, Y must count up strafing left.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-96.0);
        c.yPodOffset.set(6.75);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
    });

    // Foresight Tuner output, re-run after the pod offsets were corrected from the CAD drawing.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2775021285819423);
                Controller secondaryTranslationalForward = Controller.proportional(0.10252962151758808);
                Controller primaryTranslationalLateral = Controller.proportional(0.4043866795185172);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14941007267100928);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010729099319486901));
                c.brake.set(Controller.proportionalFeedforward(0.009119734421563866));

                c.headingFeedback.set(Controller.proportional(4.5981402954482995));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06821214176505459, 0.009506417233905693));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08584077464707025, 0.006163658730303563));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002122758724901043, 0.0036117812579553213));

                c.maxAchievableForwardVelocity.set(87.0582906666517);
                c.maxAchievableStrafeVelocity.set(74.63587016959542);
                c.naturalForwardDeceleration.set(25.94436389384493);
                c.naturalStrafeDeceleration.set(38.227792859669584);
            }
    );
    /*
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2775021285819423);
                Controller secondaryTranslationalForward = Controller.proportional(0.10252962151758808);
                Controller primaryTranslationalLateral = Controller.proportional(0.4043866795185172);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14941007267100928);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010729099319486901));
                c.brake.set(Controller.proportionalFeedforward(0.009119734421563866));

                c.headingFeedback.set(Controller.proportional(4.5981402954482995));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06821214176505459, 0.009506417233905693));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08584077464707025, 0.006163658730303563));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002122758724901043, 0.0036117812579553213));

                c.maxAchievableForwardVelocity.set(87.0582906666517);
                c.maxAchievableStrafeVelocity.set(74.63587016959542);
                c.naturalForwardDeceleration.set(25.94436389384493);
                c.naturalStrafeDeceleration.set(38.227792859669584);
            }
    );
     */


    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Algorithm algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), algorithm());
    }
}

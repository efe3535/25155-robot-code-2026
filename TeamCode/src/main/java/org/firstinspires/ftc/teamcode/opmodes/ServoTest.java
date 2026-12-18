package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MirroredServos;
import org.firstinspires.ftc.teamcode.util.Button;

/**
 * Tests servo1 and servo2 together: they always turn as mirror images (+30 on servo1 = -30 on
 * servo2). Angles are of the 2:1 outputs, 0 = middle of travel.
 *
 * gamepad1:
 *   A        go to 0 (middle). Do this before fitting horns/gears so both start centered.
 *   B / X    go to +30 / -30
 *   D-pad    up/down +10 / -10, right/left +1 / -1
 *   Left stick y   move smoothly, up to 90 deg/s
 *   Y        servos limp (signal off), so they can be turned by hand. Any move turns them back on.
 *
 * Creates only the servo subsystem, not the whole Robot, so it can run on a bench with just the two
 * servos plugged in.
 */
@TeleOp(name = "Servo Test", group = "Test")
public class ServoTest extends OpMode {
    private static final double STICK_DEG_PER_SECOND = 90;

    private MirroredServos servos;
    private final ElapsedTime loopTimer = new ElapsedTime();

    private final Button center = new Button();
    private final Button plus30 = new Button();
    private final Button minus30 = new Button();
    private final Button up10 = new Button();
    private final Button down10 = new Button();
    private final Button up1 = new Button();
    private final Button down1 = new Button();
    private final Button limp = new Button();

    @Override
    public void init() {
        servos = new MirroredServos(hardwareMap);
        telemetry.addLine("Servos stay off until the first command. Press A to center them.");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        servos.update();

        center.update(gamepad1.a);
        plus30.update(gamepad1.b);
        minus30.update(gamepad1.x);
        up10.update(gamepad1.dpad_up);
        down10.update(gamepad1.dpad_down);
        up1.update(gamepad1.dpad_right);
        down1.update(gamepad1.dpad_left);
        limp.update(gamepad1.y);

        double stick = -gamepad1.left_stick_y;

        if (center.pressed())
            servos.setAngle(0);
        else if (plus30.pressed())
            servos.setAngle(30);
        else if (minus30.pressed())
            servos.setAngle(-30);
        else if (up10.pressed())
            servos.changeAngle(10);
        else if (down10.pressed())
            servos.changeAngle(-10);
        else if (up1.pressed())
            servos.changeAngle(1);
        else if (down1.pressed())
            servos.changeAngle(-1);
        else if (limp.pressed())
            servos.disable();
        else if (Math.abs(stick) > 0.05)
            servos.changeAngle(stick * STICK_DEG_PER_SECOND * dt);

        telemetry.addData("Target", "%+.1f deg (servo1), %+.1f deg (servo2)",
                servos.getTargetDeg(), -servos.getTargetDeg());
        telemetry.addData("Range", "%.0f to %+.0f deg", MirroredServos.MIN_DEG, MirroredServos.MAX_DEG);
        telemetry.addData("Servo positions", "servo1 %.4f, servo2 %.4f",
                servos.getServo1Position(), servos.getServo2Position());
        telemetry.addData("State", !servos.isEnabled() ? "limp (signal off)" : servos.isDone() ? "there" : "moving");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (servos != null)
            servos.disable();
    }
}

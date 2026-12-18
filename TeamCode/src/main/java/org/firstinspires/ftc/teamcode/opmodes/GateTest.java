package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.util.Button;

/**
 * Finds the gate's closed position and checks the 35 degree opening.
 *
 * gamepad1:
 *   X        go to the servo's middle (0.500). Do this before fitting the gate arm, then fit the arm in
 *            its closed spot: closed = 0.500, nothing else to find.
 *   D-pad    up/down +-3 degrees, right/left +-0.6 degrees: move until the gate is exactly closed
 *   B        use where it is now as CLOSED (also copies it into Gate.CLOSED_POSITION until restart)
 *   A        open <-> closed, using Gate.CLOSED_POSITION and Gate.OPEN_DEG
 *   Y        limp (signal off), to turn it by hand. Any move turns it back on.
 *
 * The servo doesn't move until the first button press. Write the CLOSED position shown on screen into
 * Gate.CLOSED_POSITION in the code (or tell whoever writes the code).
 */
@TeleOp(name = "Gate Test", group = "Test")
public class GateTest extends OpMode {
    private static final double POSITION_PER_DEG = 1.0 / 300;

    private Gate gate;
    private double position = 0.5;

    private final Button middle = new Button();
    private final Button up = new Button();
    private final Button down = new Button();
    private final Button upFine = new Button();
    private final Button downFine = new Button();
    private final Button setClosed = new Button();
    private final Button toggle = new Button();
    private final Button limp = new Button();

    @Override
    public void init() {
        gate = new Gate(hardwareMap);
        telemetry.addLine(gate.isConnected()
                ? "The gate stays still until the first button press."
                : gate.getStatus());
        telemetry.update();
    }

    @Override
    public void loop() {
        gate.update();

        middle.update(gamepad1.x);
        up.update(gamepad1.dpad_up);
        down.update(gamepad1.dpad_down);
        upFine.update(gamepad1.dpad_right);
        downFine.update(gamepad1.dpad_left);
        setClosed.update(gamepad1.b);
        toggle.update(gamepad1.a);
        limp.update(gamepad1.y);

        if (middle.pressed()) move(0.5);
        if (up.pressed()) move(position + 3 * POSITION_PER_DEG);
        if (down.pressed()) move(position - 3 * POSITION_PER_DEG);
        if (upFine.pressed()) move(position + 0.6 * POSITION_PER_DEG);
        if (downFine.pressed()) move(position - 0.6 * POSITION_PER_DEG);
        if (setClosed.pressed())
            Gate.CLOSED_POSITION = position;
        if (toggle.pressed()) {
            if (gate.isOpen())
                gate.close();
            else
                gate.open();
            position = gate.getPosition();
        }
        if (limp.pressed())
            gate.disable();

        telemetry.addData("Gate", gate.getStatus());
        telemetry.addData("Position now", "%.3f", position);
        telemetry.addData("CLOSED_POSITION", "%.3f  <- write this into the code", Gate.CLOSED_POSITION);
        telemetry.addData("Open", "%.3f (%+.0f deg)", Math.max(0, Math.min(1,
                Gate.CLOSED_POSITION + Gate.OPEN_DEG * POSITION_PER_DEG)), Gate.OPEN_DEG);
        telemetry.update();
    }

    private void move(double newPosition) {
        position = Math.max(0, Math.min(1, newPosition));
        gate.setPosition(position);
    }
}

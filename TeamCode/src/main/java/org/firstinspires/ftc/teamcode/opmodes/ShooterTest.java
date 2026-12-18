package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Button;

/**
 * Tests and tunes one shooter on its own: "Shooter Test (POLLEN)" for "polenshooter", "Shooter Test
 * (NECTAR)" for "nectarshooter" (PollenShooterTest / NectarShooterTest).
 *
 * gamepad1:
 *   A        on/off
 *   D-pad    up/down +100 / -100 RPM, right/left +25 / -25 RPM (flywheel RPM)
 *   B        back to the shooter's shootRpm
 *
 * Target, measured RPM and power are also sent to Panels (http://192.168.43.1:8001): plot them in the
 * Graph tab while changing kS / kV / kP under Configurables > Shooter > POLLEN or NECTAR. "Spin-up" is how long
 * the last start took to reach READY.
 *
 * Creates only this shooter, not the whole Robot, so it runs with nothing else plugged in.
 */
public abstract class ShooterTest extends OpMode {
    private final String configName;
    private final Shooter.Params params;
    private Shooter shooter;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private double targetRpm;
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double lastSpinUpSeconds = Double.NaN;
    private boolean timingSpinUp = false;

    private final Button onOff = new Button();
    private final Button up100 = new Button();
    private final Button down100 = new Button();
    private final Button up25 = new Button();
    private final Button down25 = new Button();
    private final Button reset = new Button();

    protected ShooterTest(String configName, Shooter.Params params) {
        this.configName = configName;
        this.params = params;
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        shooter = new Shooter(hardwareMap, configName, params);
        targetRpm = params.shootRpm;
        telemetry.addLine(shooter.isConnected() ? "Press A to spin up." : shooter.getStatus());
        telemetry.update();
    }

    @Override
    public void loop() {
        shooter.update();

        onOff.update(gamepad1.a);
        up100.update(gamepad1.dpad_up);
        down100.update(gamepad1.dpad_down);
        up25.update(gamepad1.dpad_right);
        down25.update(gamepad1.dpad_left);
        reset.update(gamepad1.b);

        if (up100.pressed()) targetRpm += 100;
        if (down100.pressed()) targetRpm -= 100;
        if (up25.pressed()) targetRpm += 25;
        if (down25.pressed()) targetRpm -= 25;
        if (reset.pressed()) targetRpm = params.shootRpm;
        targetRpm = Math.max(0, Math.min(Shooter.MAX_RPM, targetRpm));

        if (onOff.pressed()) {
            if (shooter.isOn()) {
                shooter.stop();
                timingSpinUp = false;
            } else {
                spinUpTimer.reset();
                timingSpinUp = true;
            }
        }
        if (shooter.isOn() || timingSpinUp)
            shooter.setRpm(targetRpm);

        if (timingSpinUp && shooter.isReady()) {
            lastSpinUpSeconds = spinUpTimer.seconds();
            timingSpinUp = false;
        }

        panels.addData("target RPM", shooter.getTargetRpm());
        panels.addData("measured RPM", shooter.getRpm());
        panels.addData("power x1000", shooter.getPower() * 1000);
        panels.addData("Shooter", shooter.getStatus());
        panels.addData("Target (when on)", String.format("%.0f RPM", targetRpm));
        panels.addData("Spin-up", Double.isNaN(lastSpinUpSeconds) ? "-" : String.format("%.2f s", lastSpinUpSeconds));
        panels.addData("Gains", String.format("kS %.3f  kV %.6f  kP %.5f",
                params.kS, params.kV, params.kP));
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        shooter.stop();
    }
}

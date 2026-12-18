package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name = "Shooter Test (POLLEN)", group = "Test")
public class PollenShooterTest extends ShooterTest {
    public PollenShooterTest() {
        super("polenshooter", Shooter.POLLEN);
    }
}

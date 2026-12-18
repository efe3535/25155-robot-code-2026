package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name = "Shooter Test (NECTAR)", group = "Test")
public class NectarShooterTest extends ShooterTest {
    public NectarShooterTest() {
        super("nectarshooter", Shooter.NECTAR);
    }
}

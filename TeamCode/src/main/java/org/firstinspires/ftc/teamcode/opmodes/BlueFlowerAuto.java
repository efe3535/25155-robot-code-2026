package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Flower Auto", group = "Blue", preselectTeleOp = "Blue TeleOp")
public class BlueFlowerAuto extends FlowerAutoBase {
    public BlueFlowerAuto() {
        super(Alliance.BLUE);
    }
}

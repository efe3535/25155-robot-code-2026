package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Flower Auto", group = "Red", preselectTeleOp = "Red TeleOp")
public class RedFlowerAuto extends FlowerAutoBase {
    public RedFlowerAuto() {
        super(Alliance.RED);
    }
}

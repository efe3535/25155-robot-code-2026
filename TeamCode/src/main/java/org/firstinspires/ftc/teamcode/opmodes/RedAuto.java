package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Auto", group = "Red", preselectTeleOp = "Red TeleOp")
public class RedAuto extends AutoBase {
    public RedAuto() {
        super(Alliance.RED);
    }
}

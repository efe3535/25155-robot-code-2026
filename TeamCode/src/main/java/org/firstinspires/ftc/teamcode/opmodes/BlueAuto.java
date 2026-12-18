package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Auto", group = "Blue", preselectTeleOp = "Blue TeleOp")
public class BlueAuto extends AutoBase {
    public BlueAuto() {
        super(Alliance.BLUE);
    }
}

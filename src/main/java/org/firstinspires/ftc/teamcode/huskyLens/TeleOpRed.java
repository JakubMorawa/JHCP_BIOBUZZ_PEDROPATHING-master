package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp Red", group = "BioBuzz")
public class TeleOpRed extends TeleOpBiobuzzBase {
    @Override
    protected HuskyLensTargeting.Alliance getAlliance() {
        return HuskyLensTargeting.Alliance.RED;
    }
}

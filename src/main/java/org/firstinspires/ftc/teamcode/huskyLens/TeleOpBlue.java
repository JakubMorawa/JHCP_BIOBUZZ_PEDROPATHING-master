package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp Blue", group = "BioBuzz")
public class TeleOpBlue extends TeleOpBiobuzzBase {
    @Override
    protected HuskyLensTargeting.Alliance getAlliance() {
        return HuskyLensTargeting.Alliance.BLUE;
    }
}

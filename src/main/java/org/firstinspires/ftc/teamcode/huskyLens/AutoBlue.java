package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto Blue", group = "BioBuzz")
public class AutoBlue extends AutoBiobuzzBase {
    @Override
    protected HuskyLensTargeting.Alliance getAlliance() {
        return HuskyLensTargeting.Alliance.BLUE;
    }
}

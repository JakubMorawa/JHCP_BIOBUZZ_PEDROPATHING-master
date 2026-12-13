package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto Red", group = "BioBuzz")
public class AutoRed extends AutoBiobuzzBase {
    @Override
    protected HuskyLensTargeting.Alliance getAlliance() {
        return HuskyLensTargeting.Alliance.RED;
    }
}

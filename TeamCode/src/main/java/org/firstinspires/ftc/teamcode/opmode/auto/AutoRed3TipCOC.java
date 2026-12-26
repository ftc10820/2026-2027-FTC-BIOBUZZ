package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Auto Red 3 Tip (COC): the route in ThreeTipCOCAutoOpMode, in Red coordinates. */
@Autonomous(name = "Auto Red 3 Tip (COC)", group = "Auto")
public class AutoRed3TipCOC extends ThreeTipCOCAutoOpMode {
    @Override
    protected Alliance autoAlliance() {
        return Alliance.RED;
    }
}

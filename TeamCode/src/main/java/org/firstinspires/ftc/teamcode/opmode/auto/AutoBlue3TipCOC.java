package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Blue 3 Tip (COC): Auto Red 3 Tip (COC) turned 180 degrees about the field center. Every point and heading
 * comes from the Red route in ThreeTipCOCAutoOpMode, so a change to Red changes Blue too.
 */
@Autonomous(name = "Auto Blue 3 Tip (COC)", group = "Auto")
public class AutoBlue3TipCOC extends ThreeTipCOCAutoOpMode {
    @Override
    protected Alliance autoAlliance() {
        return Alliance.BLUE;
    }
}

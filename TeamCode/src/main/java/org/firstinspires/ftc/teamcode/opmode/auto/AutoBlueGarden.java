package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmode.MatchOpMode;
import org.firstinspires.ftc.teamcode.opmode.TrackingConfig;

@Autonomous(name = "Auto Blue Garden", group = "Auto", preselectTeleOp = "TeleOp Blue Garden")
public class AutoBlueGarden extends MatchOpMode {
    @Override
    public void runOpMode() {
        runPoseAuto(TrackingConfig.Alliance.BLUE, TrackingConfig.StartingSide.GARDEN);
    }
}

package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmode.MatchOpMode;
import org.firstinspires.ftc.teamcode.opmode.TrackingConfig;

@Autonomous(name = "Auto Red Garden", group = "Auto", preselectTeleOp = "TeleOp Red Garden")
public class AutoRedGarden extends MatchOpMode {
    @Override
    public void runOpMode() {
        runPoseAuto(TrackingConfig.Alliance.RED, TrackingConfig.StartingSide.GARDEN);
    }
}

package org.firstinspires.ftc.teamcode.opmode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmode.MatchOpMode;
import org.firstinspires.ftc.teamcode.opmode.TrackingConfig;

@Autonomous(name = "Auto Red Loading", group = "Auto", preselectTeleOp = "TeleOp Red Loading")
public class AutoRedLoading extends MatchOpMode {
    @Override
    public void runOpMode() {
        runPoseAuto(TrackingConfig.Alliance.RED, TrackingConfig.StartingSide.LOADING);
    }
}

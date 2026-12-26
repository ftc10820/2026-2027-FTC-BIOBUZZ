package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "Auto Blue 3 Tip (CCC)", group = "Auto")
public class AutoBlue3TipCCC extends ThreeTipAutoOpMode {
    @Override
    protected Alliance autoAlliance() {
        return Alliance.BLUE;
    }

    /** Blue is a drive-only rehearsal. */
    @Override
    public void runOpMode() {
        clearAutoEndPose();
        Pose2d start = startPose();
        drive = new MecanumDrive(hardwareMap, start);
        Action path = buildPath(start);
        telemetry.addData("Start pose", "(%.0f, %.0f), %.0f degrees",
                start.position.x, start.position.y, Math.toDegrees(start.heading.toDouble()));
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }
        drive.updatePoseEstimate();
        drive.localizer.setPose(start);
        followPath(path, action -> Actions.runBlocking(packet -> opModeIsActive() && action.run(packet)));
    }
}

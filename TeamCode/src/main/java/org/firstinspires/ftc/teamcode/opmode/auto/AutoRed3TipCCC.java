package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinMax;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Autonomous(name = "Auto Red 3 Tip (CCC)", group = "Auto")
public class AutoRed3TipCCC extends ThreeTipAutoOpMode {
    // Use the Red two-tip parking limits for straight travel (in/s and in/s²).
    private static final double MAX_WHEEL_SPEED = 80.0;
    private static final double MAX_BRAKING = 60.0;
    private static final double LAUNCH_ACCEL = 80.0;
    private static final double CRUISE_WHEEL_ACCEL = 32.0;
    private static final double VOLTAGE_RESERVE = 0.75;
    // Preload shot, in seconds from the start of auto. The flywheel and the turret tracking start on the first
    // loop (runActions): the flywheel's speed comes from the Limelight's distance to the hive tags, checked
    // against odometry, and the turret aims by odometry, corrected by the Limelight.
    private static final double GATE_OPEN_SECONDS = 1.5;
    private static final double INTAKE_ON_SECONDS = 1.7;
    // The first wait ends here and the robot starts its first move.
    private static final double PRELOAD_DONE_SECONDS = 2.5;

    @Override
    protected Alliance autoAlliance() {
        return Alliance.RED;
    }

    @Override
    protected TrajectoryActionBuilder addPreload(TrajectoryActionBuilder path) {
        return path
                // As in TeleOp, the transfer runs whenever the flywheel does.
                .stopAndAdd(() -> transferMotor.setPower(1.0))
                .waitSeconds(GATE_OPEN_SECONDS)
                .stopAndAdd(() -> setGateOpen(true))
                .waitSeconds(INTAKE_ON_SECONDS - GATE_OPEN_SECONDS)
                .stopAndAdd(() -> intakeMotor.setPower(1.0))
                .waitSeconds(PRELOAD_DONE_SECONDS - INTAKE_ON_SECONDS)
                // Close the gate as the robot sets off on its first move. The intake keeps running: it takes the
                // partner's balls during the push.
                .stopAndAdd(() -> setGateOpen(false));
    }

    @Override
    protected boolean runsMechanisms() {
        return true;
    }

    @Override
    protected TrajectoryActionBuilder travelBuilder(Pose2d start) {
        MecanumDrive.Params p = MecanumDrive.PARAMS;
        double availableVolts = drive.voltageSensor.getVoltage() - VOLTAGE_RESERVE - p.kS;
        double kV = p.kV / p.inPerTick;
        double kA = p.kA / p.inPerTick;
        // Leave room for acceleration, tracking corrections and voltage sag under load.
        double cruiseWheelSpeed = (availableVolts - kA * CRUISE_WHEEL_ACCEL) / kV;
        if (!Double.isFinite(cruiseWheelSpeed) || cruiseWheelSpeed <= 0) {
            return super.travelBuilder(start);
        }

        VelConstraint speed = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(Math.min(MAX_WHEEL_SPEED, cruiseWheelSpeed)),
                new AngularVelConstraint(p.maxAngVel)));
        VelConstraint unitWheelSpeed = drive.kinematics.new WheelVelConstraint(1.0);
        AccelConstraint accel = (pose, path, displacement) -> {
            // A strafe takes more wheel travel per inch than a forward move. Use the most heavily loaded wheel.
            double pathPerWheel = unitWheelSpeed.maxRobotVel(pose, path, displacement);
            double launchWheelSpeed = Math.max(0, (availableVolts - kA * LAUNCH_ACCEL / pathPerWheel) / kV);
            double launchSpeed = launchWheelSpeed * pathPerWheel;
            // Each straight starts from rest. At v²/(2a), ease off until the wheels reach their cruise speed.
            double launchDistance = launchSpeed * launchSpeed / (2 * LAUNCH_ACCEL);
            double maxAccel = displacement < launchDistance ? LAUNCH_ACCEL : CRUISE_WHEEL_ACCEL * pathPerWheel;
            return new MinMax(-MAX_BRAKING, maxAccel);
        };
        return drive.actionBuilder(start, speed, accel);
    }
}

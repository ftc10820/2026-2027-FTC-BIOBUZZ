package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto Blue Garden", group = "Auto")
public class AutoBlueGarden extends BlueAutoOpMode {
    // Road Runner headings are counterclockwise from +X. The garden is toward -Y.
    private static final double COUNTERCLOCKWISE_QUARTER_TURN = Math.PI / 2.0;
    private static final Pose2d START_POSE = new Pose2d(60, 14, COUNTERCLOCKWISE_QUARTER_TURN);
    private static final Vector2d FIRST_FLOWER_PICKUP = new Vector2d(22, 63);
    private static final Vector2d FIRST_FLOWER_EXIT = new Vector2d(22, 50);
    // The robot faces -X here, so its forward is -X and its left is -Y.
    // Was (-60, -25): 2 in further forward and 4 in further left.
    private static final Vector2d SECOND_FLOWER_PICKUP = new Vector2d(-62, 29);
    // The robot stops here, at the same x as the second shot, so it can strafe straight right to it.
    // Was (-55, -45), which made the strafe go 10 in backward as well.
    private static final Vector2d SECOND_SHOT_APPROACH = new Vector2d(-45, 45);
    // The second shot happens here, in line with and in front of the second flower.
    private static final Vector2d SECOND_FLOWER_STAGING = new Vector2d(-45, 25);
    // After that shot the robot backs up 6 in (+X, since it faces -X) and lowers the ramp here.
    private static final Vector2d SECOND_FLOWER_RAMP_DOWN = new Vector2d(-39, 25);
    // Was (-60, -55), straight left: now a slight diagonal back from the wall, 5 in further left.
    private static final Vector2d PARK_POSITION = new Vector2d(-55, 60);

    // Use the encoder direction that points the turret toward the hive from the garden start.
    private static final double FIRST_TURRET_DEGREES = 80.0;
    private static final double SECOND_TURRET_DEGREES = 170.0;
    // Flywheel speed for each shot.
    private static final double PRELOAD_RPM = 1800.0;
    private static final double SECOND_SHOT_RPM = 1700.0;
    private static final double FLOWER_SHOT_RPM = 1800.0;
    private static final double SPIN_UP_SECONDS = 3.0;
    private static final double FLOWER_INTAKE_SECONDS = 1.5;
    // Shoots the second flower's balls while intaking them.
    private static final double FINAL_SHOT_SECONDS = 6.0;
    private static final double PARK_MAX_WHEEL_SPEED = 80.0;
    private static final ProfileAccelConstraint PARK_ACCEL = new ProfileAccelConstraint(-60.0, 80.0);

    @Override
    protected void runAuto() {
        Action auto = new SequentialAction(buildPreload(), buildRoute());

        if (!waitForAutoStart(START_POSE)) {
            return;
        }
        runActions(auto);
    }

    private Action buildPreload() {
        return addShot(autoActionBuilder(START_POSE)
                .stopAndAdd(() -> {
                    setTurretPositionDegrees(FIRST_TURRET_DEGREES);
                    setShooterRpm(PRELOAD_RPM);
                })
                .waitSeconds(SPIN_UP_SECONDS), true, 3.0)
                .build();
    }

    private Action buildRoute() {
        TrajectoryActionBuilder pickup = autoActionBuilder(START_POSE)
                .stopAndAdd(() -> {
                    flowerRampServo.setPosition(FLOWER_RAMP_DOWN);
                    // Change speed early so the flywheel has the whole drive to settle at 1700.
                    setShooterRpm(SECOND_SHOT_RPM);
                })
                .strafeToConstantHeading(new Vector2d(FIRST_FLOWER_PICKUP.x, 45))
                .stopAndAdd(() -> {
                    setGateOpen(false);
                    intakeMotor.setPower(1.0);
                })
                .strafeToConstantHeading(FIRST_FLOWER_PICKUP)
                .waitSeconds(FLOWER_INTAKE_SECONDS);

        TrajectoryActionBuilder toSecondShot = pickup
                .stopAndAdd(() -> intakeMotor.setPower(0.0))
                .strafeToConstantHeading(FIRST_FLOWER_EXIT)
                .stopAndAdd(() -> flowerRampServo.setPosition(FLOWER_RAMP_UP))
                .turn(COUNTERCLOCKWISE_QUARTER_TURN)
                .strafeToConstantHeading(SECOND_SHOT_APPROACH)
                .stopAndAdd(() -> setTurretPositionDegrees(SECOND_TURRET_DEGREES))
                // Straight right strafe (+Y, since the robot faces -X) into the shooting spot.
                .strafeToConstantHeading(SECOND_FLOWER_STAGING);

        // Second shot: the first flower's balls, from in front of the second flower.
        return addShot(toSecondShot, true)
                .stopAndAdd(() -> setShooterRpm(FLOWER_SHOT_RPM))
                // Back up, lower the ramp, then drive forward into the flower.
                .strafeToConstantHeading(SECOND_FLOWER_RAMP_DOWN)
                .stopAndAdd(() -> flowerRampServo.setPosition(FLOWER_RAMP_DOWN))
                .strafeToConstantHeading(SECOND_FLOWER_PICKUP)
                // Start shooting and intaking together on arrival so held balls leave as new ones come in.
                .stopAndAdd(() -> {
                    setGateOpen(true);
                    transferMotor.setPower(1.0);
                    intakeMotor.setPower(1.0);
                })
                .waitSeconds(FINAL_SHOT_SECONDS)
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    transferMotor.setPower(0.0);
                    setGateOpen(false);
                    setShooterRpm(0.0);
                })
                .afterTime(1.5, () -> flowerRampServo.setPosition(FLOWER_RAMP_UP))
                // Turn the turret from -170 back to its magnet while strafing left, so TeleOp starts zeroed.
                .afterTime(0.0, returnTurretToMagnet())
                .strafeToConstantHeading(PARK_POSITION,
                        drive.kinematics.new WheelVelConstraint(PARK_MAX_WHEEL_SPEED), PARK_ACCEL)
                .build();
    }
}

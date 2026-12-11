package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue Garden: Auto Red Garden rotated 180 degrees about the field center. The BIOBUZZ manual (section 9.3)
 * puts the two GARDENS in opposite corners of the field, so blue is red turned 180 degrees, not mirrored
 * left-right. Every field point is the red one with x and y negated, and every heading is turned 180 degrees,
 * so the robot makes the same moves relative to itself: the same forward, left and right, the same turns
 * and the same turret angles. When the red route changes, change the matching point here (negate x and y).
 */
@Autonomous(name = "Auto Blue Garden", group = "Auto")
public class AutoBlueGarden extends AllianceAutoOpMode {
    @Override
    protected int hivePipeline() {
        return PIPE_BLUE_HIVE;
    }

    // Road Runner headings are counterclockwise from +X. The garden is toward +Y.
    private static final double CLOCKWISE_QUARTER_TURN = -Math.PI / 2.0;
    // Red (60, -14) facing -Y.
    private static final Pose2d START_POSE = new Pose2d(-60, 14, Math.PI / 2.0);
    // In line with the first flower, before driving into it. Red (22, -45).
    private static final Vector2d FIRST_FLOWER_STAGING = new Vector2d(-22, 45);
    // Red (22, -63).
    private static final Vector2d FIRST_FLOWER_PICKUP = new Vector2d(-22, 63);
    // Red (22, -50).
    private static final Vector2d FIRST_FLOWER_EXIT = new Vector2d(-22, 50);
    // The robot faces +X here, so its forward is +X and its left is +Y. Red (-62, -29).
    private static final Vector2d SECOND_FLOWER_PICKUP = new Vector2d(62, 29);
    // The robot stops here, at the same x as the strafe, so it can strafe straight right. Red (-45, -45).
    private static final Vector2d SECOND_SHOT_APPROACH = new Vector2d(45, 45);
    // The strafe right ends here, in front of the second flower: 11 in right (-Y). Red (-45, -34).
    private static final Vector2d SECOND_FLOWER_STAGING = new Vector2d(45, 34);
    // The robot then drives 10 in forward (+X) and takes the second shot here. Red (-55, -34).
    private static final Vector2d SECOND_SHOT_POSITION = new Vector2d(55, 34);
    // After that shot the robot backs straight up (-X) to here and lowers the ramp. Red (-39, -34).
    private static final Vector2d SECOND_FLOWER_RAMP_DOWN = new Vector2d(39, 34);
    // From the second flower pickup, strafe 32 in left (+Y) and 15 in back (-X).
    private static final Vector2d PARK_POSITION = new Vector2d(47, 61);

    // Turret angles, clockwise from forward: the same as red, since the robot makes the same moves.
    private static final double FIRST_TURRET_DEGREES = -90.0;
    private static final double SECOND_TURRET_DEGREES = -170.0;
    // Flywheel speed for each shot (the same as red).
    private static final double PRELOAD_RPM = 1750.0;
    private static final double SECOND_SHOT_RPM = 1750.0;
    private static final double FLOWER_SHOT_RPM = 1750.0;
    private static final double SPIN_UP_SECONDS = 3.0;
    private static final double FLOWER_INTAKE_SECONDS = 1.5;
    // Shoots the second flower's balls while intaking them.
    private static final double FINAL_SHOT_SECONDS = 5.0;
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
                    // Change speed early so the flywheel has the whole drive to settle at the second shot speed.
                    setShooterRpm(SECOND_SHOT_RPM);
                })
                .strafeToConstantHeading(FIRST_FLOWER_STAGING)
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
                // Turn to face +X, toward the second flower.
                .turn(CLOCKWISE_QUARTER_TURN)
                .strafeToConstantHeading(SECOND_SHOT_APPROACH)
                .stopAndAdd(() -> setTurretPositionDegrees(SECOND_TURRET_DEGREES))
                // Straight right strafe (-Y, since the robot faces +X) into line with the flower.
                .strafeToConstantHeading(SECOND_FLOWER_STAGING)
                // Then 10 in forward to the shooting spot.
                .strafeToConstantHeading(SECOND_SHOT_POSITION);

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

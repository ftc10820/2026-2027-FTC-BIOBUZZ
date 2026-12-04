package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Red Loading: starts opposite the audience, facing the hive along +X, and waits for the hive to flip.
 *
 * Flipped in time:  shoot the preload from the start, turn around, intake from the flower beside the
 *                   start while shooting, then park.
 * Not flipped:      drive under the hive to the far side and shoot assurance shots back at it with the
 *                   turret turned 180, drive back under the hive, turn around, intake from our flower
 *                   while shooting, then park.
 *
 * Road Runner headings are counterclockwise from +X. Facing +X, the robot's left is +Y; after turning
 * around to face -X, its left is -Y. Turret 0 points forward and 180 points backward.
 */
@Autonomous(name = "Auto Red Loading", group = "Auto")
public class AutoRedLoading extends RedAutoOpMode {
    // Was (-61, -10): the robot now starts 4 in further forward, toward the hive.
    private static final Pose2d START_POSE = new Pose2d(-57, -10, 0.0);
    // Shot spot on the far side of the hive, in the same lane as the start.
    private static final Vector2d FAR_SIDE_SHOT = new Vector2d(55, -10);
    // Both routes turn around here to face the flower (-X).
    private static final Vector2d TURN_AROUND_SPOT = new Vector2d(-40, -10);
    // In line with the flower, before driving forward into it. Was y = -24: 3 in further left (-Y).
    private static final Vector2d FLOWER_STAGING = new Vector2d(-40, -27);
    private static final Vector2d FLOWER_PICKUP = new Vector2d(-55, -27);
    // The pickup wiggles 1 in back and forth to pull balls in.
    private static final Vector2d FLOWER_WIGGLE = new Vector2d(-56, -27);
    private static final Vector2d PARK_EXIT = new Vector2d(-50, -27);
    // Was (-50, -55): now a slight diagonal, 5 in back (+X) as well as left (-Y).
    private static final Vector2d PARK_POSITION = new Vector2d(-45, -58);

    private static final double CLOCKWISE_HALF_TURN = -Math.PI;
    // Turret angles, clockwise from forward.
    private static final double START_TURRET_DEGREES = 0.0;      // robot faces the hive
    private static final double FAR_SIDE_TURRET_DEGREES = 180.0; // robot still faces +X, away from the hive
    private static final double FLOWER_TURRET_DEGREES = 180.0;   // robot faces -X, away from the hive

    private static final double START_RPM = 1800.0;
    private static final double FAR_SIDE_RPM = 1700.0;
    private static final double FLOWER_RPM = 1800.0;

    // Waits up to this long for the hive to flip; it stops waiting as soon as a flip is confirmed.
    private static final double HIVE_CHECK_SECONDS = 10.0;
    // The opposite-audience red cell's tags. These come into view when the hive flips.
    private static final int WATCHED_TAG_MIN = 30;
    private static final int WATCHED_TAG_MAX = 33;

    // The start shot fires all 4 preloaded balls.
    private static final double START_SHOT_SECONDS = 3.0;
    // Extra shooting time at the flower, after the pickup wiggles (which also shoot, about 2 s).
    private static final double FLOWER_SHOT_SECONDS = 2.0;

    @Override
    protected void runAuto() {
        // Build both routes before START, since building trajectories takes time.
        Action flippedRoute = buildFlippedRoute();
        Action notFlippedRoute = buildNotFlippedRoute();
        if (!waitForAutoStart(START_POSE)) {
            return;
        }

        setShooterRpm(START_RPM);
        setTurretPositionDegrees(START_TURRET_DEGREES);
        HiveStatus hive = observeHive(HIVE_CHECK_SECONDS,
                id -> id >= WATCHED_TAG_MIN && id <= WATCHED_TAG_MAX);
        if (!opModeIsActive()) {
            return;
        }

        // The hive counts as flipped once its tags have been seen for 1.5 s. Anything else after 10 s
        // (tags never confirmed, or no camera frames) takes the assurance route.
        boolean flipped = hive == HiveStatus.TAG_VISIBLE;
        telemetry.addLine(flipped
                ? "Red Loading: hive flipped. Shooting from the start."
                : "Red Loading: hive not flipped (" + hive + "). Going to the far side.");
        telemetry.update();
        runActions(flipped ? flippedRoute : notFlippedRoute);
    }

    private Action buildFlippedRoute() {
        TrajectoryActionBuilder path = addShot(autoActionBuilder(START_POSE), true, START_SHOT_SECONDS)
                // Drive forward to make room, then turn around to face the flower.
                .strafeToConstantHeading(TURN_AROUND_SPOT)
                .turn(CLOCKWISE_HALF_TURN);
        return addFlowerAndPark(path);
    }

    private Action buildNotFlippedRoute() {
        TrajectoryActionBuilder path = autoActionBuilder(START_POSE)
                .stopAndAdd(() -> {
                    setShooterRpm(FAR_SIDE_RPM);
                    // The turret turns around while the robot drives, facing back at the hive.
                    setTurretPositionDegrees(FAR_SIDE_TURRET_DEGREES);
                })
                // Drive forward under the hive to the far side.
                .strafeToConstantHeading(FAR_SIDE_SHOT);

        path = addShot(path, true)
                .stopAndAdd(() -> setShooterRpm(FLOWER_RPM))
                // Drive backward under the hive, then turn around to face the flower.
                .strafeToConstantHeading(TURN_AROUND_SPOT)
                .turn(CLOCKWISE_HALF_TURN);
        return addFlowerAndPark(path);
    }

    /** Starts at TURN_AROUND_SPOT facing -X. Intakes from our flower while shooting, then parks. */
    private Action addFlowerAndPark(TrajectoryActionBuilder path) {
        path = path
                .stopAndAdd(() -> {
                    flowerRampServo.setPosition(FLOWER_RAMP_DOWN);
                    setTurretPositionDegrees(FLOWER_TURRET_DEGREES);
                    setShooterRpm(FLOWER_RPM);
                })
                // Strafe left (-Y) into line with the flower.
                .strafeToConstantHeading(FLOWER_STAGING)
                .stopAndAdd(() -> intakeMotor.setPower(1.0))
                // Drive forward into the flower.
                .strafeToConstantHeading(FLOWER_PICKUP)
                // Shoot while intaking, so balls leave as new ones come in.
                .stopAndAdd(() -> {
                    setGateOpen(true);
                    transferMotor.setPower(1.0);
                });

        return addPickupCycles(path, FLOWER_PICKUP, FLOWER_WIGGLE)
                .waitSeconds(FLOWER_SHOT_SECONDS)
                .stopAndAdd(this::stopScoringMechanisms)
                .strafeToConstantHeading(PARK_EXIT)
                // Turn the turret back to its magnet while strafing left, so TeleOp starts zeroed.
                .afterTime(0.0, returnTurretToMagnet())
                .strafeToConstantHeading(PARK_POSITION)
                .build();
    }
}

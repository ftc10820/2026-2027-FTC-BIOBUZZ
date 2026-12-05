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
 * Not flipped:      no shooting: drive forward, then strafe right into the same park spot.
 *
 * Road Runner headings are counterclockwise from +X. Facing +X, the robot's left is +Y; after turning
 * around to face -X, its left is -Y. Turret 0 points forward and 180 points backward.
 */
@Autonomous(name = "Auto Red Loading", group = "Auto")
public class AutoRedLoading extends AllianceAutoOpMode {
    @Override
    protected int hivePipeline() {
        return PIPE_RED_HIVE;
    }

    // Was (-61, -10): the robot now starts 4 in further forward, toward the hive.
    private static final Pose2d START_POSE = new Pose2d(-57, -10, 0.0);
    // The flipped route turns around here to face the flower (-X).
    private static final Vector2d TURN_AROUND_SPOT = new Vector2d(-40, -10);
    // In line with the flower, before driving forward into it. Was y = -24: 3 in further left (-Y).
    private static final Vector2d FLOWER_STAGING = new Vector2d(-40, -27);
    private static final Vector2d FLOWER_PICKUP = new Vector2d(-55, -27);
    // The pickup wiggles 1 in back and forth to pull balls in.
    private static final Vector2d FLOWER_WIGGLE = new Vector2d(-56, -27);
    private static final Vector2d PARK_EXIT = new Vector2d(-50, -27);
    // From PARK_EXIT: 37 in left (-Y) and 17 in back (+X), about 25 deg off straight left.
    // Was (-45, -58): 31 in left and 5 in back, about 9 deg off straight left.
    private static final Vector2d PARK_POSITION = new Vector2d(-33, -64);

    private static final double CLOCKWISE_HALF_TURN = -Math.PI;
    // Turret angles, clockwise from forward.
    private static final double START_TURRET_DEGREES = 0.0;      // robot faces the hive
    // Was 180: now 10 deg further clockwise. 190 clockwise is past the 180 deg travel limit, so the
    // turret reaches the same direction the other way round, at -170.
    private static final double FLOWER_TURRET_DEGREES = -170.0;  // robot faces -X, away from the hive

    // First shot, from the start. Was 1800.
    private static final double START_RPM = 1700.0;
    // Second shot, at the flower. Was 1800.
    private static final double FLOWER_RPM = 1750.0;

    // Waits up to this long for the hive to flip; it stops waiting as soon as a flip is confirmed.
    // Was 10.
    private static final double HIVE_CHECK_SECONDS = 12.0;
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

        // The hive counts as flipped once its tags have been seen for 1.5 s. Anything else after 12 s
        // (tags never confirmed, or no camera frames) goes straight to park.
        boolean flipped = hive == HiveStatus.TAG_VISIBLE;
        telemetry.addLine(flipped
                ? "Red Loading: hive flipped. Shooting from the start."
                : "Red Loading: hive not flipped (" + hive + "). Parking.");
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

    /** The hive never flipped: no shooting, just park. The turret stays at zero, facing forward. */
    private Action buildNotFlippedRoute() {
        return autoActionBuilder(START_POSE)
                .stopAndAdd(() -> setShooterRpm(0.0))
                // Drive forward (+X) until in line with the park spot.
                .strafeToConstantHeading(new Vector2d(PARK_POSITION.x, START_POSE.position.y))
                // Strafe right (-Y, since the robot faces +X) into the park spot.
                .strafeToConstantHeading(PARK_POSITION)
                .build();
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
                // Start turning the turret back to its magnet as soon as shooting ends, so it is zeroed for
                // TeleOp before auto time runs out. It keeps turning while the robot backs out and parks.
                .afterTime(0.0, returnTurretToMagnet())
                .strafeToConstantHeading(PARK_EXIT)
                .strafeToConstantHeading(PARK_POSITION)
                .build();
    }
}

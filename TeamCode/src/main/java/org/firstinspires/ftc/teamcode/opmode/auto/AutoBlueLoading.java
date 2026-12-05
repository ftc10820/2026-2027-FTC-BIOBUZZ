package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue Loading: Auto Red Loading rotated 180 degrees about the field center, like Auto Blue Garden. The
 * BIOBUZZ manual (section 9.3) puts the two GARDENS in opposite corners of the field, so blue is red turned
 * 180 degrees, not mirrored left-right.
 * Every field point is the red one with x and y negated, and every heading is turned 180 degrees, so the
 * robot makes the same moves relative to itself: the same forward, left and right, the same turn and the
 * same turret angles. It uses the blue hive pipeline and watches blue tags.
 *
 * Starts facing the hive along -X and waits for the hive to flip.
 * Flipped in time:  shoot the preload from the start, turn around, intake from the flower beside the
 *                   start while shooting, then park.
 * Not flipped:      no shooting: drive forward, then strafe right into the same park spot.
 *
 * Road Runner headings are counterclockwise from +X. Facing -X, the robot's left is -Y; after turning
 * around to face +X, its left is +Y. Turret 0 points forward and 180 points backward.
 */
@Autonomous(name = "Auto Blue Loading", group = "Auto")
public class AutoBlueLoading extends AllianceAutoOpMode {
    @Override
    protected int hivePipeline() {
        return PIPE_BLUE_HIVE;
    }

    // Red (-57, -10) facing +X.
    private static final Pose2d START_POSE = new Pose2d(57, 10, Math.PI);
    // The flipped route turns around here to face the flower (+X). Red (-40, -10).
    private static final Vector2d TURN_AROUND_SPOT = new Vector2d(40, 10);
    // In line with the flower, before driving forward into it. Red (-40, -27).
    private static final Vector2d FLOWER_STAGING = new Vector2d(40, 27);
    // Red (-55, -27).
    private static final Vector2d FLOWER_PICKUP = new Vector2d(55, 27);
    // The pickup wiggles 1 in back and forth to pull balls in. Red (-56, -27).
    private static final Vector2d FLOWER_WIGGLE = new Vector2d(56, 27);
    // Red (-50, -27).
    private static final Vector2d PARK_EXIT = new Vector2d(50, 27);
    // From PARK_EXIT: 37 in left (+Y) and 17 in back (-X). Red (-33, -64).
    private static final Vector2d PARK_POSITION = new Vector2d(33, 64);

    private static final double CLOCKWISE_HALF_TURN = -Math.PI;
    // Turret angles, clockwise from forward: the same as red, since the robot makes the same moves.
    private static final double START_TURRET_DEGREES = 0.0;      // robot faces the hive
    // 190 clockwise is past the 180 deg travel limit, so the turret goes the other way round, to -170.
    private static final double FLOWER_TURRET_DEGREES = -170.0;  // robot faces +X, away from the hive

    // Flywheel speeds (the same as red). First shot, from the start.
    private static final double START_RPM = 1700.0;
    // Second shot, at the flower.
    private static final double FLOWER_RPM = 1750.0;

    // Waits up to this long for the hive to flip; it stops waiting as soon as a flip is confirmed.
    private static final double HIVE_CHECK_SECONDS = 12.0;
    // The blue cell's tags that come into view when the hive flips. Red watches 30-33, its cell on the
    // side opposite the audience. The field turned 180 degrees puts that cell on the blue cell on the
    // audience side, which the manual (section 9.9) gives as 38-41. (42-45 is the far-side blue cell.)
    private static final int WATCHED_TAG_MIN = 38;
    private static final int WATCHED_TAG_MAX = 41;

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
                ? "Blue Loading: hive flipped. Shooting from the start."
                : "Blue Loading: hive not flipped (" + hive + "). Parking.");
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
                // Drive forward (-X) until in line with the park spot.
                .strafeToConstantHeading(new Vector2d(PARK_POSITION.x, START_POSE.position.y))
                // Strafe right (+Y, since the robot faces -X) into the park spot.
                .strafeToConstantHeading(PARK_POSITION)
                .build();
    }

    /** Starts at TURN_AROUND_SPOT facing +X. Intakes from our flower while shooting, then parks. */
    private Action addFlowerAndPark(TrajectoryActionBuilder path) {
        path = path
                .stopAndAdd(() -> {
                    flowerRampServo.setPosition(FLOWER_RAMP_DOWN);
                    setTurretPositionDegrees(FLOWER_TURRET_DEGREES);
                    setShooterRpm(FLOWER_RPM);
                })
                // Strafe left (+Y) into line with the flower.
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

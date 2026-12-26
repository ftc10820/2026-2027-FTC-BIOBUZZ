package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.Vector2dDual;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.function.BooleanSupplier;

/**
 * Route for the 3 Tip (COC) autos. Coordinates are in inches, written for Red and turned 180 degrees about the
 * field center for Blue (the manual puts the gardens in opposite corners, so Blue is Red rotated, not mirrored).
 * Write every point with point(redX, redY) and every heading with angle(redRadians), and Blue follows on its own.
 *
 * The red GARDEN (manual Figure 9-2) is the 23 x 2 in strip along the audience wall (x = 72) from the red-wall
 * corner to y = -49, with the balls lined up against that wall. The robot starts facing -Y, along that wall toward
 * the garden, curves round to face the garden (+X) for the pickup, backs out on a semicircle that leaves it facing
 * the hive (-X) for the second shot, and faces the flower (-Y) from then on. The turret tracks the hive by
 * odometry, corrected by the Limelight, for the whole auto until the park (runActions does this every loop). The
 * flywheel speed follows the Limelight's distance to the hive tags for the preload only. From then on it holds
 * SHOOT_SPOT_RPM for both later shots, from (54, -15) and (61, -15), so it is already at speed when the robot
 * gets there.
 *
 * Route (Red):
 * 1. Start at (61, -14). Wait 2 s, open the gate and shoot the 4 preloaded balls for 1.5 s, close the gate.
 * 2. Curve wide to (51, -60), intaking, turning left on the way to face the garden. Turn 15 degrees right for the last
 *    ball, in the corner, and stay there intaking for 1.5 s.
 * 3. Back out to (54, -15) on a semicircle that swings out toward the hive. The robot drives it in reverse, its
 *    back leading, so it ends facing the hive (-X), its back 9 in from the audience wall. Wait there until the
 *    Limelight sees the hive's tags (the hive has tipped), then shoot for 1.5 s.
 * 4. Curve into the flower at (23, -57) in one move without stopping, turning left on the way to face it,
 *    lowering the flower ramp before getting there. Stay there for 1.5 s, intaking.
 * 5. Straight back to (61, -15), still facing the flower's way (-Y), and shoot for 1.5 s.
 * 6. Park at (-24, -60) on one curve that drops steeply first, to get under the hive frame, then flattens out
 *    once past the frame's corner.
 *
 * When the partner does not tip the hive back (the audience CELL's tags stay out of view):
 * A. At the second shot, with 9 s of AUTO left: drive under the hive to (-58, -9), on its other side, and shoot
 *    into the far CELL, which is the one that is up. Then, if there is time to finish the third shot, come back
 *    under the hive to (40, -12), curve into the flower and go on from step 5. If not, park at (-24, -60).
 * B. At the third shot, with 6 s left: drive under the hive to (-58, -9), shoot, and park at (-24, -60). If it is
 *    already too late to get there and shoot, only park.
 * If the tags are in view when the robot gets to a shooting spot, it shoots right away. That is also what happens
 * when the volley before did not tip the hive.
 *
 * Clearances are for an 18 x 18 in robot, from the manual (Section 9): the hive frame covers x = -19.5 to 19.5,
 * y = -24.73 to 24.73, and the red-wall flower is at about x = 23 on the wall (y = -72).
 */
public abstract class ThreeTipCOCAutoOpMode extends AllianceAutoOpMode {
    private static final double START_X = 61, START_Y = -14;
    // Headings, for Red. At the start: -Y, along the audience wall toward the garden.
    private static final double START_HEADING = -Math.PI / 2;
    // Facing the garden: +X, the audience wall, where the garden's balls are.
    private static final double FACING_GARDEN = 0.0;
    // Facing the hive from the shooting spot: -X. The hive's audience CELL is 2.6 degrees off that.
    private static final double FACING_HIVE = -Math.PI;
    // Facing the red-wall flower: -Y.
    private static final double FACING_FLOWER = -Math.PI / 2;
    // Garden pickup. Facing the garden here, the robot's front is at x = 60 by odometry, and its sides 3 in from
    // the red wall (y = -72). At (61, -61) the robot hit the wall hard, and at x = 59 it still drove into the garden
    // and skidded its wheels. x = 56 and x = 53 were still too far forward.
    private static final double GARDEN_X = 51, GARDEN_Y = -60;
    // The curve into the garden, from the start: the robot turns left evenly, from the start heading to face the
    // garden, while it leaves the start moving 50 degrees right of straight down (toward -X) and arrives moving 10
    // degrees below +X, almost straight at the balls. The curve bows out toward the field to x = 41. The robot
    // reaches the balls facing them, with almost no sliding along them. (Tighter curves, out to
    // x = 52 or less, came in from the side and hit the balls with the robot's right side.)
    private static final double GARDEN_START_TANGENT = Math.toRadians(-140);
    private static final double GARDEN_END_TANGENT = Math.toRadians(-10);
    // At the garden pickup: turn this far right (clockwise), swinging the front toward the corner for the last
    // ball. The robot does not turn back: the curve back to the shooting spot keeps turning it right, to face the
    // hive. During the turn the robot's corners reach x = 62 and y = -71.
    private static final double PICKUP_TURN_RADIANS = Math.toRadians(15);
    // The shooting spot for the third shot, facing the flower's way (-Y).
    private static final double SHOOT_X = 61, SHOOT_Y = -15;
    // The second shot, facing the hive at the end of the curve back from the garden: 7 in ahead of the shooting
    // spot (toward -X), so the robot, arriving back first and moving toward the audience wall, stops with its back
    // 9 in from the wall. Ending at x = 61 and then x = 57 it ran into the wall.
    private static final double SECOND_SHOT_X = 54;
    // The curve back from the garden is a semicircle through here, its widest point (13 in out from the garden's
    // x = 51), made of two quarter-circle-like curves.
    private static final double SEMICIRCLE_X = 38, SEMICIRCLE_Y = -38;
    // The red-wall flower's intake spot. From testing this auto, 2 in deeper than the -55 that 3 Tip (CCC) uses at
    // this flower.
    private static final double FLOWER_X = 23, FLOWER_Y = -57;
    // The curve into the flower (53 in, from the second shot): the robot turns left evenly, from facing the hive to
    // facing the flower, and arrives moving straight into it (-Y). It passes 5.6 in from the hive frame's corner
    // (19.5, -24.73). One move: strafing, stopping to turn and driving in took 2 s longer.
    private static final double FLOWER_START_TANGENT = Math.toRadians(-120);
    private static final double FLOWER_END_TANGENT = -Math.PI / 2;
    // The flower ramp comes down this far (in) along that curve: about 1.5 s before the robot gets to the flower.
    private static final double RAMP_DOWN_AFTER_IN = 14.3;
    // Park, partly in the loading zone (x = -47 to -24, y = -72 to -61).
    private static final double PARK_X = -24, PARK_Y = -60;
    // The park curve leaves the shooting spot heading straight down (-Y), which takes it below the hive frame
    // before it moves toward -X, and arrives at the park heading 30 degrees below -X. Its closest approach to
    // the frame is 11.6 in, at the frame's corner (19.5, -24.73). It passes 5.8 in above the red-wall flower.
    private static final double PARK_START_TANGENT = -Math.PI / 2;
    private static final double PARK_END_TANGENT = Math.toRadians(-150);
    // The other side of the hive: the spot in front of the far CELL. The robot stops 5 in from the far wall. It is at
    // y = -9, not -12, because at x = -58 and y = -12 its corner would be in the flower on that wall. Here it is about
    // 2.6 in from it. The turret makes up for the 3 in.
    private static final double FAR_X = -58, FAR_Y = -9;
    // The drive under the hive. The frame is open underneath (the low CELL is 30.6 in up), between legs that stand on
    // the rails at y = -24.73 and 24.73 and lean inward going up. The robot goes through at y = -4, which leaves 5 in to
    // the red leg even if the robot is 18 in tall right out to its side. At y = -7 it brushed the hive. It reaches 5 in
    // past the middle of the field, onto the blue side. It goes straight from
    // UNDER_HIVE_X to -UNDER_HIVE_X, so it is square with the frame while it is under it.
    private static final double UNDER_HIVE_X = 24, UNDER_HIVE_Y = -4;
    private static final double UNDER_HIVE_MAX_SPEED = 45.0;
    // Facing the hive's way (-X) at the far spot, the far CELL is right behind the robot, at the turret's 180 degree
    // limit. The robot turns this far left there, so the turret has room on both sides.
    private static final double FAR_TURN_RADIANS = Math.toRadians(10);
    // On the way back from the far spot to the flower: the robot stops here, clear of the hive, and curves in.
    private static final double BACK_X = 40, BACK_Y = -12;
    private static final double BACK_FLOWER_START_TANGENT = Math.toRadians(-75);
    // The flower ramp comes down this far (in) along that 49 in curve: also about 1.5 s before the flower.
    private static final double BACK_RAMP_DOWN_AFTER_IN = 12.2;
    // Park from the far spot: 9 in of the robot is in the loading zone. The curve passes 3.1 in from the hive frame
    // and 3.5 in from an 18 in partner parked at (-48, -62). A partner parked farther toward +X than x = -43 is in the way.
    private static final double FAR_PARK_X = -24, FAR_PARK_Y = -60;
    private static final double FAR_PARK_START_TANGENT = Math.toRadians(-45);
    private static final double FAR_PARK_END_TANGENT = Math.toRadians(-90);
    // Speed limit on the curves: speed^2 / radius, the sideways acceleration, stays under this (in/s^2), so the
    // robot follows the curve instead of sliding wide.
    private static final double CURVE_ACCEL = 60.0;

    // Preload shot, in seconds from the start of auto. The flywheel and turret tracking start on the first loop.
    private static final double PRELOAD_GATE_OPEN_SECONDS = 2.0;
    private static final double PRELOAD_SHOT_SECONDS = 1.5;
    private static final double SHOT_SECONDS = 1.5;
    // The last volley (the flower's balls), from the third shot's spot or from the far spot: the intake feeds for
    // 1.3 s of it.
    private static final double LAST_SHOT_SECONDS = 1.5;
    // Each shot (shoot()): the gate opens, and the intake starts this much later to feed the balls to the flywheel.
    // The shot's time counts from the gate opening.
    private static final double FEED_DELAY_SECONDS = 0.2;
    // After the turn toward the last garden ball, the robot stays there intaking for this long.
    private static final double GARDEN_INTAKE_SECONDS = 1.5;
    // At the flower: the robot stays for FLOWER_STAY_SECONDS, and the intake runs for the first
    // FLOWER_INTAKE_SECONDS of it, then stays off until the next shot.
    private static final double FLOWER_STAY_SECONDS = 1.5;
    private static final double FLOWER_INTAKE_SECONDS = 1.5;
    // Flywheel speed (shooter shaft RPM) for both later shots, from (54, -15) and (61, -15), held from the end of
    // the preload to the last shot. 1750 is what the 2 Tip autos used for their preload from (60, -14), before the
    // autos changed speed with distance. Telemetry shows what the distance table gives once the Limelight sees the
    // tags from a spot: if shots land short or long, set this closer to that.
    private static final double SHOOT_SPOT_RPM = 1750.0;

    // How long the robot waits for the hive to tip back before it goes to the other side: until this many seconds
    // are left in AUTO. For the flower trip after the far shot to fit, the first has to be about 19 or more.
    private static final double AUTO_SECONDS = 30.0;
    private static final double SECOND_SHOT_WAIT_UNTIL_LEFT = 9.0;
    private static final double THIRD_SHOT_WAIT_UNTIL_LEFT = 6.0;
    // However late the robot gets to a shooting spot, it looks for the tags for this long.
    private static final double TIP_CHECK_MIN_SECONDS = 0.8;
    // Planned times (s), rounded up, for deciding what still fits before AUTO ends: from the third shot's spot to the
    // far spot; and from the far spot by way of the flower to the third shot's spot.
    private static final double DRIVE_TO_FAR_SECONDS = 4.1;
    private static final double FAR_TO_THIRD_SHOT_SECONDS = 10.8;

    // The hive has tipped once the Limelight has seen the tags of the CELL the turret aims at (at x = 61 that is
    // the audience CELL, tags 34-37 for Red) for this long without a break. Those tags only face this side of the
    // field while that CELL is up.
    private static final double TIP_CONFIRM_SECONDS = 0.5;
    // The second shot (right before the flower) counts the hive as tipped as soon as the Limelight sees a tag. It then
    // waits this long before the gate opens, whether or not the tags stay in view.
    private static final double SECOND_SHOT_TIP_CONFIRM_SECONDS = 0.0;
    private static final double SECOND_SHOT_DELAY_SECONDS = 0.5;
    // A tag dropping out of view for less than this (a blurry frame) does not restart the count.
    private static final double TIP_TAG_DROPOUT_SECONDS = 0.25;

    // MecanumDrive.PARAMS.lateralGain is 0, so Road Runner never corrects sideways error. While this auto runs,
    // sideways error gets the same correction as forward error (axialGain = 4), as in 3 Tip (CCC). Restored when
    // the auto ends.
    private static final double LATERAL_GAIN = 4.0;

    // Time since AUTO started.
    private final ElapsedTime autoClock = new ElapsedTime();

    protected final Pose2d startPose() {
        return new Pose2d(point(START_X, START_Y), angle(START_HEADING));
    }

    @Override
    protected final void runAuto() {
        Pose2d start = startPose();
        Action path = buildPath(start);
        if (!waitForAutoStart(start)) {
            return;
        }
        autoClock.reset();
        double tunedLateralGain = MecanumDrive.PARAMS.lateralGain;
        MecanumDrive.PARAMS.lateralGain = LATERAL_GAIN;
        try {
            runActions(path);
        } finally {
            MecanumDrive.PARAMS.lateralGain = tunedLateralGain;
        }
    }

    private Action buildPath(Pose2d start) {
        return new SequentialAction(
                toSecondShot(start),
                // The hive is up on this side: it tipped twice, or the preload did not tip it. Shoot, then the flower.
                // Otherwise the far CELL is up, so shoot from the other side.
                waitForHiveTip(SECOND_SHOT_WAIT_UNTIL_LEFT, SECOND_SHOT_TIP_CONFIRM_SECONDS,
                        new SequentialAction(secondShotAndFlower(), thirdShotAndPark()),
                        new SequentialAction(
                                farShot(new Pose2d(point(SECOND_SHOT_X, SHOOT_Y), angle(FACING_HIVE)), true, SHOT_SECONDS),
                                choose(() -> secondsLeft() >= FAR_TO_THIRD_SHOT_SECONDS + TIP_CONFIRM_SECONDS + LAST_SHOT_SECONDS,
                                        new SequentialAction(farSpotToFlower(), thirdShotAndPark()),
                                        parkFromFar(FACING_HIVE + FAR_TURN_RADIANS)))));
    }

    /** At the third shot's spot: shoot once the hive is up on this side, or go to the other side, and park. */
    private Action thirdShotAndPark() {
        return waitForHiveTip(THIRD_SHOT_WAIT_UNTIL_LEFT, TIP_CONFIRM_SECONDS,
                new SequentialAction(thirdShot(), parkFromThirdShot()),
                choose(() -> secondsLeft() >= DRIVE_TO_FAR_SECONDS + LAST_SHOT_SECONDS,
                        new SequentialAction(
                                farShot(thirdShotPose(), false, LAST_SHOT_SECONDS),
                                parkFromFar(FACING_FLOWER)),
                        parkFromThirdShot()));
    }

    private Pose2d thirdShotPose() {
        return new Pose2d(point(SHOOT_X, SHOOT_Y), angle(FACING_FLOWER));
    }

    private double secondsLeft() {
        return AUTO_SECONDS - autoClock.seconds();
    }

    /** Steps 1 to 3: the preload, the garden, and back to the second shot's spot. */
    private Action toSecondShot(Pose2d start) {
        TrajectoryActionBuilder path = autoActionBuilder(start);
        VelConstraint curveSpeed = curveSpeed(path.getBaseVelConstraint());
        // 1. Preload. As in TeleOp, the transfer runs whenever the flywheel does.
        path = path
                .stopAndAdd(() -> transferMotor.setPower(1.0))
                .waitSeconds(PRELOAD_GATE_OPEN_SECONDS);
        return shoot(path, PRELOAD_SHOT_SECONDS)
                // Close the gate. The intake keeps running for the garden pickup. The flywheel goes to the shooting
                // spot's speed now and holds it for both shots there.
                .stopAndAdd(() -> {
                    setGateOpen(false);
                    holdShooterRpm(SHOOT_SPOT_RPM);
                })
                // 2. Curve into the garden, intaking, turning left on the way to face it. Then 15 degrees right for
                // the last ball, in the corner, and stay there while the intake pulls the balls in.
                .setTangent(angle(GARDEN_START_TANGENT))
                .splineToLinearHeading(new Pose2d(point(GARDEN_X, GARDEN_Y), angle(FACING_GARDEN)),
                        angle(GARDEN_END_TANGENT), curveSpeed)
                .turn(-PICKUP_TURN_RADIANS)
                .waitSeconds(GARDEN_INTAKE_SECONDS)
                // 3. Back out on the semicircle to the second shot's spot, in one move. The robot drives it in reverse
                // with its heading following the curve, back first: it backs away from the garden (moving toward
                // -X), faces -Y at the widest point, and arrives moving toward +X facing the hive. Its corners stay
                // inside the walls as far as they reached in the turn. The intake keeps pulling the balls in on the
                // way and stops there.
                .setReversed(true)
                .splineTo(point(SEMICIRCLE_X, SEMICIRCLE_Y), angle(Math.PI / 2), curveSpeed)
                .splineTo(point(SECOND_SHOT_X, SHOOT_Y), angle(0.0), curveSpeed)
                .stopAndAdd(() -> intakeMotor.setPower(0.0))
                .build();
    }

    /** Step 4, and the drive of step 5: the second shot, the flower, and on to the third shot's spot. */
    private Action secondShotAndFlower() {
        TrajectoryActionBuilder path = autoActionBuilder(
                new Pose2d(point(SECOND_SHOT_X, SHOOT_Y), angle(FACING_HIVE)));
        VelConstraint curveSpeed = curveSpeed(path.getBaseVelConstraint());
        path = shoot(path.waitSeconds(SECOND_SHOT_DELAY_SECONDS), SHOT_SECONDS)
                // 4. Stop the intake and bring the gate all the way up for the flower. Curve into the flower in one
                // move, turning left on the way to face it. The flower ramp comes down on the way.
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    setGateForFlower();
                })
                .afterDisp(RAMP_DOWN_AFTER_IN, () -> flowerRampServo.setPosition(FLOWER_RAMP_DOWN))
                .setTangent(angle(FLOWER_START_TANGENT))
                .splineToLinearHeading(new Pose2d(point(FLOWER_X, FLOWER_Y), angle(FACING_FLOWER)),
                        angle(FLOWER_END_TANGENT), curveSpeed);
        return flowerIntakeAndBack(path);
    }

    /** At the flower: intake, then step 5's drive back to the third shot's spot. */
    private Action flowerIntakeAndBack(TrajectoryActionBuilder path) {
        return path
                .stopAndAdd(() -> intakeMotor.setPower(1.0))
                .waitSeconds(FLOWER_INTAKE_SECONDS)
                .stopAndAdd(() -> intakeMotor.setPower(0.0))
                .waitSeconds(FLOWER_STAY_SECONDS - FLOWER_INTAKE_SECONDS)
                // 5. Back to the shooting spot with the intake off, so the gate opens before the intake feeds the
                // balls, as in every shot.
                .strafeToConstantHeading(point(SHOOT_X, SHOOT_Y))
                .build();
    }

    private Action thirdShot() {
        return shoot(autoActionBuilder(thirdShotPose()), LAST_SHOT_SECONDS).build();
    }

    /**
     * Drives under the hive to the far spot, holding the balls, and shoots into the far CELL. Constant heading: the
     * robot drives forward from the second shot's spot (facing -X) and sideways from the third's (facing -Y). The
     * turret changes to the far CELL by itself once the robot is past the middle of the field.
     */
    private Action farShot(Pose2d from, boolean turnAtFarSpot, double shotSeconds) {
        TrajectoryActionBuilder path = autoActionBuilder(from);
        VelConstraint speed = underHiveSpeed(path.getBaseVelConstraint());
        path = path
                // The ramp must be up under the hive. After the flower it is still down.
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    flowerRampServo.setPosition(FLOWER_RAMP_UP);
                })
                .setTangent(angle(Math.toRadians(155)))
                .splineToConstantHeading(point(UNDER_HIVE_X, UNDER_HIVE_Y), angle(Math.PI), speed)
                .splineToConstantHeading(point(-UNDER_HIVE_X, UNDER_HIVE_Y), angle(Math.PI), speed)
                .splineToConstantHeading(point(FAR_X, FAR_Y), angle(Math.toRadians(190)), speed);
        if (turnAtFarSpot) {
            path = path.turn(FAR_TURN_RADIANS);
        }
        return shoot(path, shotSeconds).build();
    }

    /** From the far spot back under the hive to (40, -12), then into the flower, and on to the third shot's spot. */
    private Action farSpotToFlower() {
        TrajectoryActionBuilder path = autoActionBuilder(
                new Pose2d(point(FAR_X, FAR_Y), angle(FACING_HIVE + FAR_TURN_RADIANS)));
        VelConstraint speed = underHiveSpeed(path.getBaseVelConstraint());
        VelConstraint curveSpeed = curveSpeed(path.getBaseVelConstraint());
        path = path
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    setGateForFlower();
                })
                // Square with the frame again before going under it.
                .turn(-FAR_TURN_RADIANS)
                .setTangent(angle(Math.toRadians(10)))
                .splineToConstantHeading(point(-UNDER_HIVE_X, UNDER_HIVE_Y), angle(0.0), speed)
                .splineToConstantHeading(point(UNDER_HIVE_X, UNDER_HIVE_Y), angle(0.0), speed)
                .splineToConstantHeading(point(BACK_X, BACK_Y), angle(Math.toRadians(-45)), speed)
                .endTrajectory()
                .afterDisp(BACK_RAMP_DOWN_AFTER_IN, () -> flowerRampServo.setPosition(FLOWER_RAMP_DOWN))
                .setTangent(angle(BACK_FLOWER_START_TANGENT))
                .splineToLinearHeading(new Pose2d(point(FLOWER_X, FLOWER_Y), angle(FACING_FLOWER)),
                        angle(FLOWER_END_TANGENT), curveSpeed);
        return flowerIntakeAndBack(path);
    }

    /** Step 6: park from the third shot's spot. */
    private Action parkFromThirdShot() {
        return park(thirdShotPose(), PARK_START_TANGENT, PARK_X, PARK_Y, PARK_END_TANGENT);
    }

    private Action parkFromFar(double redHeading) {
        return park(new Pose2d(point(FAR_X, FAR_Y), angle(redHeading)),
                FAR_PARK_START_TANGENT, FAR_PARK_X, FAR_PARK_Y, FAR_PARK_END_TANGENT);
    }

    /**
     * Done shooting: stops the intake, transfer, flywheel and turret tracking, closes the gate, and parks. The ramp
     * comes up and the turret goes back to its magnet on the way, so TeleOp starts zeroed.
     */
    private Action park(Pose2d from, double startTangent, double redX, double redY, double endTangent) {
        TrajectoryActionBuilder path = autoActionBuilder(from);
        return path
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    transferMotor.setPower(0.0);
                    setGateOpen(false);
                    finishHiveTracking();
                })
                .afterTime(0.0, () -> flowerRampServo.setPosition(FLOWER_RAMP_UP))
                .afterTime(0.0, returnTurretToMagnet())
                .setTangent(angle(startTangent))
                .splineToConstantHeading(point(redX, redY), angle(endTangent),
                        curveSpeed(path.getBaseVelConstraint()))
                .build();
    }

    /**
     * One shot, the same every time: the gate opens, and FEED_DELAY_SECONDS later the intake starts and feeds the
     * balls to the flywheel. The shot lasts shotSeconds from the gate opening, and leaves the gate open and the
     * intake running. Turn the intake off before it, so the gate is open before the intake pushes any ball.
     */
    private TrajectoryActionBuilder shoot(TrajectoryActionBuilder path, double shotSeconds) {
        return path
                .stopAndAdd(() -> setGateOpen(true))
                .waitSeconds(FEED_DELAY_SECONDS)
                .stopAndAdd(() -> intakeMotor.setPower(1.0))
                .waitSeconds(shotSeconds - FEED_DELAY_SECONDS);
    }

    /** The travel speed limit, lowered on a curve so the sideways acceleration stays under CURVE_ACCEL. */
    private static VelConstraint curveSpeed(VelConstraint travelSpeed) {
        return (robotPose, path, s) -> {
            Vector2dDual<Arclength> position = path.get(s, 3).position;
            double curvature = Math.hypot(position.x.get(2), position.y.get(2));
            double curveLimit = curvature > 1e-9 ? Math.sqrt(CURVE_ACCEL / curvature) : Double.POSITIVE_INFINITY;
            return Math.min(travelSpeed.maxRobotVel(robotPose, path, s), curveLimit);
        };
    }

    private static VelConstraint underHiveSpeed(VelConstraint travelSpeed) {
        VelConstraint curveSpeed = curveSpeed(travelSpeed);
        return (robotPose, path, s) -> Math.min(UNDER_HIVE_MAX_SPEED, curveSpeed.maxRobotVel(robotPose, path, s));
    }

    /** Runs one of the two actions, picked when it is reached. */
    private static Action choose(BooleanSupplier condition, Action ifTrue, Action ifFalse) {
        return new Action() {
            private Action chosen;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (chosen == null) {
                    chosen = condition.getAsBoolean() ? ifTrue : ifFalse;
                }
                return chosen.run(packet);
            }
        };
    }

    /**
     * Waits until the hive has tipped: the Limelight has seen the tags of the CELL the turret aims at for
     * confirmSeconds (0: the first time it sees one). It then runs ifTipped. If that has not happened by the time only untilSecondsLeft are
     * left in AUTO, it runs ifNot. It always looks for at least TIP_CHECK_MIN_SECONDS, and does not give up while
     * it is seeing the tags. The robot holds its balls meanwhile, and the turret and flywheel keep tracking
     * (runActions).
     */
    private Action waitForHiveTip(double untilSecondsLeft, double confirmSeconds, Action ifTipped, Action ifNot) {
        return new Action() {
            private Action chosen;
            private ElapsedTime clock;
            private double visibleSince = Double.NaN;
            private double lastSeen = Double.NEGATIVE_INFINITY;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (chosen != null) {
                    return chosen.run(packet);
                }
                if (clock == null) {
                    clock = new ElapsedTime();
                }
                double now = clock.seconds();
                if (aimedCellTagInView()) {
                    // Start counting again if the tags were out of view for more than a brief dropout.
                    if (Double.isNaN(visibleSince) || now - lastSeen > TIP_TAG_DROPOUT_SECONDS) {
                        visibleSince = now;
                    }
                    lastSeen = now;
                }
                boolean inView = now - lastSeen <= TIP_TAG_DROPOUT_SECONDS;
                double seenFor = inView ? lastSeen - visibleSince : 0.0;
                boolean tipped = inView && seenFor >= confirmSeconds;
                if (tipped) {
                    chosen = ifTipped;
                    telemetry.addData("Hive tip", "TIPPED after %.1f s", now);
                } else if (inView) {
                    telemetry.addData("Hive tip", "tags seen for %.1f of %.1f s", seenFor, confirmSeconds);
                } else if (now >= TIP_CHECK_MIN_SECONDS && secondsLeft() <= untilSecondsLeft) {
                    chosen = ifNot;
                    telemetry.addData("Hive tip", "NOT TIPPED, %.1f s left", secondsLeft());
                } else {
                    telemetry.addData("Hive tip", "waiting for the tags, %.1f s", now);
                }
                return true;
            }
        };
    }

    private boolean aimedCellTagInView() {
        LLResult frame = getFreshLimelightResult();
        if (frame == null || !frame.isValid()) {
            return false;
        }
        for (FiducialResult tag : frame.getFiducialResults()) {
            if (isAimedCellTag(tag.getFiducialId())) {
                return true;
            }
        }
        return false;
    }

    /** A Red field point, turned 180 degrees about the field center for Blue. */
    protected final Vector2d point(double redX, double redY) {
        return autoAlliance() == Alliance.RED ? new Vector2d(redX, redY) : new Vector2d(-redX, -redY);
    }

    /** A Red heading or tangent, turned 180 degrees for Blue to match point(). */
    protected final double angle(double redRadians) {
        return autoAlliance() == Alliance.RED ? redRadians : redRadians + Math.PI;
    }
}

package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.InstantFunction;
import com.acmerobotics.roadrunner.MinMax;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.Vector2dDual;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import java.util.function.Consumer;

/**
 * Route for three successful tips. Coordinates are in inches, written for Red and
 * turned 180 degrees about the field center for Blue.
 * Preload, push the teammate taking its balls, then drive to (-60, -36.5), turn 180 and shoot. First
 * flower, and back to (-60, -36.5) to turn 180 and shoot, second flower, and the last shot from (42, -40). Then the garden's
 * balls with the time left. There is no park: it does not fit in 30 s. The robot never shoots backward after the preload.
 * Red runs the intake, gate and flower ramp along the way; Blue is a drive-only
 * rehearsal, so for Blue those steps do nothing.
 *
 * Clearances below are for 18 x 18 in robots, measured from the manual (Section 9): the red hive frame's leg is at
 * y = -24.73 for x = -19.5 to 19.5, flowers stick out about 6.5 in from the wall at x = 24 (red wall) and y = -24
 * (back wall), and the teammate starts against the red wall 1 in from the loading zone (edge at x = -24.3).
 */
public abstract class ThreeTipAutoOpMode extends AllianceAutoOpMode {
    private static final PoseVelocity2d STOPPED = new PoseVelocity2d(new Vector2d(0, 0), 0);
    // How long the robot stays at each flower, intaking.
    private static final double RED_FLOWER_WAIT_SECONDS = 1.2;
    // The shots after the preload, from the gate opening: the two at the far spot, and the last one. The preload has
    // its own timing.
    private static final double RED_FAR_SHOT_SECONDS = 1.0;
    private static final double RED_LAST_SHOT_SECONDS = 1.3;
    private static final double BLUE_SHOT_WAIT_SECONDS = 1.0;
    // Shooting sequence: the gate opens, and the intake starts this much later to feed the balls to the flywheel,
    // as in the preload.
    private static final double FEED_DELAY_SECONDS = 0.2;
    // Intake spots. The second flower's (red wall) is the 3 Tip (COC) auto's, which works on the robot. The robot goes the
    // last 9 in into it straight and no faster than SECOND_FLOWER_SPEED (in/s).
    private static final double FIRST_FLOWER_X = -57;
    private static final double FIRST_FLOWER_Y = -24;
    private static final double SECOND_FLOWER_X = 23, SECOND_FLOWER_Y = -55;
    private static final double SECOND_FLOWER_SPEED = 18.0;
    // The far shooting spot, for the partner's balls and the first flower's. The robot turns 180 here, right before each
    // shot, to face the audience (+X), toward the hive. On paper an 18 in robot's corners touch the back wall (0.7 in)
    // and the back-wall flower (about 2 in) in that turn; the user chose the spot from testing. (-58, -38.5) clears both.
    private static final double FAR_SHOT_X = -60, FAR_SHOT_Y = -36.5;
    // After the first shot there, the robot drives out to here before turning back to face the first flower.
    private static final double FLOWER_TURN_X = -48, FLOWER_TURN_Y = -32;
    // The turns, in rad/s and rad/s²: faster than the drive's default turn, which takes 2 s.
    private static final double SPIN_MAX_SPEED = 5.0, SPIN_ACCEL = 10.0;
    // The crossing to the second flower is straight up to here, then curves right into it.
    private static final double CROSSING_END_X = 0, CROSSING_END_Y = -40;
    private static final double LAST_SHOT_X = 42, LAST_SHOT_Y = -40;
    // The garden spot of the 3 Tip (COC) auto, tuned on the robot there.
    private static final double GARDEN_X = 51, GARDEN_Y = -60, GARDEN_INTAKE_SECONDS = 1.5;
    // The robot has turned to face the garden by here, before it gets close: turning later, its back right corner hit it.
    private static final double GARDEN_TURNED_X = 42, GARDEN_TURNED_Y = -51;
    private static final double FINAL_APPROACH_IN = 4.0;
    // The first move runs straight from the start (61, -38) toward (-2, -59.3). That is on the line to (-7, -61),
    // where the push used to end: aiming at y = -61 from here would graze the red-wall flower.
    private static final double START_X = 61, START_Y = -38, PUSH_END_X = -2, PUSH_LINE_END_Y = -59.3;
    // Past the red-wall flower the robot curves off that line to its left (-Y) for the partner's balls, this far by the
    // push end. Going left sooner would hit the flower: the curve starts where the robot's back is past it.
    private static final double PARTNER_LEFT_IN = 2.0, PUSH_END_Y = PUSH_LINE_END_Y - PARTNER_LEFT_IN;
    private static final double PAST_FLOWER_X = 10;
    // Backed 4 in off the teammate after the push.
    private static final double BACKOFF_X = PUSH_END_X + 4;
    // From PAST_FLOWER_X on, 6 in before the robot touches the teammate, who moves about 5.7 in.
    private static final double PUSH_SPEED_IN_PER_SEC = 20.0;
    // Finishing the push: done once the robot is this close to the push end (or past it). If it can't get there
    // within the time limit it gives up and goes on, so a stuck push can't stop the rest of the auto.
    private static final double PUSH_DONE_TOLERANCE_IN = 0.75;
    private static final double PUSH_FINISH_MAX_SECONDS = 0.5;
    // The drive needs about 0.1 power just to start moving (kS / 12 V), so never push with less than this.
    private static final double PUSH_FINISH_MIN_POWER = 0.15;
    private static final double PUSH_FINISH_MAX_POWER = 0.5;
    // MecanumDrive.PARAMS.lateralGain is 0, so Road Runner never corrects sideways error, and every strafe ends
    // wherever the motors happened to put it. This route strafes a lot near the hive, so while it runs, sideways
    // error gets the same correction as forward error (axialGain = 4). Restored when the auto ends.
    private static final double LATERAL_GAIN = 4.0;
    // Speed limit in a curve: speed² / radius, the sideways acceleration, stays under this (in/s²). The Red route
    // brakes at up to 60 in/s² on straights.
    private static final double CORNER_ACCEL = 60.0;

    private String pushResult = "push not finished";

    protected final Pose2d startPose() {
        return new Pose2d(point(START_X, START_Y), autoAlliance() == Alliance.RED ? Math.PI : 0.0);
    }

    @Override
    protected final void runAuto() {
        Pose2d start = startPose();
        Action path = buildPath(start);
        if (waitForAutoStart(start)) {
            followPath(path, this::runActions);
        }
    }

    protected final void followPath(Action path, Consumer<Action> runner) {
        double tunedLateralGain = MecanumDrive.PARAMS.lateralGain;
        MecanumDrive.PARAMS.lateralGain = LATERAL_GAIN;
        ElapsedTime clock = new ElapsedTime();
        try {
            runner.accept(path);
        } finally {
            MecanumDrive.PARAMS.lateralGain = tunedLateralGain;
            drive.setDrivePowers(STOPPED);
            drive.updatePoseEstimate();
            saveAutoEndPoseForTeleOp(getClass().getSimpleName());
            telemetry.addData("Path elapsed (s)", "%.2f", clock.seconds());
            telemetry.addData("Push", pushResult);
            telemetry.update();
        }
    }

    /** Straight travel between stops. The backoff and moving turn use the drive's tuned profile. */
    protected TrajectoryActionBuilder travelBuilder(Pose2d start) {
        return drive.actionBuilder(start);
    }

    /** False for Blue, a drive-only rehearsal with no hardware set up: its intake, gate and ramp steps do nothing. */
    protected boolean runsMechanisms() {
        return false;
    }

    protected TrajectoryActionBuilder addPreload(TrajectoryActionBuilder path) {
        return path.waitSeconds(3.0);
    }

    protected final Action buildPath(Pose2d start) {
        TrajectoryActionBuilder path = travelBuilder(start);
        Pose2d pushEnd = new Pose2d(point(PUSH_END_X, PUSH_END_Y), start.heading);
        double awayFromHive = angle(-Math.PI / 2);
        boolean red = autoAlliance() == Alliance.RED;
        double farShotSeconds = red ? RED_FAR_SHOT_SECONDS : BLUE_SHOT_WAIT_SECONDS;
        double lastShotSeconds = red ? RED_LAST_SHOT_SECONDS : BLUE_SHOT_WAIT_SECONDS;
        double flowerWaitSeconds = red ? RED_FLOWER_WAIT_SECONDS : 2.0;
        // Match the original braking rate close to a wall, flower or hive leg.
        AccelConstraint travelAccel = path.getBaseAccelConstraint();
        AccelConstraint approach = (pose, leg, s) -> {
            MinMax travel = travelAccel.minMaxProfileAccel(pose, leg, s);
            if (leg.length() - s > FINAL_APPROACH_IN) {
                return travel;
            }
            double braking = drive.defaultAccelConstraint.minMaxProfileAccel(pose, leg, s).min;
            return new MinMax(braking, travel.max);
        };
        // The moves that turn use the 3 Tip (COC) auto's speed limits, slowed further where the curve is tight.
        TrajectoryActionBuilder cocLimits = autoActionBuilder(start);
        VelConstraint turnSpeed = curveSpeed(cocLimits.getBaseVelConstraint());
        AccelConstraint turnAccel = cocLimits.getBaseAccelConstraint();
        Vector2d farShot = point(FAR_SHOT_X, FAR_SHOT_Y);
        TurnConstraints spin = new TurnConstraints(SPIN_MAX_SPEED, -SPIN_ACCEL, SPIN_ACCEL);
        path = addPreload(path)
                // Straight past the red-wall flower, still facing the hive's way (1.4 in from the flower), then curve left to
                // (-2, -61.3), slower, pushing the teammate into the loading zone, with the intake taking balls from the
                // partner (it stays on from the preload).
                .strafeToConstantHeading(pointOnPushLine(PAST_FLOWER_X))
                .splineToConstantHeading(pushEnd.position, angle(Math.PI), new TranslationalVelConstraint(PUSH_SPEED_IN_PER_SEC),
                        drive.defaultAccelConstraint)
                .stopAndAdd(finishPush(pushEnd))
                // Done with the partner: the intake stops for the drive to the shooting spot.
                .stopAndAdd(mechanism(() -> intakeMotor.setPower(0.0)))
                // Back 4 in off the teammate, then strafe right, 4 in clear of it. This corner stays sharp.
                .strafeToConstantHeading(point(BACKOFF_X, PUSH_END_Y), drive.defaultVelConstraint, drive.defaultAccelConstraint)
                .strafeToConstantHeading(point(BACKOFF_X, FAR_SHOT_Y - 6), null, approach)
                // Round the corner onto the lane, then forward to the far shooting spot. There the 180, stopped, clockwise,
                // so the intake side faces the hive. (All 180s go round by +Y, so the turret never has to swing through
                // its travel limit.)
                .splineToConstantHeading(point(BACKOFF_X - 6, FAR_SHOT_Y), angle(Math.PI), turnSpeed, approach)
                .strafeToConstantHeading(farShot, null, approach)
                .turn(-Math.PI, spin);
        // Shoot the partner's balls (the second set).
        path = shoot(path, farShotSeconds)
                // Out to where there is room, the ramp coming down, turn 180 to face the flower, then curve into it with
                // the intake on.
                .afterTime(0.0, mechanism(() -> flowerRampServo.setPosition(FLOWER_RAMP_DOWN)))
                .setTangent(angle(Math.toRadians(-8)))
                .splineToConstantHeading(point(FLOWER_TURN_X, FLOWER_TURN_Y), angle(Math.toRadians(60)), turnSpeed, turnAccel)
                .turn(Math.PI, spin)
                .stopAndAdd(mechanism(() -> intakeMotor.setPower(1.0)))
                .setTangent(angle(Math.toRadians(120)))
                .splineToConstantHeading(point(FIRST_FLOWER_X, FIRST_FLOWER_Y), angle(Math.PI), turnSpeed, approach)
                .waitSeconds(flowerWaitSeconds)
                .stopAndAdd(mechanism(() -> intakeMotor.setPower(0.0)))
                // Back out of the flower and round to the far shooting spot, then the 180 there to face the hive. The ramp
                // comes up on the way.
                .afterTime(0.0, mechanism(() -> flowerRampServo.setPosition(FLOWER_RAMP_UP)))
                .setTangent(angle(0.0))
                .splineToConstantHeading(point(FLOWER_TURN_X, FLOWER_TURN_Y), angle(Math.toRadians(-100)), turnSpeed, turnAccel)
                .splineToConstantHeading(farShot, angle(Math.toRadians(172)), turnSpeed, turnAccel)
                .turn(-Math.PI, spin);
        // Shoot the first flower's balls.
        path = shoot(path, farShotSeconds)
                // Across the field, driving forward between the hive frame and the teammate, the ramp coming down from the
                // start. Then curve right, and straight into the second flower: the turn is over 9 in before it, and the
                // last part is slow. The intake is on from the start of the curve.
                .afterTime(0.0, mechanism(() -> flowerRampServo.setPosition(FLOWER_RAMP_DOWN)))
                .strafeToConstantHeading(point(CROSSING_END_X, CROSSING_END_Y), turnSpeed, turnAccel)
                .afterDisp(0.0, mechanism(() -> intakeMotor.setPower(1.0)))
                .splineToSplineHeading(new Pose2d(point(SECOND_FLOWER_X, SECOND_FLOWER_Y + 9), awayFromHive), awayFromHive,
                        turnSpeed, turnAccel)
                .strafeToConstantHeading(point(SECOND_FLOWER_X, SECOND_FLOWER_Y),
                        new TranslationalVelConstraint(SECOND_FLOWER_SPEED), approach)
                .waitSeconds(flowerWaitSeconds)
                .stopAndAdd(mechanism(() -> intakeMotor.setPower(0.0)))
                // Back out and curve to the last shooting spot, turning clockwise to face the hive. The ramp comes up.
                .afterTime(0.0, mechanism(() -> flowerRampServo.setPosition(FLOWER_RAMP_UP)))
                .setTangent(angle(Math.PI / 2))
                .splineToLinearHeading(new Pose2d(point(LAST_SHOT_X, LAST_SHOT_Y), angle(Math.PI)), angle(0.0),
                        turnSpeed, turnAccel);
        // With the time left, into the garden, turning right on the way to face it, to take its balls into TeleOp. AUTO can
        // end at any point in this. No park. (The 1 degree makes the turn go by +Y, like the 180s.)
        return shoot(path, lastShotSeconds)
                .stopAndAdd(mechanism(() -> intakeMotor.setPower(1.0)))
                .setTangent(angle(Math.toRadians(-100)))
                .splineToLinearHeading(new Pose2d(point(GARDEN_TURNED_X, GARDEN_TURNED_Y), angle(Math.toRadians(1))),
                        angle(Math.toRadians(-90)), turnSpeed, turnAccel)
                .endTrajectory()
                .setTangent(angle(Math.toRadians(-70)))
                .splineToConstantHeading(point(GARDEN_X, GARDEN_Y), angle(Math.toRadians(-10)), turnSpeed, turnAccel)
                .waitSeconds(GARDEN_INTAKE_SECONDS)
                .build();
    }

    /**
     * One shot: the gate opens, FEED_DELAY_SECONDS later the intake feeds the balls, and after `seconds` in all the
     * intake stops and the gate closes.
     */
    private TrajectoryActionBuilder shoot(TrajectoryActionBuilder path, double seconds) {
        return path
                .stopAndAdd(mechanism(() -> setGateOpen(true)))
                .waitSeconds(FEED_DELAY_SECONDS)
                .stopAndAdd(mechanism(() -> intakeMotor.setPower(1.0)))
                .waitSeconds(seconds - FEED_DELAY_SECONDS)
                .stopAndAdd(mechanism(() -> {
                    intakeMotor.setPower(0.0);
                    setGateOpen(false);
                }));
    }

    /** The speed limit, lowered on a curve so the sideways acceleration stays under CORNER_ACCEL. */
    private static VelConstraint curveSpeed(VelConstraint limit) {
        return (robotPose, leg, s) -> {
            Vector2dDual<Arclength> position = leg.get(s, 3).position;
            double curvature = Math.hypot(position.x.get(2), position.y.get(2));
            double curveLimit = curvature > 1e-9 ? Math.sqrt(CORNER_ACCEL / curvature) : Double.POSITIVE_INFINITY;
            return Math.min(limit.maxRobotVel(robotPose, leg, s), curveLimit);
        };
    }

    /** An intake, gate or ramp step, which does nothing when this auto runs no mechanisms (Blue). */
    private InstantFunction mechanism(InstantFunction step) {
        return runsMechanisms() ? step : () -> { };
    }

    /** The point on the straight line from the start to the push end where our center's Red x is redX. */
    private Vector2d pointOnPushLine(double redX) {
        double t = (START_X - redX) / (START_X - PUSH_END_X);
        return point(START_X + t * (PUSH_END_X - START_X), START_Y + t * (PUSH_LINE_END_Y - START_Y));
    }

    /**
     * Finishes the push by odometry. Pushing slows the robot, so it can stop short of the push end when the
     * trajectory runs out of time. This drives forward until the robot reaches or passes the push end. Small
     * sideways and heading errors don't hold it up; the next trajectory corrects them. After
     * PUSH_FINISH_MAX_SECONDS it gives up and lets the auto go on.
     */
    private Action finishPush(Pose2d target) {
        return new Action() {
            private ElapsedTime timer;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (timer == null) {
                    timer = new ElapsedTime();
                }
                drive.updatePoseEstimate();
                // In the robot's frame: x is how far the push end still is ahead of the robot.
                Pose2d error = target.minusExp(drive.localizer.getPose());
                double ahead = error.position.x;
                double angle = error.heading.log();
                PinpointLocalizer pinpoint = (PinpointLocalizer) drive.localizer;
                boolean odometryOk = pinpoint.driver.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                        && Double.isFinite(ahead) && Double.isFinite(error.position.y) && Double.isFinite(angle);

                if (odometryOk && ahead <= PUSH_DONE_TOLERANCE_IN) {
                    pushResult = String.format("reached the push end in %.2f s", timer.seconds());
                    drive.setDrivePowers(STOPPED);
                    return false;
                }
                if (timer.seconds() >= PUSH_FINISH_MAX_SECONDS) {
                    pushResult = odometryOk
                            ? String.format("gave up %.1f in short of the push end", ahead)
                            : "gave up: Pinpoint not ready";
                    drive.setDrivePowers(STOPPED);
                    return false;
                }
                if (!odometryOk) {
                    drive.setDrivePowers(STOPPED);
                    return true;
                }
                double forward = Range.clip(PUSH_FINISH_MIN_POWER + 0.08 * ahead,
                        PUSH_FINISH_MIN_POWER, PUSH_FINISH_MAX_POWER);
                double left = Range.clip(0.1 * error.position.y, -0.2, 0.2);
                double turn = Range.clip(1.5 * angle, -0.2, 0.2);
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, left), turn));
                packet.put("Push distance remaining (in)", ahead);
                return true;
            }
        };
    }

    private Vector2d point(double redX, double redY) {
        return autoAlliance() == Alliance.RED ? new Vector2d(redX, redY) : new Vector2d(-redX, -redY);
    }

    /** A Red heading or tangent, turned 180 degrees for Blue to match point(). */
    private double angle(double redRadians) {
        return autoAlliance() == Alliance.RED ? redRadians : redRadians + Math.PI;
    }
}

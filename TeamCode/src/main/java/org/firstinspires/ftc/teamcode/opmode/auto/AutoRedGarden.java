package org.firstinspires.ftc.teamcode.opmode.auto;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Auto Red Garden", group = "Auto")
public class AutoRedGarden extends AllianceAutoOpMode {

    @Override
    protected int hivePipeline() {
        return PIPE_RED_HIVE;
    }

    private static final double CLOCKWISE_QUARTER_TURN = -Math.PI / 2.0;
    private static final Pose2d START_POSE = new Pose2d(60, -14, CLOCKWISE_QUARTER_TURN);

    private static final Vector2d FIRST_FLOWER_PICKUP = new Vector2d(22, -63);
    private static final Vector2d FIRST_FLOWER_EXIT = new Vector2d(22, -50);

    private static final Vector2d SECOND_FLOWER_PICKUP = new Vector2d(-62, -29);
    private static final Vector2d SECOND_SHOT_APPROACH = new Vector2d(-45, -45);
    private static final Vector2d SECOND_FLOWER_STAGING = new Vector2d(-45, -25);
    private static final Vector2d SECOND_SHOT_POSITION = new Vector2d(-55, -25);
    private static final Vector2d SECOND_FLOWER_RAMP_POS = new Vector2d(-39, -25);
    private static final Vector2d PARK_POSITION = new Vector2d(-40, -64);

    private static final double FIRST_TURRET_DEGREES = -80.0;
    private static final double SECOND_TURRET_DEGREES = -170.0;
    private static final double SCAN_MIN_DEGREES = -150.0;
    private static final double SCAN_MAX_DEGREES = -100.0;

    private static final double PRELOAD_RPM = 1800.0;
    private static final double SECOND_SHOT_RPM = 1750.0;
    private static final double FLOWER_SHOT_RPM = 1750.0;

    private static final int WATCHED_TAG_MIN = 34;
    private static final int WATCHED_TAG_MAX = 37;
    private static final double TAG_CONFIRM_SECONDS = 0.4;
    private static final double TAG_DROPOUT_SECONDS = 0.25;
    private static final double MAX_SCAN_SECONDS = 3.5;

    private static final double SPIN_UP_SECONDS = 3.0;
    private static final double FLOWER_INTAKE_SECONDS = 1.5;
    private static final double FINAL_SHOT_SECONDS = 5.0;

    private static final double PARK_MAX_WHEEL_SPEED = 80.0;
    private static final ProfileAccelConstraint PARK_ACCEL = new ProfileAccelConstraint(-60.0, 80.0);

    private boolean hiveFlipped = false;

    private Action tippedHiveRoute;
    private Action notTippedHiveRoute;

    @Override
    protected void runAuto() {
        hiveFlipped = false;

        tippedHiveRoute = buildTippedHiveRoute();
        notTippedHiveRoute = buildNotTippedHiveRoute();

        Action auto = new SequentialAction(
                buildPreload(),
                buildFirstFlowerDrive(),
                new HiveScanOnceAction(),
                new PostScanBranchAction()
        );

        if (!waitForAutoStart(START_POSE)) {
            return;
        }
        runActions(auto);
    }

    private Action buildPreload() {
        return addShot(
                autoActionBuilder(START_POSE)
                        .stopAndAdd(() -> {
                            setTurretPositionDegrees(FIRST_TURRET_DEGREES);
                            setShooterRpm(PRELOAD_RPM);
                        })
                        .waitSeconds(SPIN_UP_SECONDS),
                true,
                3.0
        ).build();
    }

    private Action buildFirstFlowerDrive() {
        return autoActionBuilder(START_POSE)
                .stopAndAdd(() -> {
                    flowerRampServo.setPosition(FLOWER_RAMP_DOWN);
                    setShooterRpm(SECOND_SHOT_RPM);
                })
                .strafeToConstantHeading(new Vector2d(FIRST_FLOWER_PICKUP.x, -45))
                .stopAndAdd(() -> {
                    setTurretPositionDegrees(SCAN_MIN_DEGREES);
                    setGateOpen(false);
                    intakeMotor.setPower(1.0);
                })
                .strafeToConstantHeading(FIRST_FLOWER_PICKUP)
                .build();
    }

    private class HiveScanAction implements Action {
        private final ElapsedTime scanTimer = new ElapsedTime();
        private final ElapsedTime seenTimer = new ElapsedTime();
        private final ElapsedTime lastSeenTimer = new ElapsedTime();
        private boolean initialized = false;
        private boolean seeingTag = false;
        private double sweepPhase = 0.0;
        private double lastLoopTime = 0.0;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                scanTimer.reset();
                seenTimer.reset();
                lastSeenTimer.reset();
                lastLoopTime = 0.0;
                initialized = true;
            }

            double elapsed = scanTimer.seconds();
            double dt = elapsed - lastLoopTime;
            lastLoopTime = elapsed;

            LLResult frame = getFreshLimelightResult();
            if (hasWatchedTag(frame)) {
                if (!seeingTag) {
                    seenTimer.reset();
                    seeingTag = true;
                }
                lastSeenTimer.reset();
            } else if (seeingTag && lastSeenTimer.seconds() > TAG_DROPOUT_SECONDS) {
                seeingTag = false;
            }

            if (!seeingTag) {
                sweepPhase += dt;
                double t = 0.5 * (1.0 - Math.cos(sweepPhase * Math.PI / 0.6));
                setTurretPositionDegrees(SCAN_MIN_DEGREES + t * (SCAN_MAX_DEGREES - SCAN_MIN_DEGREES));
            }

            if (seeingTag && seenTimer.seconds() >= TAG_CONFIRM_SECONDS) {
                hiveFlipped = true;
            }

            if (elapsed >= FLOWER_INTAKE_SECONDS && (hiveFlipped || elapsed >= MAX_SCAN_SECONDS)) {
                intakeMotor.setPower(0.0);
                return false;
            }
            return true;
        }

        @Override
        public void preview(@NonNull Canvas fieldOverlay) {
        }
    }

    private class HiveScanOnceAction implements Action {
        private final ElapsedTime scanTimer = new ElapsedTime();
        private final ElapsedTime seenTimer = new ElapsedTime();
        private final ElapsedTime lastSeenTimer = new ElapsedTime();
        private boolean initialized = false;
        private boolean seeingTag = false;
        private double sweepPhase = 0.0;
        private double lastLoopTime = 0.0;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                scanTimer.reset();
                seenTimer.reset();
                lastSeenTimer.reset();
                lastLoopTime = 0.0;
                initialized = true;
            }

            double elapsed = scanTimer.seconds();
            double dt = elapsed - lastLoopTime;
            lastLoopTime = elapsed;
            hiveFlipped = true;

            LLResult frame = getFreshLimelightResult();
            if (hasWatchedTag(frame)) {
                if (!seeingTag) {
                    seenTimer.reset();
                    seeingTag = true;
                }
                lastSeenTimer.reset();
            } else if (seeingTag && lastSeenTimer.seconds() > TAG_DROPOUT_SECONDS) {
                seeingTag = false;
            }

            if (seeingTag && seenTimer.seconds() >= TAG_CONFIRM_SECONDS) {
                hiveFlipped = false;
            }

            if (elapsed >= FLOWER_INTAKE_SECONDS && (hiveFlipped || elapsed >= MAX_SCAN_SECONDS)) {
                intakeMotor.setPower(0.0);
                return false;
            }
            return true;
        }

        @Override
        public void preview(@NonNull Canvas fieldOverlay) {
        }
    }

    private static boolean hasWatchedTag(LLResult frame) {
        if (frame != null && frame.isValid()) {
            for (FiducialResult tag : frame.getFiducialResults()) {
                int id = tag.getFiducialId();
                if (id >= WATCHED_TAG_MIN && id <= WATCHED_TAG_MAX) {
                    return true;
                }
            }
        }
        return false;
    }

    private class PostScanBranchAction implements Action {
        private Action selectedBranch = null;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (selectedBranch == null) {
                selectedBranch = hiveFlipped ? tippedHiveRoute : notTippedHiveRoute;
            }
            return selectedBranch.run(packet);
        }

        @Override
        public void preview(@NonNull Canvas fieldOverlay) {
            if (tippedHiveRoute != null) {
                tippedHiveRoute.preview(fieldOverlay);
            }
        }
    }

    private Action buildTippedHiveRoute() {
        TrajectoryActionBuilder toSecondShot = autoActionBuilder(
                new Pose2d(FIRST_FLOWER_PICKUP, CLOCKWISE_QUARTER_TURN))
                .stopAndAdd(() -> setTurretPositionDegrees(0.0))
                .strafeToConstantHeading(FIRST_FLOWER_EXIT)
                .stopAndAdd(() -> flowerRampServo.setPosition(FLOWER_RAMP_UP))
                .turn(CLOCKWISE_QUARTER_TURN)
                .strafeToConstantHeading(SECOND_SHOT_APPROACH)
                .stopAndAdd(() -> setTurretPositionDegrees(SECOND_TURRET_DEGREES))
                .strafeToConstantHeading(SECOND_FLOWER_STAGING)
                .strafeToConstantHeading(SECOND_SHOT_POSITION);

        return addShot(toSecondShot, true)
                .stopAndAdd(() -> setShooterRpm(FLOWER_SHOT_RPM))
                .strafeToConstantHeading(SECOND_FLOWER_RAMP_POS)
                .stopAndAdd(() -> flowerRampServo.setPosition(FLOWER_RAMP_DOWN))
                .strafeToConstantHeading(SECOND_FLOWER_PICKUP)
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
                .strafeToConstantHeading(PARK_POSITION,
                        drive.kinematics.new WheelVelConstraint(PARK_MAX_WHEEL_SPEED), PARK_ACCEL)
                .afterTime(0.0, returnTurretToMagnet())
                .afterTime(1.5, () -> flowerRampServo.setPosition(FLOWER_RAMP_UP))
                .build();
    }

    private Action buildNotTippedHiveRoute() {
        TrajectoryActionBuilder returnToStartAndShoot = autoActionBuilder(
                new Pose2d(FIRST_FLOWER_PICKUP, CLOCKWISE_QUARTER_TURN))
                .stopAndAdd(() -> {
                    flowerRampServo.setPosition(FLOWER_RAMP_UP);
                    setTurretPositionDegrees(FIRST_TURRET_DEGREES);
                    setShooterRpm(PRELOAD_RPM);
                })
                .strafeToConstantHeading(FIRST_FLOWER_EXIT)
                .strafeToConstantHeading(new Vector2d(FIRST_FLOWER_PICKUP.x, -45))
                .strafeToConstantHeading(START_POSE.position);

        return addShot(returnToStartAndShoot, true)
                .stopAndAdd(() -> {
                    setShooterRpm(0.0);
                    transferMotor.setPower(0.0);
                    intakeMotor.setPower(0.0);
                    setGateOpen(false);
                })
                .strafeToConstantHeading(new Vector2d(FIRST_FLOWER_PICKUP.x, -45))
                .strafeToConstantHeading(SECOND_SHOT_APPROACH)
                .strafeToConstantHeading(PARK_POSITION,
                        drive.kinematics.new WheelVelConstraint(PARK_MAX_WHEEL_SPEED), PARK_ACCEL)
                .afterTime(0.0, returnTurretToMagnet())
                .build();
    }
}
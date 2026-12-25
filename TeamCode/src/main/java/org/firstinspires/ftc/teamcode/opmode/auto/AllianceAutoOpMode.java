package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.opmode.InitOpMode;
import org.firstinspires.ftc.teamcode.subsystem.DistanceShooterSpeed;

import java.util.Arrays;
import java.util.function.IntPredicate;

abstract class AllianceAutoOpMode extends InitOpMode {
    private static final double MAX_WHEEL_SPEED = 60.0; // inches per second
    private static final ProfileAccelConstraint DRIVE_ACCEL = new ProfileAccelConstraint(-40.0, 55.0);
    private static final PoseVelocity2d STOPPED = new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
    private static final double FEED_SECONDS = 3.0;
    // The watched tags must stay in view this long to count as seen.
    private static final double TAG_CONFIRM_SECONDS = 1.5;
    // A tag dropping out of view for less than this (a blurry frame) does not restart the count.
    private static final double TAG_DROPOUT_SECONDS = 0.25;
    private static final double MAX_FRAME_GAP_SECONDS = 0.2;
    private static final int PICKUP_CYCLES = 3;
    private static final double TURRET_RETURN_TIMEOUT_SECONDS = 2.0;
    protected static final double FLOWER_RAMP_UP = 0.5;
    protected static final double FLOWER_RAMP_DOWN = 0.0;
    // Both routes used this preload speed before they had a camera distance.
    private static final double PRELOAD_FALLBACK_RPM = 1750.0;
    // Autos only: the flywheel's target speed stays in this range (shooter shaft RPM) the whole time it runs, whatever
    // the distance or holdShooterRpm() asks for, so it never has far to change. TeleOp has no such limits.
    private static final double AUTO_MIN_RPM = 1500.0;
    private static final double AUTO_MAX_RPM = 1800.0;
    private final DistanceShooterSpeed distanceSpeed = new DistanceShooterSpeed();
    private boolean trackingHive;
    // NaN: the flywheel speed follows the hive distance. Otherwise the flywheel holds this RPM (holdShooterRpm()).
    private double heldShooterRpm = Double.NaN;

    // While the auto runs, its pose is saved for TeleOp this often, so TeleOp gets the last pose however the
    // auto ends: finished, stopped early, or cut off when AUTO time runs out.
    private static final double POSE_SAVE_INTERVAL_SECONDS = 0.1;

    // Set once the odometry is set to the start pose, so the pose is worth keeping for TeleOp.
    private boolean startPoseSet;
    private final ElapsedTime sincePoseSaved = new ElapsedTime();

    protected enum HiveStatus {
        TAG_VISIBLE, TAG_MISSING, UNKNOWN
    }

    @Override
    public void runOpMode() {
        // An earlier auto's end pose is out of date now, even if this auto never starts.
        clearAutoEndPose();
        initialize();
        try {
            drive.setDrivePowers(STOPPED);
            intakeMotor.setPower(0.0);
            initializeTurret();
            startHiveLimelight(autoAlliance());
            runAuto();
        } finally {
            // One last save: TeleOp starts its odometry from where this auto ended.
            savePoseForTeleOp();
            try {
                drive.setDrivePowers(STOPPED);
                stopScoringMechanisms();
            } finally {
                stopTurretAndLimelight();
                // TeleOp keeps this zero, even if the turret did not stop exactly on the magnet.
                saveTurretZeroForTeleOp();
            }
        }
    }

    protected abstract void runAuto();

    protected abstract Alliance autoAlliance();

    protected boolean waitForAutoStart(Pose2d startPose) {
        telemetry.addData("Start pose", "(%.0f, %.0f) at %.0f deg", startPose.position.x,
                startPose.position.y, Math.toDegrees(startPose.heading.toDouble())).setRetained(true);
        waitForTurretZeroAtMagnet();
        if (!opModeIsActive()) {
            return false;
        }
        if (!isTurretHomed() || shooterMotor == null) {
            telemetry.addLine(!isTurretHomed()
                    ? "Place the turret at the magnet during INIT, then restart the OpMode"
                    : "Configure shooterMotor before running this OpMode");
            telemetry.update();
            return false;
        }

        drive.updatePoseEstimate();
        drive.localizer.setPose(startPose);
        startPoseSet = true;
        // From here on TeleOp has a pose, even if the auto is stopped right away.
        savePoseForTeleOp();
        return true;
    }

    protected TrajectoryActionBuilder autoActionBuilder(Pose2d startPose) {
        return drive.actionBuilder(startPose, new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MAX_WHEEL_SPEED),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel))), DRIVE_ACCEL);
    }

    protected void runActions(Action action) {
        trackingHive = true;
        Actions.runBlocking(packet -> {
            if (!opModeIsActive()) {
                return false;
            }
            trackPoseForTeleOp();
            // A drive action updates the pose while moving. During waits, trackPoseForTeleOp refreshes it.
            boolean running = action.run(packet);
            if (trackingHive) {
                updateHiveTracking();
            }
            return running;
        });
    }

    private void updateHiveTracking() {
        updateTurretMagnetRezero();
        updateTurretOdometryAim(drive.localizer.getPose());
        updateHiveDistance();
        // Odometry checks the camera distance, so one bad frame cannot change the speed.
        distanceSpeed.update(getHiveDistanceMeters(), getOdometryHiveDistanceMeters());
        boolean held = Double.isFinite(heldShooterRpm);
        double wantedRpm = held ? heldShooterRpm : distanceSpeed.getRpm(PRELOAD_FALLBACK_RPM);
        shooter.setTargetRpm(Range.clip(wantedRpm, AUTO_MIN_RPM, AUTO_MAX_RPM));
        shooter.update();

        String source = distanceSpeed.isTagVisible() ? "tag" :
                distanceSpeed.hasDistance() ? "last tag" : "preload fallback";
        if (held) {
            // What the distance would give, to compare with the held speed.
            source = distanceSpeed.hasDistance()
                    ? String.format("held; distance table says %.0f (%s)", distanceSpeed.getRpm(0.0), source)
                    : "held; no tag distance yet";
        }
        telemetry.addData("Shooter target / actual RPM", "%.0f / %.0f (%s)",
                shooter.getTargetRpm(), shooter.getRpm(), source);
        telemetry.update();
    }

    /**
     * Call every auto loop. Every POSE_SAVE_INTERVAL_SECONDS it reads the odometry and saves the pose for
     * TeleOp. Does nothing before the start pose is set.
     */
    private void trackPoseForTeleOp() {
        if (startPoseSet && sincePoseSaved.seconds() >= POSE_SAVE_INTERVAL_SECONDS) {
            drive.updatePoseEstimate();
            savePoseForTeleOp();
        }
    }

    /** Saves the latest pose for TeleOp, if the start pose was set. Does not read the hardware. */
    private void savePoseForTeleOp() {
        if (startPoseSet) {
            saveAutoEndPoseForTeleOp(getClass().getSimpleName());
            sincePoseSaved.reset();
        }
    }

    protected TrajectoryActionBuilder addPickupCycles(TrajectoryActionBuilder path, Vector2d pickup,
                                                    Vector2d otherEnd) {
        for (int i = 0; i < PICKUP_CYCLES; i++) {
            path = path.endTrajectory()
                    .strafeToConstantHeading(otherEnd)
                    .endTrajectory()
                    .strafeToConstantHeading(pickup);
        }
        return path;
    }

    protected TrajectoryActionBuilder addShot(TrajectoryActionBuilder path, boolean closeGateAfter) {
        return addShot(path, closeGateAfter, FEED_SECONDS);
    }

    protected TrajectoryActionBuilder addShot(TrajectoryActionBuilder path, boolean closeGateAfter,
                                             double feedSeconds) {
        return feedThroughOpenGate(path.stopAndAdd(() -> setGateOpen(true)), closeGateAfter, feedSeconds);
    }

    protected TrajectoryActionBuilder feedThroughOpenGate(TrajectoryActionBuilder path, boolean closeGateAfter,
                                                          double feedSeconds) {
        return path.stopAndAdd(() -> {
                    transferMotor.setPower(1.0);
                    intakeMotor.setPower(1.0);
                })
                .waitSeconds(feedSeconds)
                .stopAndAdd(() -> {
                    intakeMotor.setPower(0.0);
                    transferMotor.setPower(0.0);
                    if (closeGateAfter) {
                        setGateOpen(false);
                    }
                });
    }

    /**
     * Watches for up to durationSeconds and returns TAG_VISIBLE as soon as a matching tag has stayed in view
     * for TAG_CONFIRM_SECONDS. Otherwise returns TAG_MISSING if the camera was working but never confirmed
     * a tag, or UNKNOWN if there were no recent Limelight frames.
     */
    protected HiveStatus observeHive(double durationSeconds, IntPredicate matchesTag) {
        ElapsedTime timer = new ElapsedTime();
        double lastTimestamp = Double.NaN;
        double lastFrameSeconds = Double.NEGATIVE_INFINITY;
        double lastSeenSeconds = Double.NEGATIVE_INFINITY;
        double visibleSince = Double.NaN;
        while (opModeIsActive() && timer.seconds() < durationSeconds) {
            LLResult frame = getFreshLimelightResult();
            double now = timer.seconds();
            double timestamp = frame == null ? 0.0 : frame.getTimestamp();
            if (Double.isFinite(timestamp) && timestamp > 0.0 && timestamp != lastTimestamp) {
                if (hasMatchingTag(frame, matchesTag)) {
                    // Start counting again if the tag was out of view for more than a brief dropout.
                    if (Double.isNaN(visibleSince) || now - lastSeenSeconds > TAG_DROPOUT_SECONDS) {
                        visibleSince = now;
                    }
                    lastSeenSeconds = now;
                }
                lastTimestamp = timestamp;
                lastFrameSeconds = now;
            }
            boolean inView = now - lastSeenSeconds <= TAG_DROPOUT_SECONDS;
            double seenFor = inView ? lastSeenSeconds - visibleSince : 0.0;
            // Stop waiting as soon as the tag has stayed in view long enough.
            if (inView && seenFor >= TAG_CONFIRM_SECONDS) {
                return HiveStatus.TAG_VISIBLE;
            }

            telemetry.addData("Hive check", "%.1f of %.0f s", now, durationSeconds);
            if (now - lastFrameSeconds > MAX_FRAME_GAP_SECONDS) {
                telemetry.addData("Watched tags", "no Limelight frames");
            } else if (inView) {
                telemetry.addData("Watched tags", "SEEN for %.1f of %.1f s", seenFor, TAG_CONFIRM_SECONDS);
            } else {
                telemetry.addData("Watched tags", "not in view");
            }
            telemetry.update();
            shooter.update();
            trackPoseForTeleOp();
            sleep(10);
        }

        if (!opModeIsActive() || timer.seconds() - lastFrameSeconds > MAX_FRAME_GAP_SECONDS) {
            return HiveStatus.UNKNOWN;
        }
        return HiveStatus.TAG_MISSING;
    }

    private static boolean hasMatchingTag(LLResult frame, IntPredicate matchesTag) {
        if (frame.isValid()) {
            for (FiducialResult tag : frame.getFiducialResults()) {
                if (matchesTag.test(tag.getFiducialId())) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Turns the turret back to its magnet and re-zeroes it there, so TeleOp starts zeroed.
     * Runs alongside a drive with afterTime(0.0, returnTurretToMagnet()).
     */
    protected Action returnTurretToMagnet() {
        return new Action() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean started;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    started = true;
                    timer.reset();
                    startTurretReturnToMagnet();
                }
                // Keep running until it is done, but never hold up the auto for long.
                return !updateTurretReturnToMagnet() && timer.seconds() < TURRET_RETURN_TIMEOUT_SECONDS;
            }
        };
    }

    protected void setGateOpen(boolean open) {
        stopperServo.setPosition(open ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
        lightRight.setPosition(open ? INDICATOR_GREEN_POSITION : INDICATOR_RED_POSITION);
    }

    /** Brings the gate all the way up for a flower intake (STOPPER_FLOWER_POSITION). */
    protected void setGateForFlower() {
        stopperServo.setPosition(STOPPER_FLOWER_POSITION);
        lightRight.setPosition(INDICATOR_RED_POSITION);
    }

    /**
     * From now on the flywheel holds rpm (shooter shaft RPM) instead of following the hive distance, so it does
     * not change speed on the way to a shooting spot whose speed is known. NaN goes back to the distance.
     */
    protected void holdShooterRpm(double rpm) {
        heldShooterRpm = rpm;
    }

    protected void finishHiveTracking() {
        trackingHive = false;
        shooter.stop();
        stopTurretMotor();
    }

    protected void stopScoringMechanisms() {
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        shooter.stop();
        flowerRampServo.setPosition(FLOWER_RAMP_UP);
        setGateOpen(false);
    }
}

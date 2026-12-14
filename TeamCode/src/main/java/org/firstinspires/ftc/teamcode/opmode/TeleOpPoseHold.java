package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

final class TeleOpPoseHold {
    static final PoseVelocity2d STOPPED = new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);

    private static final long SETTLE_TIME_NS = 500_000_000L;
    // Feedback gains produce normalized motor commands from inches, radians, and their rates.
    private static final double AXIAL_POSITION_GAIN = 0.14;
    private static final double LATERAL_POSITION_GAIN = 0.18;
    private static final double HEADING_GAIN = 2.8;
    private static final double AXIAL_VELOCITY_GAIN = 0.014;
    private static final double LATERAL_VELOCITY_GAIN = 0.018;
    private static final double TURN_VELOCITY_GAIN = 0.15;
    private static final double POSITION_TOLERANCE_IN = 0.75;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final double MAX_WHEEL_POWER = 1.0;

    private boolean settling;
    private long settleStartNanos;
    private Pose2d targetPose;

    void reset() {
        settling = false;
        targetPose = null;
    }

    boolean isSettling() {
        return settling;
    }

    boolean isHolding() {
        return targetPose != null;
    }

    PoseVelocity2d update(long nowNanos, Pose2d pose, PoseVelocity2d velocity) {
        if (!Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                || !Double.isFinite(pose.heading.log())
                || !Double.isFinite(velocity.linearVel.x) || !Double.isFinite(velocity.linearVel.y)
                || !Double.isFinite(velocity.angVel)) {
            reset();
            return STOPPED;
        }

        if (targetPose == null) {
            if (!settling) {
                settleStartNanos = nowNanos;
                settling = true;
            }
            if (nowNanos - settleStartNanos >= SETTLE_TIME_NS) {
                // Save where the robot ended up after braking.
                targetPose = pose;
                settling = false;
            }
            return STOPPED;
        }

        // Express the fixed target in the current robot frame for mecanum drive.
        Pose2d error = targetPose.minusExp(pose);
        double headingError = error.heading.log();
        double axial = 0.0;
        double lateral = 0.0;
        double turn = 0.0;
        if (error.position.norm() > POSITION_TOLERANCE_IN) {
            axial = AXIAL_POSITION_GAIN * error.position.x - AXIAL_VELOCITY_GAIN * velocity.linearVel.x;
            lateral = LATERAL_POSITION_GAIN * error.position.y - LATERAL_VELOCITY_GAIN * velocity.linearVel.y;
        }
        if (Math.abs(headingError) > HEADING_TOLERANCE_RAD) {
            turn = HEADING_GAIN * headingError - TURN_VELOCITY_GAIN * velocity.angVel;
        }

        // A wheel can receive all three components. Scale them together to cap every wheel.
        double powerSum = Math.abs(axial) + Math.abs(lateral) + Math.abs(turn);
        if (!Double.isFinite(powerSum)) {
            reset();
            return STOPPED;
        }
        double scale = MAX_WHEEL_POWER / Math.max(MAX_WHEEL_POWER, powerSum);
        return new PoseVelocity2d(new Vector2d(axial * scale, lateral * scale), turn * scale);
    }
}

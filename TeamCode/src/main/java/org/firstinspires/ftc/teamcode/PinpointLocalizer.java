package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Config
public final class PinpointLocalizer implements Localizer {
    public static class Params {
        public double parYTicks = 0.0; // y position of the parallel encoder (in tick units)
        public double perpXTicks = 0.0; // x position of the perpendicular encoder (in tick units)
    }

    public static Params PARAMS = new Params();

    public final GoBildaPinpointDriver driver;
    public final GoBildaPinpointDriver.EncoderDirection initialParDirection, initialPerpDirection;

    private Pose2d txWorldPinpoint;
    private Pose2d txPinpointRobot = new Pose2d(0, 0, 0);

    private static final PoseVelocity2d STOPPED = new PoseVelocity2d(new Vector2d(0, 0), 0);
    private final boolean matchMode;
    private boolean configured = true;
    private Pose2d pendingAnchor;
    public boolean valid;
    public String status = "Awaiting Pinpoint";

    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose) {
        this(hardwareMap, inPerTick, initialPose, false);
    }

    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose,
                             boolean match) {
        matchMode = match;
        driver = match ? hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint")
                : hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        initialParDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        initialPerpDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        txWorldPinpoint = initialPose;
        pendingAnchor = match ? initialPose : null;
        if (driver == null) {
            status = "Pinpoint missing";
            return;
        }
        try {
            configure(inPerTick);
            if (!match) driver.resetPosAndIMU(); // Includes IMU calibration.
        } catch (RuntimeException e) {
            if (!match) throw e;
            status = "Pinpoint configuration failed";
            configured = false;
        }
    }

    private void configure(double inPerTick) {
        double mmPerTick = inPerTick * 25.4;
        driver.setEncoderResolution(1 / mmPerTick, DistanceUnit.MM);
        driver.setOffsets(mmPerTick * PARAMS.parYTicks, mmPerTick * PARAMS.perpXTicks, DistanceUnit.MM);

        driver.setEncoderDirections(initialParDirection, initialPerpDirection);
    }

    @Override
    public void setPose(Pose2d pose) {
        if (valid || !matchMode) {
            txWorldPinpoint = pose.times(txPinpointRobot.inverse());
            pendingAnchor = null;
        } else {
            pendingAnchor = pose;
        }
    }

    public Pose2d fieldFromPinpoint() {
        return txWorldPinpoint;
    }

    public Pose2d rawPose() {
        return txPinpointRobot;
    }

    /** Continue the same free-running hardware frame, including motion between OpModes. */
    public void resumeFrame(Pose2d fieldFromPinpoint) {
        txWorldPinpoint = fieldFromPinpoint;
        pendingAnchor = null;
    }

    @Override
    public Pose2d getPose() {
        return pendingAnchor != null ? pendingAnchor : txWorldPinpoint.times(txPinpointRobot);
    }

    @Override
    public PoseVelocity2d update() {
        valid = false;
        if (driver == null || !configured) return STOPPED;
        try {
            driver.update();
            GoBildaPinpointDriver.DeviceStatus state = driver.getDeviceStatus();
            if (state != GoBildaPinpointDriver.DeviceStatus.READY) {
                status = String.valueOf(state);
                return STOPPED;
            }
            double x = driver.getPosX(DistanceUnit.INCH), y = driver.getPosY(DistanceUnit.INCH);
            double h = driver.getHeading(UnnormalizedAngleUnit.RADIANS);
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)) {
                status = "Invalid Pinpoint sample";
                return STOPPED;
            }
            txPinpointRobot = new Pose2d(x, y, h);
            valid = true;
            status = "READY";
            if (pendingAnchor != null) setPose(pendingAnchor);
            Vector2d v = new Vector2d(driver.getVelX(DistanceUnit.INCH), driver.getVelY(DistanceUnit.INCH));
            double omega = driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            return new PoseVelocity2d(Rotation2d.fromDouble(-h).times(v), omega);
        } catch (RuntimeException e) {
            if (!matchMode) throw e;
            valid = false;
            status = "Pinpoint read failed";
            return STOPPED;
        }
    }
}

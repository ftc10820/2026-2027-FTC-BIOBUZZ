package org.firstinspires.ftc.teamcode.opmode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto Red Loading", group = "Auto")
public class AutoRedLoading extends RedAutoOpMode {
    // Red Loading starts opposite the audience and faces the hive along +X.
    private static final Pose2d START_POSE = new Pose2d(-61, -10, 0.0);
    private static final Vector2d FLOWER_PICKUP = new Vector2d(-55, -24);
    private static final double HIVE_CHECK_SECONDS = 10.0;
    private static final double START_RPM = 1800.0;
    private static final double CROSS_FIELD_RPM = 1700.0;
    private static final double CLOCKWISE_HALF_TURN = -Math.PI;
    private static final double FLOWER_TURRET_DEGREES = 180.0;

    @Override
    protected void runAuto() {
        Action uprightRoute = buildUprightRoute();
        if (!waitForAutoStart(START_POSE)) {
            return;
        }

        setShooterRpm(START_RPM);
        // The opposite-audience red cell uses tags 30–33.
        HiveStatus hive = observeHive(HIVE_CHECK_SECONDS, id -> id >= 30 && id <= 33);
        if (!opModeIsActive()) {
            return;
        }
        if (hive == HiveStatus.TAG_VISIBLE) {
            telemetry.addLine("Red Loading: starting-side hive tags visible. Running the route.");
            telemetry.update();
            runActions(uprightRoute);
            return;
        }

        telemetry.addLine("Red Loading: starting-side hive tags unavailable. Holding at start.");
        telemetry.update();
    }

    private Action buildUprightRoute() {
        TrajectoryActionBuilder acrossField = autoActionBuilder(START_POSE)
                .stopAndAdd(() -> setShooterRpm(CROSS_FIELD_RPM))
                .strafeToConstantHeading(new Vector2d(55, -10))
                .turn(CLOCKWISE_HALF_TURN);

        TrajectoryActionBuilder pickup = addShot(acrossField, false)
                .strafeToConstantHeading(new Vector2d(-40, -10))
                .stopAndAdd(() -> {
                    flowerRampServo.setPosition(FLOWER_RAMP_DOWN);
                    setTurretPositionDegrees(FLOWER_TURRET_DEGREES);
                })
                .strafeToConstantHeading(new Vector2d(-40, -24))
                .stopAndAdd(() -> intakeMotor.setPower(1.0))
                .strafeToConstantHeading(FLOWER_PICKUP);

        return addPickupCycles(pickup, FLOWER_PICKUP, new Vector2d(-56, -24))
                .endTrajectory()
                .strafeToConstantHeading(new Vector2d(-50, -24))
                .stopAndAdd(this::stopScoringMechanisms)
                .strafeToConstantHeading(new Vector2d(-50, -55))
                .build();
    }
}

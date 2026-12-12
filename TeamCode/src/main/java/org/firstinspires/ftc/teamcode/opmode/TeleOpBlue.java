/* Copyright (c) 2021 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystem.DistanceShooterSpeed;

// Drive loop copied from the FTC SDK sample BasicOmniOpMode_Linear.
// Uses our shared hardware initialization and adds intake, shooter, transfer, and flower ramp controls.
@TeleOp(name="TeleOp Blue", group="FTC10820")
public class TeleOpBlue extends InitOpMode {
    private final DistanceShooterSpeed distanceSpeed = new DistanceShooterSpeed();

    @Override
    public void runOpMode() {
        initialize();
        try {
            initializeTurret();
            // The Limelight only measures the hive tag distance for the auto shooter speed. Odometry aims
            // the turret.
            startLimelight(PIPE_BLUE_HIVE);
            // Odometry starts from where the auto ended, or from the default start pose if no auto ran.
            initializeTeleOpOdometry(Alliance.BLUE);
            runDriverControls();
        } finally {
            stopTurretAndLimelight();
        }
    }

    private void runDriverControls() {
        boolean shooterRunning = false;
        double shooterRpm = SHOOTER_START_RPM;
        // Auto speed picks the RPM from the hive tag distance and battery; G2 X switches to manual.
        boolean autoSpeed = true;
        boolean xWasPressed = false;
        // G2 B switches the turret between odometry aiming (the default) and manual aiming.
        boolean bWasPressed = false;
        // Manual speed only: the D-pad sets this RPM.
        double manualRpm = SHOOTER_START_RPM;
        boolean dpadUpWasPressed = false;
        boolean dpadDownWasPressed = false;
        boolean stopperOpen = false;
        boolean yWasPressed = false;
        boolean gamepad1XWasPressed = false;
        boolean rightBumperWasPressed = false;
        boolean flowerRampAtPositionHalf = true;
        boolean leftBumperWasPressed = false;

        // Keep the turret zero from auto, so aiming works even if the turret is not on the magnet.
        // The magnet still re-zeroes it, during INIT or whenever the turret passes it.
        useTurretZeroFromAuto();
        // INIT: also shows the odometry start pose: the auto's final pose, or the default if there is none.
        waitForTurretZeroAtMagnet();
        waitForStart();
        if (isStopRequested()) {
            return;
        }
        startTeleOpOdometry();

        int opModeCtr = 0 ;
        while (opModeIsActive()) {
            try {
                double max;
                opModeCtr++ ;
                //telemetry.clearAll();
                //telemetry.addData("Testing OpMode loop", "Counter " + opModeCtr);
                //telemetry.update();

                // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
                double axial = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
                // Road Runner uses positive left strafe and counterclockwise rotation.
                double lateral = -gamepad1.left_stick_x;
                double yaw = -gamepad1.right_stick_x;
                axial = Math.pow(axial,3);
                lateral = Math.pow(lateral,3);
                yaw = Math.pow(yaw,3);

                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(
                        Double.isFinite(axial) ? axial : 0.0,
                        Double.isFinite(lateral) ? lateral : 0.0),
                        Double.isFinite(yaw) ? yaw : 0.0));

                // Hold left trigger to reverse or right trigger to run forward; reverse has priority.
                if (gamepad1.left_trigger > 0.0)
                    intakeMotor.setPower(-1.0);
                else if (gamepad1.right_trigger > 0.0)
                    intakeMotor.setPower(1.0);
                else
                    intakeMotor.setPower(0.0);

                // Toggle the shooter and transfer together once per right-bumper press.
                boolean rightBumperPressed = gamepad1.right_bumper;
                if (rightBumperPressed && !rightBumperWasPressed) {
                    shooterRunning = !shooterRunning;
                }

                rightBumperWasPressed = rightBumperPressed;

                telemetry.clearAll();
                // Top of the screen: the speed the shooter is set to shoot at. Filled in below.
                Telemetry.Item intendedSpeedLine = telemetry.addData("SHOOTER RPM intended / actual", "");

                // Controller 2 B switches the turret between odometry aiming and manual aiming.
                boolean bPressed = gamepad2.b;
                if (bPressed && !bWasPressed) {
                    setTurretAutoTracking(!isTurretAutoTracking());
                }
                bWasPressed = bPressed;
                telemetry.addData("Turret aim (G2 B)", isTurretAutoTracking()
                        ? "AUTO: odometry aiming" : "MANUAL: G2 left stick");

                // Where the robot is on the field, for aiming the turret.
                drive.updatePoseEstimate();
                // G1 D-pad right/left: the robot is on a reset spot, so set the odometry to it.
                updateOdometryResetButtons();
                // Any time the turret passes the magnet, that becomes the new zero.
                updateTurretMagnetRezero();
                // Aim at our hive's CELL on the robot's half of the field (its up position). Odometry does the
                // aiming; the Limelight fine-tunes it from the CELL's middle tags.
                updateTurretOdometryAim(drive.localizer.getPose());
                updateTurretManualAim(gamepad2.left_stick_x);
                // Backup if the turret was not zeroed: G2 left stick turns it until it reaches the magnet.
                updateTurretManualBackup(gamepad2.left_stick_x);
                // Read the hive tag distance first so this loop's distance sets this loop's shooter speed.
                updateHiveDistance();

                // Controller 2 X switches between auto speed and manual speed once per press.
                boolean xPressed = gamepad2.x;
                if (xPressed && !xWasPressed) {
                    if (autoSpeed) {
                        // Manual starts from the speed auto was using, so the flywheel does not jump.
                        manualRpm = shooterRpm;
                    }
                    autoSpeed = !autoSpeed;
                }
                xWasPressed = xPressed;

                // Manual speed only: controller 2 D-pad changes the RPM by 50 once per press.
                // In auto speed the D-pad does nothing.
                boolean dpadUpPressed = gamepad2.dpad_up;
                boolean dpadDownPressed = gamepad2.dpad_down;
                if (!autoSpeed) {
                    if (dpadUpPressed && !dpadUpWasPressed) {
                        manualRpm += SHOOTER_RPM_STEP;
                    }
                    if (dpadDownPressed && !dpadDownWasPressed) {
                        manualRpm = Math.max(SHOOTER_MIN_RPM, manualRpm - SHOOTER_RPM_STEP);
                    }
                }
                dpadUpWasPressed = dpadUpPressed;
                dpadDownWasPressed = dpadDownPressed;

                distanceSpeed.update(getHiveDistanceMeters(), shooter.getBatteryVoltage());
                shooterRpm = autoSpeed
                        ? Math.max(SHOOTER_MIN_RPM, distanceSpeed.getRpm(SHOOTER_START_RPM))
                        : manualRpm;

                transferMotor.setPower(shooterRunning ? 1.0 : 0.0);
                // The custom PIDF must run every loop to hold and recover flywheel speed.
                shooter.setTargetRpm(shooterRunning ? shooterRpm : 0.0);
                shooter.update();
                intendedSpeedLine.setValue("%.0f / %.0f %s", shooterRpm, shooter.getRpm(),
                        !shooterRunning ? "(shooter off)" : shooter.isReady() ? "READY" : "spinning up");

                // Toggle the gate (stopper) once per press of gamepad 2 Y or gamepad 1 X, independently of the
                // shooter. Both buttons switch the same gate, so either driver can open or close it.
                boolean yPressed = gamepad2.y;
                boolean gamepad1XPressed = gamepad1.x;
                if ((yPressed && !yWasPressed) || (gamepad1XPressed && !gamepad1XWasPressed)) {
                    stopperOpen = !stopperOpen;
                    stopperServo.setPosition(stopperOpen
                            ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
                    lightRight.setPosition(stopperOpen
                            ? INDICATOR_GREEN_POSITION : INDICATOR_RED_POSITION);
                }
                yWasPressed = yPressed;
                gamepad1XWasPressed = gamepad1XPressed;

                // Toggle once per left-bumper press, even when the button is held down.
                boolean leftBumperPressed = gamepad1.left_bumper;
                if (leftBumperPressed && !leftBumperWasPressed) {
                    flowerRampAtPositionHalf = !flowerRampAtPositionHalf;
                    flowerRampServo.setPosition(flowerRampAtPositionHalf ? 0.5 : 0.0);
                }
                leftBumperWasPressed = leftBumperPressed;

                addShooterTelemetry(shooterRunning, shooterRpm, autoSpeed);
                telemetry.update();
            } catch (Exception e) {
                stopTurretMotor();
                handleExpection(e);
            }
        }

        drive.leftFront.setPower(0.0);
        drive.rightFront.setPower(0.0);
        drive.leftBack.setPower(0.0);
        drive.rightBack.setPower(0.0);
        intakeMotor.setPower(0.0);
        stopperServo.setPosition(STOPPER_CLOSED_POSITION);
        transferMotor.setPower(0.0);
        shooter.stop();
    }

    private void addShooterTelemetry(boolean shooterRunning, double shooterRpm, boolean autoSpeed) {
        telemetry.addData("Shooter / transfer", shooterRunning ? "On" : "Off");
        if (!autoSpeed) {
            telemetry.addData("Shooter speed (G2 X)", "MANUAL: D-pad changes RPM");
        } else if (!distanceSpeed.hasDistance()) {
            telemetry.addData("Shooter speed (G2 X)", "AUTO: no hive tag yet, using %.0f", SHOOTER_START_RPM);
        } else {
            telemetry.addData("Shooter speed (G2 X)", "AUTO from %.2f m%s%s", distanceSpeed.getDistanceMeters(),
                    distanceSpeed.isTagVisible() ? "" : " (tag lost, holding)",
                    distanceSpeed.isOutsideMeasured() ? " ESTIMATED RPM (not measured)" : "");
            telemetry.addData("Auto RPM: table + battery", "%.0f %+.0f (%.1f V)",
                    distanceSpeed.getTableRpm(), distanceSpeed.getBatteryCorrectionRpm(),
                    distanceSpeed.getVoltage());
        }
        telemetry.addData("Shooter commanded (flywheel RPM)", "%.0f",
                shooterRunning ? shooterRpm : 0.0);
        telemetry.addData("G2 shooter D-pad", "up=%s down=%s",
                gamepad2.dpad_up, gamepad2.dpad_down);
        if (shooter.isConnected()) {
            telemetry.addData("Shooter RPM", "%.0f", shooter.getRpm());
            telemetry.addData("Shooter ready", shooter.isReady() ? "YES" : "no");
            telemetry.addData("Shooter power / battery", "%.2f / %.1f V",
                    shooter.getPower(), shooter.getBatteryVoltage());
            telemetry.addData("Loop time (ms)", "%.0f", shooter.getLoopMs());
        } else {
            telemetry.addData("Shooter RPM", "Unavailable");
        }
    }
}

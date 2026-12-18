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

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystem.DistanceShooterSpeed;

// Uses shared drivetrain controls and adds intake, shooter, transfer, and flower ramp controls.
@TeleOp(name="TeleOp Blue", group="FTC10820")
public class TeleOpBlue extends InitOpMode {
    private final DistanceShooterSpeed distanceSpeed = new DistanceShooterSpeed();

    @Override
    public void runOpMode() {
        initialize();
        try {
            initializeTurret();
            // The Limelight tracks the AprilTag cluster and measures distance for auto shooter speed.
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
        // Auto speed picks the RPM from the hive tag distance. G2 X switches to manual.
        boolean autoSpeed = true;
        boolean xWasPressed = false;
        // G2 B switches the turret between odometry aiming (the default) and manual aiming.
        boolean bWasPressed = false;
        // G2 A turns aiming while moving on and off (on by default).
        boolean aWasPressed = false;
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

                telemetry.clearAll();
                // Top of the screen: the shooter's set speed and its actual speed, on one line. Filled in below.
                Telemetry.Item intendedSpeedLine = telemetry.addData("SHOOTER RPM intended / actual", "");
                updateTeleOpDrive();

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

                // Controller 2 B switches the turret between automatic and manual aiming.
                boolean bPressed = gamepad2.b;
                if (bPressed && !bWasPressed) {
                    setTurretAutoTracking(!isTurretAutoTracking());
                }
                bWasPressed = bPressed;

                // Controller 2 A turns aiming while moving (the turret lead and the RPM that goes with it) on
                // and off. Off, the turret and the RPM work as they do with the robot stopped.
                boolean aPressed = gamepad2.a;
                if (aPressed && !aWasPressed) {
                    setMovingShotEnabled(!isMovingShotEnabled());
                }
                aWasPressed = aPressed;

                // Any time the turret passes the magnet, that becomes the new zero.
                updateTurretMagnetRezero();
                // Aim at the selected CELL's opening. The Limelight corrects the aim with the CELL's AprilTags.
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

                // While moving, the RPM follows the distance the shot really covers (getShotDistanceMeters()).
                distanceSpeed.update(getShotDistanceMeters());
                shooterRpm = autoSpeed
                        ? Math.max(SHOOTER_MIN_RPM, distanceSpeed.getRpm(SHOOTER_START_RPM))
                        : manualRpm;

                transferMotor.setPower(shooterRunning ? 1.0 : 0.0);
                // The custom PIDF must run every loop to hold and recover flywheel speed.
                shooter.setTargetRpm(shooterRunning ? shooterRpm : 0.0);
                shooter.update();
                updateShootReadyLight();
                if (shooter.isConnected()) {
                    intendedSpeedLine.setValue("%.0f / %.0f %s", shooterRpm, shooter.getRpm(),
                            !shooterRunning ? "(shooter off)" : shooter.isReady() ? "READY" : "spinning up");
                } else {
                    intendedSpeedLine.setValue("%.0f / Unavailable (no shooter motor)", shooterRpm);
                }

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

                telemetry.update();
            } catch (Exception e) {
                lightLeft.setPosition(INDICATOR_RED_POSITION);
                stopTurretMotor();
                handleExpection(e);
            }
        }

        stopTeleOpDrive();
        intakeMotor.setPower(0.0);
        stopperServo.setPosition(STOPPER_CLOSED_POSITION);
        transferMotor.setPower(0.0);
        shooter.stop();
    }
}

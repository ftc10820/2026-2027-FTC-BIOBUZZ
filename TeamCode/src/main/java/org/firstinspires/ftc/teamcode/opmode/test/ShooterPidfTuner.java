package org.firstinspires.ftc.teamcode.opmode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.opmode.InitOpMode;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;

/**
 * Tunes the Shooter PIDF. Open FTC Dashboard (192.168.43.1:8080/dash), graph
 * "target RPM", "measured RPM" and "power", and edit the "Shooter" values live.
 *
 * Gamepad 1:
 *   A            shooter on / off
 *   B            switch between RPM_A and RPM_B (step test)
 *   X            open-loop mode on / off (fixed power, for kS and kV)
 *   D-pad up/dn  open-loop power +/- 0.05;  D-pad right/left  +/- 0.01
 *   Right bumper hold to feed balls (gate open, transfer and intake on)
 */
@Config
@TeleOp(name = "Shooter PIDF Tuner", group = "FTC10820")
public class ShooterPidfTuner extends InitOpMode {
    public static double RPM_A = 1800.0;
    public static double RPM_B = 2200.0;
    public static double OPEN_LOOP_POWER = 0.6;

    @Override
    public void runOpMode() {
        initialize();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        boolean running = false;
        boolean useRpmB = false;
        boolean openLoop = false;
        boolean aWas = false, bWas = false, xWas = false;
        boolean upWas = false, downWas = false, rightWas = false, leftWas = false;

        ElapsedTime eventTimer = new ElapsedTime();
        boolean timing = false;
        boolean timingBallDip = false;
        boolean wasReady = false;
        double lastTarget = 0.0;
        double lowestRpm = 0.0;
        double lastSpinUpMs = Double.NaN;
        double lastRecoveryMs = Double.NaN;
        double lastDipRpm = Double.NaN;

        telemetry.addLine("A: on/off  B: RPM_A/RPM_B  X: open loop  RB: feed");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a && !aWas) running = !running;
            if (gamepad1.b && !bWas) useRpmB = !useRpmB;
            if (gamepad1.x && !xWas) openLoop = !openLoop;
            if (gamepad1.dpad_up && !upWas) OPEN_LOOP_POWER += 0.05;
            if (gamepad1.dpad_down && !downWas) OPEN_LOOP_POWER -= 0.05;
            if (gamepad1.dpad_right && !rightWas) OPEN_LOOP_POWER += 0.01;
            if (gamepad1.dpad_left && !leftWas) OPEN_LOOP_POWER -= 0.01;
            OPEN_LOOP_POWER = Range.clip(OPEN_LOOP_POWER, 0.0, 1.0);
            aWas = gamepad1.a;
            bWas = gamepad1.b;
            xWas = gamepad1.x;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;
            rightWas = gamepad1.dpad_right;
            leftWas = gamepad1.dpad_left;

            if (running && openLoop) {
                shooter.runOpenLoop(OPEN_LOOP_POWER);
            } else {
                shooter.setTargetRpm(running ? (useRpmB ? RPM_B : RPM_A) : 0.0);
            }
            shooter.update();

            boolean feeding = gamepad1.right_bumper;
            stopperServo.setPosition(feeding ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
            transferMotor.setPower(feeding ? 1.0 : 0.0);
            intakeMotor.setPower(feeding ? 1.0 : 0.0);

            // Time spin-ups (target changed) and ball recoveries (ready, then knocked out of tolerance).
            double target = shooter.getTargetRpm();
            double rpm = shooter.getRpm();
            boolean ready = shooter.isReady();
            if (target != lastTarget) {
                timing = target > 0.0;
                timingBallDip = false;
                eventTimer.reset();
                lastTarget = target;
            } else if (wasReady && !ready && target > 0.0) {
                timing = true;
                timingBallDip = true;
                lowestRpm = rpm;
                eventTimer.reset();
            }
            if (timing) {
                lowestRpm = Math.min(lowestRpm, rpm);
                if (ready) {
                    if (timingBallDip) {
                        lastRecoveryMs = eventTimer.milliseconds();
                        lastDipRpm = target - lowestRpm;
                    } else {
                        lastSpinUpMs = eventTimer.milliseconds();
                    }
                    timing = false;
                }
            }
            wasReady = ready;

            // Numbers sent with addData(caption, number) can be graphed in FTC Dashboard.
            telemetry.addData("mode", !running ? "OFF" : openLoop ? "OPEN LOOP" : "PIDF");
            telemetry.addData("target RPM", target);
            telemetry.addData("measured RPM", rpm);
            telemetry.addData("error RPM", target > 0.0 ? target - rpm : 0.0);
            telemetry.addData("power", shooter.getPower());
            telemetry.addData("full power", shooter.isFullPower());
            telemetry.addData("ready", ready);
            telemetry.addData("battery V", shooter.getBatteryVoltage());
            telemetry.addData("loop ms", shooter.getLoopMs());
            telemetry.addData("last spin-up to ready (ms)", lastSpinUpMs);
            telemetry.addData("last ball recovery to ready (ms)", lastRecoveryMs);
            telemetry.addData("last ball dip (RPM)", lastDipRpm);
            if (shooterMotor != null) {
                // Raw encoder: the position should count up steadily while the flywheel spins.
                telemetry.addData("encoder position (ticks)", shooterMotor.getCurrentPosition());
                telemetry.addData("encoder velocity (ticks/s)", shooterMotor.getVelocity());
            } else {
                telemetry.addLine("shooterMotor is NOT configured");
            }
            if (openLoop) {
                telemetry.addData("open-loop power", OPEN_LOOP_POWER);
                if (!running) {
                    telemetry.addData("suggested KV", "press A to start the shooter");
                } else if (rpm < -100.0) {
                    telemetry.addData("suggested KV", "measured RPM is NEGATIVE: direction is reversed");
                } else if (rpm <= 100.0) {
                    telemetry.addData("suggested KV", "flywheel not measured spinning (RPM <= 100)");
                } else {
                    // From power = (kS + kV * rpm) * 12 / battery, once the speed has settled.
                    double suggestedKv = (OPEN_LOOP_POWER * shooter.getBatteryVoltage()
                            / Shooter.NOMINAL_VOLTAGE - Shooter.KS) / rpm;
                    telemetry.addData("suggested KV (after settling)", "%.7f", suggestedKv);
                }
            }
            telemetry.update();
        }

        shooter.stop();
        transferMotor.setPower(0.0);
        intakeMotor.setPower(0.0);
        stopperServo.setPosition(STOPPER_CLOSED_POSITION);
    }
}

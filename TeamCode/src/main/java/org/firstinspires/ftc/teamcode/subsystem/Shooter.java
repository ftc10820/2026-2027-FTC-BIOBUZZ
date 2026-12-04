package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel velocity controller that runs on the robot controller instead of the hub.
 *
 * Output = feedforward (kS + kV * target, scaled for battery voltage)
 *        + PID on the RPM error,
 * except that the motor runs at full power whenever the flywheel is far below target,
 * which gives the fastest possible spin-up and recovery after each ball.
 *
 * Call update() exactly once per OpMode loop. Every value below is in flywheel RPM and
 * motor power (-1 to 1), and can be changed live from FTC Dashboard under "Shooter".
 */
@Config
public class Shooter {
    // 28 motor encoder ticks per motor turn * 2 motor turns per flywheel turn.
    public static double TICKS_PER_FLYWHEEL_REV = 56.0;

    // Feedforward, measured with the Shooter PIDF Tuner in open-loop mode.
    public static double KS = 0.09;           // power needed just to start the flywheel turning
    public static double KV = 0.00041;        // power per flywheel RPM (measured at 0.6, 0.8 and 1.0 power)

    // Feedback on the RPM error (target - measured).
    public static double KP = 0.002;          // power per RPM of error
    public static double KI = 0.0;            // power per (RPM * second) of accumulated error
    public static double KD = 0.0;            // power per (RPM / second) of error change
    public static double I_ZONE_RPM = 75.0;   // the integral only builds up this close to the target
    public static double I_MAX_POWER = 0.1;   // most power the integral term may add or remove

    // Run at full power while the flywheel is more than this far below target.
    public static double FULL_POWER_BELOW_RPM = 100.0;
    // Lowest power while running. 0 lets the flywheel coast down when it is above target.
    public static double MIN_POWER = 0.0;

    // The shooter counts as ready after staying this close to the target for this long.
    public static double READY_TOLERANCE_RPM = 40.0;
    public static double READY_TIME_MS = 60.0;

    public static double NOMINAL_VOLTAGE = 12.0;
    public static double VOLTAGE_REFRESH_MS = 100.0;

    private final DcMotorEx motor;
    private final VoltageSensor voltageSensor;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime inToleranceTimer = new ElapsedTime();

    private double targetRpm;
    private double openLoopPower = Double.NaN;
    private double measuredRpm;
    private double power;
    private double lastPowerSent = Double.NaN;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private double integral;
    private double lastError;
    private boolean hasLastError;
    private boolean inTolerance;
    private boolean fullPower;
    private double loopMs;

    /** The motor may be null when it is not configured; every method then does nothing. */
    public Shooter(DcMotorEx motor, VoltageSensor voltageSensor) {
        this.motor = motor;
        this.voltageSensor = voltageSensor;
        if (motor != null) {
            motor.setPower(0.0);
            // The encoder still reports velocity; this controller sets the power itself.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        readVoltage();
    }

    public void setTargetRpm(double rpm) {
        openLoopPower = Double.NaN;
        rpm = Math.max(0.0, rpm);
        if (rpm != targetRpm) {
            targetRpm = rpm;
            // Start the I and D terms fresh so a new target does not cause a kick.
            integral = 0.0;
            hasLastError = false;
        }
    }

    /** Tuning only: run a fixed power with no feedback until setTargetRpm() is called. */
    public void runOpenLoop(double power) {
        setTargetRpm(0.0);
        openLoopPower = Range.clip(power, -1.0, 1.0);
    }

    public void stop() {
        setTargetRpm(0.0);
        update();
    }

    public void update() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        double dt = loopMs / 1000.0;
        if (motor == null) {
            return;
        }

        if (voltageTimer.milliseconds() >= VOLTAGE_REFRESH_MS) {
            readVoltage();
        }
        measuredRpm = motor.getVelocity() * 60.0 / TICKS_PER_FLYWHEEL_REV;

        if (!Double.isNaN(openLoopPower)) {
            power = openLoopPower;
            fullPower = false;
            inTolerance = false;
            sendPower();
            return;
        }

        if (targetRpm <= 0.0) {
            power = 0.0;
            fullPower = false;
            inTolerance = false;
            integral = 0.0;
            hasLastError = false;
            sendPower();
            return;
        }

        double error = targetRpm - measuredRpm;
        fullPower = error > FULL_POWER_BELOW_RPM;
        if (fullPower) {
            power = 1.0;
            integral = 0.0;
        } else {
            double feedforward = (KS + KV * targetRpm) * NOMINAL_VOLTAGE / batteryVoltage;

            // Skip long gaps between loops (such as the first loop) so one sample cannot wind up I.
            if (Math.abs(error) < I_ZONE_RPM && dt > 0.0 && dt < 0.25) {
                integral += error * dt;
            } else {
                integral = 0.0;
            }
            if (KI > 0.0) {
                integral = Range.clip(integral, -I_MAX_POWER / KI, I_MAX_POWER / KI);
            }
            double iTerm = KI * integral;

            double dTerm = hasLastError && dt > 0.0 ? KD * (error - lastError) / dt : 0.0;
            power = Range.clip(feedforward + KP * error + iTerm + dTerm, MIN_POWER, 1.0);
        }
        lastError = error;
        hasLastError = true;
        sendPower();

        boolean withinTolerance = Math.abs(error) <= READY_TOLERANCE_RPM;
        if (withinTolerance && !inTolerance) {
            inToleranceTimer.reset();
        }
        inTolerance = withinTolerance;
    }

    public boolean isReady() {
        return motor != null && targetRpm > 0.0 && inTolerance
                && inToleranceTimer.milliseconds() >= READY_TIME_MS;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getRpm() {
        return measuredRpm;
    }

    public double getPower() {
        return power;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public boolean isFullPower() {
        return fullPower;
    }

    /** Time between the last two update() calls. */
    public double getLoopMs() {
        return loopMs;
    }

    public boolean isConnected() {
        return motor != null;
    }

    private void sendPower() {
        // Skip the hub write when nothing changed to keep the loop fast.
        if (!(Math.abs(power - lastPowerSent) < 1e-4)) {
            motor.setPower(power);
            lastPowerSent = power;
        }
    }

    private void readVoltage() {
        voltageTimer.reset();
        double volts = voltageSensor == null ? 0.0 : voltageSensor.getVoltage();
        // Ignore bad readings so the feedforward cannot jump.
        if (volts > 7.0) {
            batteryVoltage = volts;
        }
    }
}

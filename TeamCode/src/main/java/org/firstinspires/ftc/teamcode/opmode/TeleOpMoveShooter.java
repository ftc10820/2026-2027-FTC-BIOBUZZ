package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmode.test.TestABMoveShooting;

/**
 * Driver Station entry for the calibrated shooter test.
 * Reuses TestABMoveShooting's safety-gated controls and TestShotCalibration's setpoints.
 * If no fresh AprilTag is visible, the turret searches in 5-degree steps and feeding stays off.
 */
@TeleOp(name = "Tele Op Move Shooter", group = "FTC10820")
public class TeleOpMoveShooter extends TestABMoveShooting {
    @Override
    protected boolean searchWhenTargetMissing() {
        return true;
    }
}

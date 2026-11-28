package org.firstinspires.ftc.teamcode.opmode;

/**
 * Safe placeholder for hive-cell pose reconstruction.
 *
 * The source checkout has no verified field/tag layout, camera extrinsics, or cell geometry.
 * Returning no observation prevents vision-derived turret/cell commands from using guessed
 * physical geometry. Replace this implementation only after those measurements are available.
 */
public final class HiveTargeting {
    public static final class Observation {
        /** Cell tip direction, when a calibrated observation is available. */
        public final int tip;

        private Observation(int tip) {
            this.tip = tip;
        }
    }

    private HiveTargeting() { }

    public static Observation observe(TrackingConfig.Alliance alliance, int fiducialId,
                                      double tagX, double tagY, double tagZ,
                                      double cameraX, double cameraY, double cameraZ) {
        return null;
    }

    public static Observation observePair(TrackingConfig.Alliance alliance, int firstId,
                                          double firstTx, double firstTy, int secondId,
                                          double secondTx, double secondTy) {
        return null;
    }
}

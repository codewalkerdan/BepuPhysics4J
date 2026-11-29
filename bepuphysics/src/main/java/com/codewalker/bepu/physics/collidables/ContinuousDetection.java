package com.codewalker.bepu.physics.collidables;

/** Port of BepuPhysics.Collidables.ContinuousDetection. */
public record ContinuousDetection(ContinuousDetectionMode mode, float minimumSweepTimestep, float sweepConvergenceThreshold) {
    public static final ContinuousDetection DISCRETE = new ContinuousDetection(ContinuousDetectionMode.DISCRETE, 0, 0);
    public static final ContinuousDetection PASSIVE = new ContinuousDetection(ContinuousDetectionMode.PASSIVE, 0, 0);

    public static ContinuousDetection continuous() {
        return continuous(1e-3f, 1e-3f);
    }

    public static ContinuousDetection continuous(float minimumSweepTimestep, float sweepConvergenceThreshold) {
        return new ContinuousDetection(ContinuousDetectionMode.CONTINUOUS, minimumSweepTimestep, sweepConvergenceThreshold);
    }

    public boolean allowExpansionBeyondSpeculativeMargin() {
        return mode != ContinuousDetectionMode.DISCRETE;
    }
}

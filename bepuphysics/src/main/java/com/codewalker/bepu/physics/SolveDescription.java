package com.codewalker.bepu.physics;

import java.util.function.IntUnaryOperator;

/**
 * Describes how the solver should schedule substeps and velocity iterations. Port of BepuPhysics.SolveDescription.
 *
 * @param velocityIterationCount     iterations per substep (also the fallback when the scheduler returns &lt; 1)
 * @param substepCount               number of substeps per timestep
 * @param fallbackBatchThreshold     number of synchronized batches before constraints go to the fallback batch
 * @param velocityIterationScheduler optional per substep iteration count
 */
public record SolveDescription(int velocityIterationCount, int substepCount, int fallbackBatchThreshold, IntUnaryOperator velocityIterationScheduler) {
    public static final int DEFAULT_FALLBACK_BATCH_THRESHOLD = 64;

    public SolveDescription {
        if (substepCount < 1)
            throw new IllegalArgumentException("Substep count must be positive.");
        if (velocityIterationCount < 1)
            throw new IllegalArgumentException("Velocity iteration count must be positive.");
        if (fallbackBatchThreshold < 1)
            throw new IllegalArgumentException("Fallback batch threshold must be positive.");
    }

    public SolveDescription(int velocityIterationCount, int substepCount) {
        this(velocityIterationCount, substepCount, DEFAULT_FALLBACK_BATCH_THRESHOLD, null);
    }

    public SolveDescription(int velocityIterationCount, int substepCount, int fallbackBatchThreshold) {
        this(velocityIterationCount, substepCount, fallbackBatchThreshold, null);
    }

    /** Equivalent of bepu's implicit conversion from int: one substep with the given iteration count. */
    public static SolveDescription ofIterations(int velocityIterationCount) {
        return new SolveDescription(velocityIterationCount, 1);
    }

    /** One entry per substep giving that substep's velocity iteration count. */
    public static SolveDescription ofSchedule(int... substepVelocityIterations) {
        int[] copy = substepVelocityIterations.clone();
        return new SolveDescription(1, copy.length, DEFAULT_FALLBACK_BATCH_THRESHOLD, i -> copy[i]);
    }
}

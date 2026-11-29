package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodySet;

/**
 * Executes the solver stages for one constraint type. Port of BepuPhysics.Constraints.TypeProcessor, reduced to the
 * scalar per constraint work: the solver calls {@link #warmStart} and {@link #solve} for whole type batches.
 * <p>
 * Implementations may keep scratch objects in fields; the solver is single threaded.
 */
public abstract class TypeProcessor {
    public final int typeId;
    public final int bodiesPerConstraint;
    public final int prestepStride;
    public final int impulseStride;

    protected TypeProcessor(int typeId, int bodiesPerConstraint, int prestepStride, int impulseStride) {
        this.typeId = typeId;
        this.bodiesPerConstraint = bodiesPerConstraint;
        this.prestepStride = prestepStride;
        this.impulseStride = impulseStride;
    }

    /** True if {@link #incrementallyUpdateForSubstep} needs to be called for substeps after the first. */
    public boolean requiresIncrementalSubstepUpdates() {
        return false;
    }

    public void incrementallyUpdateForSubstep(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt) {
    }

    /** Applies the accumulated impulses from the previous substep or frame. */
    public abstract void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt);

    /** Performs one velocity iteration for every constraint in the batch. */
    public abstract void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt);

    /** Number of floats of accumulated impulse per constraint; used by contact impulse redistribution. */
    public int getImpulseStride() {
        return impulseStride;
    }
}

package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.physics.BodySet;

/**
 * Executes the solver stages for one constraint type. Port of BepuPhysics.Constraints.TypeProcessor, reduced to the
 * scalar per constraint work: the solver calls {@link #warmStart} and {@link #solve} for ranges of a type batch.
 * <p>
 * Implementations may keep scratch objects in fields; a multithreaded solve gives every worker its own processor
 * ({@link #createWorkerCopy()}).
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

    /** Updates constraints {@code [start, end)} of the batch for a new substep (only if {@link #requiresIncrementalSubstepUpdates()}). */
    public void incrementallyUpdateForSubstep(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
    }

    /** Applies the accumulated impulses from the previous substep or frame to constraints {@code [start, end)}. */
    public abstract void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end);

    /** Performs one velocity iteration for constraints {@code [start, end)} of the batch. */
    public abstract void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end);

    public final void incrementallyUpdateForSubstep(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt) {
        incrementallyUpdateForSubstep(typeBatch, bodies, dt, inverseDt, 0, typeBatch.constraintCount);
    }

    /** Applies the accumulated impulses from the previous substep or frame. */
    public final void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt) {
        warmStart(typeBatch, bodies, dt, inverseDt, 0, typeBatch.constraintCount);
    }

    /** Performs one velocity iteration for every constraint in the batch. */
    public final void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt) {
        solve(typeBatch, bodies, dt, inverseDt, 0, typeBatch.constraintCount);
    }

    /**
     * Creates an independent processor of the same type for another solver worker thread (processors keep scratch in
     * fields, so workers can't share one). The default uses the class's no-argument constructor; processors without one
     * must override this.
     */
    public TypeProcessor createWorkerCopy() {
        try {
            var constructor = getClass().getDeclaredConstructor();
            constructor.setAccessible(true);
            return constructor.newInstance();
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(getClass().getName() + " has no no-argument constructor; override createWorkerCopy.", e);
        }
    }

    /** Number of floats of accumulated impulse per constraint; used by contact impulse redistribution. */
    public int getImpulseStride() {
        return impulseStride;
    }
}

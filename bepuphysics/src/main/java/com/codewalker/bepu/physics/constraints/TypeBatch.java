package com.codewalker.bepu.physics.constraints;

import java.util.Arrays;

/**
 * Storage for all constraints of one type within a constraint batch. Port of BepuPhysics.Constraints.TypeBatch.
 * <p>
 * Data for constraint {@code i} lives at {@code prestep[i * prestepStride ...]}, {@code accumulatedImpulses[i * impulseStride ...]}
 * and {@code bodyReferences[i * bodiesPerConstraint ...]} (active set body indices).
 */
public final class TypeBatch {
    public final int typeId;
    public final int bodiesPerConstraint;
    public final int prestepStride;
    public final int impulseStride;
    public float[] prestep;
    public float[] accumulatedImpulses;
    public int[] bodyReferences;
    public int[] indexToHandle;
    public int constraintCount;

    public TypeBatch(TypeProcessor processor, int initialCapacity) {
        this.typeId = processor.typeId;
        this.bodiesPerConstraint = processor.bodiesPerConstraint;
        this.prestepStride = processor.prestepStride;
        this.impulseStride = processor.impulseStride;
        int capacity = Math.max(1, initialCapacity);
        prestep = new float[capacity * prestepStride];
        accumulatedImpulses = new float[capacity * impulseStride];
        bodyReferences = new int[capacity * bodiesPerConstraint];
        indexToHandle = new int[capacity];
    }

    public int capacity() {
        return indexToHandle.length;
    }

    /** Allocates a slot for a new constraint and returns its index. Accumulated impulses start at zero. */
    public int allocate(int handle) {
        if (constraintCount == indexToHandle.length) {
            int newCapacity = indexToHandle.length * 2;
            prestep = Arrays.copyOf(prestep, newCapacity * prestepStride);
            accumulatedImpulses = Arrays.copyOf(accumulatedImpulses, newCapacity * impulseStride);
            bodyReferences = Arrays.copyOf(bodyReferences, newCapacity * bodiesPerConstraint);
            indexToHandle = Arrays.copyOf(indexToHandle, newCapacity);
        }
        int index = constraintCount++;
        indexToHandle[index] = handle;
        Arrays.fill(accumulatedImpulses, index * impulseStride, (index + 1) * impulseStride, 0f);
        Arrays.fill(prestep, index * prestepStride, (index + 1) * prestepStride, 0f);
        return index;
    }

    /**
     * Removes the constraint at the index by moving the last constraint into the slot.
     * Returns the handle of the moved constraint, or -1 if nothing moved.
     */
    public int removeAt(int index) {
        int last = constraintCount - 1;
        int moved = -1;
        if (index < last) {
            System.arraycopy(prestep, last * prestepStride, prestep, index * prestepStride, prestepStride);
            System.arraycopy(accumulatedImpulses, last * impulseStride, accumulatedImpulses, index * impulseStride, impulseStride);
            System.arraycopy(bodyReferences, last * bodiesPerConstraint, bodyReferences, index * bodiesPerConstraint, bodiesPerConstraint);
            indexToHandle[index] = indexToHandle[last];
            moved = indexToHandle[index];
        }
        constraintCount = last;
        return moved;
    }
}

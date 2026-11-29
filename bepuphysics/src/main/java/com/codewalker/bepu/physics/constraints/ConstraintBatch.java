package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.utilities.collections.QuickList;

import java.util.Arrays;

/**
 * A set of constraints in which (outside of the fallback batch) no dynamic body appears more than once.
 * Port of BepuPhysics.ConstraintBatch.
 */
public final class ConstraintBatch {
    /** Maps constraint type id to the index of its type batch in {@link #typeBatches}, or -1. */
    public int[] typeIndexToTypeBatchIndex;
    public final QuickList<TypeBatch> typeBatches = new QuickList<>(8);

    public ConstraintBatch(int typeCountEstimate) {
        typeIndexToTypeBatchIndex = new int[Math.max(1, typeCountEstimate)];
        Arrays.fill(typeIndexToTypeBatchIndex, -1);
    }

    public TypeBatch getTypeBatch(int typeId) {
        if (typeId >= typeIndexToTypeBatchIndex.length)
            return null;
        int index = typeIndexToTypeBatchIndex[typeId];
        return index < 0 ? null : typeBatches.get(index);
    }

    public TypeBatch getOrCreateTypeBatch(TypeProcessor processor, int initialCapacity) {
        int typeId = processor.typeId;
        if (typeId >= typeIndexToTypeBatchIndex.length) {
            int old = typeIndexToTypeBatchIndex.length;
            typeIndexToTypeBatchIndex = Arrays.copyOf(typeIndexToTypeBatchIndex, Math.max(typeId + 1, old * 2));
            Arrays.fill(typeIndexToTypeBatchIndex, old, typeIndexToTypeBatchIndex.length, -1);
        }
        int index = typeIndexToTypeBatchIndex[typeId];
        if (index >= 0)
            return typeBatches.get(index);
        TypeBatch typeBatch = new TypeBatch(processor, initialCapacity);
        typeIndexToTypeBatchIndex[typeId] = typeBatches.count;
        typeBatches.add(typeBatch);
        return typeBatch;
    }

    /** Removes an empty type batch. */
    public void removeTypeBatchIfEmpty(int typeId) {
        int index = typeIndexToTypeBatchIndex[typeId];
        TypeBatch typeBatch = typeBatches.get(index);
        if (typeBatch.constraintCount > 0)
            return;
        typeIndexToTypeBatchIndex[typeId] = -1;
        typeBatches.fastRemoveAt(index);
        if (index < typeBatches.count) {
            typeIndexToTypeBatchIndex[typeBatches.get(index).typeId] = index;
        }
    }
}

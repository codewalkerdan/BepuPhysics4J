package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.constraints.ConstraintBatch;
import com.codewalker.bepu.physics.constraints.IConstraintDescription;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.collections.IdPool;
import com.codewalker.bepu.utilities.collections.IndexSet;
import com.codewalker.bepu.utilities.collections.IntList;
import com.codewalker.bepu.utilities.collections.QuickList;

import java.util.Arrays;
import java.util.function.IntUnaryOperator;

/**
 * Holds and solves constraints. Port of BepuPhysics.Solver / Solver&lt;TIntegrationCallbacks&gt; (single threaded).
 * <p>
 * Constraints are grouped into batches such that no dynamic body appears twice in a batch (mirroring bepu, which
 * relies on this for multithreading). Once {@link #fallbackBatchThreshold} batches exist, further constraints go into
 * a fallback batch that allows repeated bodies; since this solver is sequential that batch is solved like any other.
 * <p>
 * See PORTING_STATUS.md, decision 6, for how pose integration is folded into the substep loop.
 */
public final class Solver {
    final Bodies bodies;
    PoseIntegrator poseIntegrator;

    TypeProcessor[] typeProcessors = new TypeProcessor[32];

    /** Active constraint batches. Index {@code fallbackBatchThreshold} (if present) is the fallback batch. */
    public final QuickList<ConstraintBatch> batches = new QuickList<>(8);
    /** For each non-fallback batch, the set of dynamic body handles referenced by it. */
    final QuickList<IndexSet> batchReferencedHandles = new QuickList<>(8);

    // Handle -> location. Batch index -1 means the handle is unused.
    int[] handleToBatchIndex = new int[0];
    int[] handleToTypeId = new int[0];
    int[] handleToIndexInTypeBatch = new int[0];
    final IdPool handlePool = new IdPool(128);

    private int substepCount;
    private int velocityIterationCount;
    private IntUnaryOperator velocityIterationScheduler;
    public final int fallbackBatchThreshold;
    /** Minimum initial capacity of newly created type batches. */
    public int minimumCapacityPerTypeBatch = 64;

    private final int[] handleScratch = new int[4];

    public Solver(Bodies bodies, SolveDescription solveDescription, int initialConstraintCapacity) {
        this.bodies = bodies;
        this.substepCount = solveDescription.substepCount();
        this.velocityIterationCount = solveDescription.velocityIterationCount();
        this.velocityIterationScheduler = solveDescription.velocityIterationScheduler();
        this.fallbackBatchThreshold = solveDescription.fallbackBatchThreshold();
        ensureHandleCapacity(Math.max(1, initialConstraintCapacity));
    }

    void setPoseIntegrator(PoseIntegrator poseIntegrator) {
        this.poseIntegrator = poseIntegrator;
    }

    public int getSubstepCount() {
        return substepCount;
    }

    public void setSubstepCount(int substepCount) {
        if (substepCount < 1)
            throw new IllegalArgumentException("Substep count must be positive.");
        this.substepCount = substepCount;
    }

    public int getVelocityIterationCount() {
        return velocityIterationCount;
    }

    public void setVelocityIterationCount(int velocityIterationCount) {
        if (velocityIterationCount < 1)
            throw new IllegalArgumentException("Velocity iteration count must be positive.");
        this.velocityIterationCount = velocityIterationCount;
    }

    public void setVelocityIterationScheduler(IntUnaryOperator scheduler) {
        this.velocityIterationScheduler = scheduler;
    }

    int getVelocityIterationCountForSubstepIndex(int substepIndex) {
        if (velocityIterationScheduler != null) {
            int count = velocityIterationScheduler.applyAsInt(substepIndex);
            return count < 1 ? velocityIterationCount : count;
        }
        return velocityIterationCount;
    }

    // -------------------------------------------------------------------------------------------------------------
    // Type registration
    // -------------------------------------------------------------------------------------------------------------

    public void register(TypeProcessor processor) {
        int typeId = processor.typeId;
        if (typeId >= typeProcessors.length)
            typeProcessors = Arrays.copyOf(typeProcessors, Math.max(typeId + 1, typeProcessors.length * 2));
        if (typeProcessors[typeId] != null && typeProcessors[typeId].getClass() != processor.getClass())
            throw new IllegalArgumentException("Type id " + typeId + " is already registered to " + typeProcessors[typeId].getClass().getSimpleName());
        typeProcessors[typeId] = processor;
    }

    public TypeProcessor getTypeProcessor(int typeId) {
        return typeId < typeProcessors.length ? typeProcessors[typeId] : null;
    }

    private TypeProcessor getOrRegisterProcessor(IConstraintDescription description) {
        int typeId = description.constraintTypeId();
        TypeProcessor processor = getTypeProcessor(typeId);
        if (processor == null) {
            processor = description.createTypeProcessor();
            register(processor);
        }
        return processor;
    }

    // -------------------------------------------------------------------------------------------------------------
    // Handles
    // -------------------------------------------------------------------------------------------------------------

    private void ensureHandleCapacity(int capacity) {
        if (capacity > handleToBatchIndex.length) {
            int old = handleToBatchIndex.length;
            int n = Math.max(capacity, old * 2);
            handleToBatchIndex = Arrays.copyOf(handleToBatchIndex, n);
            handleToTypeId = Arrays.copyOf(handleToTypeId, n);
            handleToIndexInTypeBatch = Arrays.copyOf(handleToIndexInTypeBatch, n);
            Arrays.fill(handleToBatchIndex, old, n, -1);
        }
    }

    public boolean constraintExists(ConstraintHandle handle) {
        int h = handle.value();
        return h >= 0 && h < handleToBatchIndex.length && handleToBatchIndex[h] >= 0;
    }

    /** Location of a constraint: batch index, type id and index in its type batch. */
    public record ConstraintLocation(int batchIndex, int typeId, int indexInTypeBatch) {
    }

    public ConstraintLocation getConstraintLocation(ConstraintHandle handle) {
        int h = handle.value();
        if (!constraintExists(handle))
            throw new IllegalArgumentException("Constraint " + h + " does not exist.");
        return new ConstraintLocation(handleToBatchIndex[h], handleToTypeId[h], handleToIndexInTypeBatch[h]);
    }

    /** Returns the type batch holding the constraint (for direct data access). */
    public TypeBatch getTypeBatchForConstraint(int handle) {
        return batches.get(handleToBatchIndex[handle]).getTypeBatch(handleToTypeId[handle]);
    }

    public int getIndexInTypeBatch(int handle) {
        return handleToIndexInTypeBatch[handle];
    }

    public int getConstraintTypeId(int handle) {
        return handleToTypeId[handle];
    }

    public int countConstraints() {
        int count = 0;
        for (int i = 0; i < batches.count; ++i) {
            ConstraintBatch batch = batches.get(i);
            for (int j = 0; j < batch.typeBatches.count; ++j)
                count += batch.typeBatches.get(j).constraintCount;
        }
        return count;
    }

    // -------------------------------------------------------------------------------------------------------------
    // Add / remove
    // -------------------------------------------------------------------------------------------------------------

    private boolean isKinematicBodyHandle(int bodyHandle) {
        return Bodies.isKinematic(bodies.sets[bodies.handleToSetIndex[bodyHandle]].localInertias[bodies.handleToIndex[bodyHandle]]);
    }

    private int findCandidateBatch(int[] bodyHandles, int bodyCount) {
        for (int batchIndex = 0; batchIndex < Math.min(batches.count, fallbackBatchThreshold); ++batchIndex) {
            IndexSet referenced = batchReferencedHandles.get(batchIndex);
            boolean fits = true;
            for (int i = 0; i < bodyCount; ++i) {
                int handle = bodyHandles[i];
                if (!isKinematicBodyHandle(handle) && referenced.contains(handle)) {
                    fits = false;
                    break;
                }
            }
            if (fits)
                return batchIndex;
        }
        return Math.min(batches.count, fallbackBatchThreshold);
    }

    private ConstraintBatch getOrCreateBatch(int batchIndex) {
        while (batches.count <= batchIndex) {
            batches.add(new ConstraintBatch(typeProcessors.length));
            if (batchReferencedHandles.count < Math.min(batches.count, fallbackBatchThreshold))
                batchReferencedHandles.add(new IndexSet(bodies.handleToIndex.length));
        }
        return batches.get(batchIndex);
    }

    /** Inserts constraint storage for an existing handle into a suitable batch. Returns the type batch. */
    private TypeBatch insert(int handle, int[] bodyHandles, int bodyCount, TypeProcessor processor) {
        int batchIndex = findCandidateBatch(bodyHandles, bodyCount);
        ConstraintBatch batch = getOrCreateBatch(batchIndex);
        TypeBatch typeBatch = batch.getOrCreateTypeBatch(processor, minimumCapacityPerTypeBatch);
        int index = typeBatch.allocate(handle);
        BodySet active = bodies.sets[0];
        for (int i = 0; i < bodyCount; ++i) {
            int bodyHandle = bodyHandles[i];
            int bodyIndex = bodies.handleToIndex[bodyHandle];
            typeBatch.bodyReferences[index * typeBatch.bodiesPerConstraint + i] = bodyIndex;
            if (batchIndex < fallbackBatchThreshold && !Bodies.isKinematic(active.localInertias[bodyIndex]))
                batchReferencedHandles.get(batchIndex).add(bodyHandle);
        }
        handleToBatchIndex[handle] = batchIndex;
        handleToTypeId[handle] = processor.typeId;
        handleToIndexInTypeBatch[handle] = index;
        return typeBatch;
    }

    /**
     * Adds a constraint. All bodies must be awake (sleeping is not yet ported, so all bodies are awake).
     * The body handles array holds bodyCount handles matching the constraint's body count.
     */
    public ConstraintHandle add(int[] bodyHandles, int bodyCount, IConstraintDescription description) {
        TypeProcessor processor = getOrRegisterProcessor(description);
        if (bodyCount != processor.bodiesPerConstraint)
            throw new IllegalArgumentException("Constraint type " + description.getClass().getSimpleName() + " expects " + processor.bodiesPerConstraint + " bodies, got " + bodyCount);
        for (int i = 0; i < bodyCount; ++i) {
            bodies.validateExistingHandle(bodyHandles[i]);
            for (int j = i + 1; j < bodyCount; ++j)
                if (bodyHandles[i] == bodyHandles[j])
                    throw new IllegalArgumentException("A constraint cannot reference the same body more than once.");
        }
        int handle = handlePool.take();
        ensureHandleCapacity(handle + 1);
        TypeBatch typeBatch = insert(handle, bodyHandles, bodyCount, processor);
        description.applyDescription(typeBatch, handleToIndexInTypeBatch[handle]);
        BodySet active = bodies.sets[0];
        for (int i = 0; i < bodyCount; ++i) {
            IntList list = active.constraints[bodies.handleToIndex[bodyHandles[i]]];
            list.add(handle);
            list.add(i);
        }
        return new ConstraintHandle(handle);
    }

    public ConstraintHandle add(BodyHandle a, IConstraintDescription description) {
        handleScratch[0] = a.value();
        return add(handleScratch, 1, description);
    }

    public ConstraintHandle add(BodyHandle a, BodyHandle b, IConstraintDescription description) {
        handleScratch[0] = a.value();
        handleScratch[1] = b.value();
        return add(handleScratch, 2, description);
    }

    public ConstraintHandle add(BodyHandle a, BodyHandle b, BodyHandle c, IConstraintDescription description) {
        handleScratch[0] = a.value();
        handleScratch[1] = b.value();
        handleScratch[2] = c.value();
        return add(handleScratch, 3, description);
    }

    public ConstraintHandle add(BodyHandle a, BodyHandle b, BodyHandle c, BodyHandle d, IConstraintDescription description) {
        handleScratch[0] = a.value();
        handleScratch[1] = b.value();
        handleScratch[2] = c.value();
        handleScratch[3] = d.value();
        return add(handleScratch, 4, description);
    }

    /** Removes constraint storage from its type batch without touching body constraint lists or the handle pool. */
    private void removeFromBatch(int handle) {
        int batchIndex = handleToBatchIndex[handle];
        int typeId = handleToTypeId[handle];
        int index = handleToIndexInTypeBatch[handle];
        ConstraintBatch batch = batches.get(batchIndex);
        TypeBatch typeBatch = batch.getTypeBatch(typeId);
        if (batchIndex < fallbackBatchThreshold) {
            IndexSet referenced = batchReferencedHandles.get(batchIndex);
            BodySet active = bodies.sets[0];
            for (int i = 0; i < typeBatch.bodiesPerConstraint; ++i) {
                int bodyIndex = typeBatch.bodyReferences[index * typeBatch.bodiesPerConstraint + i];
                if (!Bodies.isKinematic(active.localInertias[bodyIndex]))
                    referenced.remove(active.indexToHandle[bodyIndex]);
            }
        }
        int moved = typeBatch.removeAt(index);
        if (moved >= 0)
            handleToIndexInTypeBatch[moved] = index;
        batch.removeTypeBatchIfEmpty(typeId);
        // Remove trailing empty batches.
        while (batches.count > 0 && batches.get(batches.count - 1).typeBatches.count == 0) {
            int last = batches.count - 1;
            batches.removeAt(last);
            if (last < batchReferencedHandles.count)
                batchReferencedHandles.removeAt(last);
        }
        handleToBatchIndex[handle] = -1;
    }

    public void remove(ConstraintHandle constraintHandle) {
        int handle = constraintHandle.value();
        if (!constraintExists(constraintHandle))
            throw new IllegalArgumentException("Constraint " + handle + " does not exist.");
        TypeBatch typeBatch = getTypeBatchForConstraint(handle);
        int index = handleToIndexInTypeBatch[handle];
        BodySet active = bodies.sets[0];
        for (int i = 0; i < typeBatch.bodiesPerConstraint; ++i) {
            int bodyIndex = typeBatch.bodyReferences[index * typeBatch.bodiesPerConstraint + i];
            removeFromBodyConstraintList(active.constraints[bodyIndex], handle);
        }
        removeFromBatch(handle);
        handlePool.returnId(handle);
        if (removedListener != null)
            removedListener.constraintRemoved(handle);
    }

    private static void removeFromBodyConstraintList(IntList list, int handle) {
        for (int i = 0; i < list.count; i += 2) {
            if (list.span[i] == handle) {
                int last = list.count - 2;
                if (i < last) {
                    list.span[i] = list.span[last];
                    list.span[i + 1] = list.span[last + 1];
                }
                list.count = last;
                return;
            }
        }
    }

    /** Notified when a constraint is removed (used by the pair cache to drop stale mappings). */
    public interface ConstraintRemovedListener {
        void constraintRemoved(int handle);
    }

    ConstraintRemovedListener removedListener;

    public void setConstraintRemovedListener(ConstraintRemovedListener listener) {
        this.removedListener = listener;
    }

    /** Re-inserts a constraint into a valid batch, keeping its handle, description and accumulated impulses. */
    private void reinsert(int handle) {
        TypeBatch oldBatch = getTypeBatchForConstraint(handle);
        int oldIndex = handleToIndexInTypeBatch[handle];
        int bodyCount = oldBatch.bodiesPerConstraint;
        float[] prestep = Arrays.copyOfRange(oldBatch.prestep, oldIndex * oldBatch.prestepStride, (oldIndex + 1) * oldBatch.prestepStride);
        float[] impulses = Arrays.copyOfRange(oldBatch.accumulatedImpulses, oldIndex * oldBatch.impulseStride, (oldIndex + 1) * oldBatch.impulseStride);
        int[] bodyHandles = new int[bodyCount];
        BodySet active = bodies.sets[0];
        for (int i = 0; i < bodyCount; ++i)
            bodyHandles[i] = active.indexToHandle[oldBatch.bodyReferences[oldIndex * bodyCount + i]];
        TypeProcessor processor = typeProcessors[oldBatch.typeId];
        removeFromBatch(handle);
        TypeBatch newBatch = insert(handle, bodyHandles, bodyCount, processor);
        int newIndex = handleToIndexInTypeBatch[handle];
        System.arraycopy(prestep, 0, newBatch.prestep, newIndex * newBatch.prestepStride, prestep.length);
        System.arraycopy(impulses, 0, newBatch.accumulatedImpulses, newIndex * newBatch.impulseStride, impulses.length);
    }

    /** Applies a new description to an existing constraint. The type must match. */
    public void applyDescription(ConstraintHandle constraintHandle, IConstraintDescription description) {
        int handle = constraintHandle.value();
        if (handleToTypeId[handle] != description.constraintTypeId())
            throw new IllegalArgumentException("Description type does not match the constraint's type.");
        description.applyDescription(getTypeBatchForConstraint(handle), handleToIndexInTypeBatch[handle]);
    }

    /** Applies a description without waking (no difference until sleeping is ported). */
    public void applyDescriptionWithoutWaking(int handle, IConstraintDescription description) {
        description.applyDescription(getTypeBatchForConstraint(handle), handleToIndexInTypeBatch[handle]);
    }

    /** Reads the current description of a constraint into the given description object. */
    public <T extends IConstraintDescription> T getDescription(ConstraintHandle constraintHandle, T description) {
        int handle = constraintHandle.value();
        if (handleToTypeId[handle] != description.constraintTypeId())
            throw new IllegalArgumentException("Description type does not match the constraint's type.");
        description.buildDescription(getTypeBatchForConstraint(handle), handleToIndexInTypeBatch[handle]);
        return description;
    }

    /** Gets the body handles referenced by a constraint. */
    public int[] getBodyHandles(ConstraintHandle constraintHandle) {
        int handle = constraintHandle.value();
        TypeBatch typeBatch = getTypeBatchForConstraint(handle);
        int index = handleToIndexInTypeBatch[handle];
        int[] result = new int[typeBatch.bodiesPerConstraint];
        for (int i = 0; i < result.length; ++i)
            result[i] = bodies.sets[0].indexToHandle[typeBatch.bodyReferences[index * typeBatch.bodiesPerConstraint + i]];
        return result;
    }

    // -------------------------------------------------------------------------------------------------------------
    // Body bookkeeping callbacks
    // -------------------------------------------------------------------------------------------------------------

    void onBodyAdded(int handle) {
    }

    void onBodyRemoved(int handle) {
    }

    /** A body moved from oldIndex to newIndex in the active set; update every constraint referencing it. */
    void updateForBodyMemoryMove(int oldIndex, int newIndex) {
        IntList list = bodies.sets[0].constraints[newIndex];
        for (int i = 0; i < list.count; i += 2) {
            int handle = list.span[i];
            int bodyIndexInConstraint = list.span[i + 1];
            TypeBatch typeBatch = getTypeBatchForConstraint(handle);
            typeBatch.bodyReferences[handleToIndexInTypeBatch[handle] * typeBatch.bodiesPerConstraint + bodyIndexInConstraint] = newIndex;
        }
    }

    /** A body changed between kinematic and dynamic; rebatch its constraints so batch invariants hold. */
    void updateForKinematicStateChange(int bodyHandle, int bodyIndex, boolean previouslyKinematic, boolean nowKinematic) {
        IntList list = bodies.sets[0].constraints[bodyIndex];
        int[] handles = new int[list.count / 2];
        for (int i = 0; i < handles.length; ++i)
            handles[i] = list.span[i * 2];
        if (nowKinematic) {
            // The body no longer blocks batches; drop it from referenced sets.
            for (int handle : handles) {
                int batchIndex = handleToBatchIndex[handle];
                if (batchIndex < fallbackBatchThreshold)
                    batchReferencedHandles.get(batchIndex).remove(bodyHandle);
            }
        } else {
            // The body now blocks batches; constraints may conflict, so reinsert them.
            // Temporarily mark kinematic while removing to keep referenced-set bookkeeping symmetric.
            for (int handle : handles) {
                int batchIndex = handleToBatchIndex[handle];
                if (batchIndex < fallbackBatchThreshold)
                    batchReferencedHandles.get(batchIndex).remove(bodyHandle);
            }
            for (int handle : handles)
                reinsert(handle);
        }
    }

    // -------------------------------------------------------------------------------------------------------------
    // Solve
    // -------------------------------------------------------------------------------------------------------------

    /** Solves all constraints over the timestep, integrating constrained bodies during substeps. */
    public void solve(float totalDt) {
        float substepDt = totalDt / substepCount;
        float inverseDt = 1f / substepDt;
        IPoseIntegratorCallbacks callbacks = poseIntegrator.callbacks;
        callbacks.prepareForIntegration(substepDt);
        BodySet active = bodies.sets[0];
        boolean integrateKinematicVelocities = callbacks.integrateVelocityForKinematics();
        for (int substepIndex = 0; substepIndex < substepCount; ++substepIndex) {
            if (substepIndex > 0) {
                for (int i = 0; i < batches.count; ++i) {
                    ConstraintBatch batch = batches.get(i);
                    for (int j = 0; j < batch.typeBatches.count; ++j) {
                        TypeBatch typeBatch = batch.typeBatches.get(j);
                        TypeProcessor processor = typeProcessors[typeBatch.typeId];
                        if (processor.requiresIncrementalSubstepUpdates())
                            processor.incrementallyUpdateForSubstep(typeBatch, active, substepDt, inverseDt);
                    }
                }
            }
            // Integrate constrained bodies (bepu does this inside the warm start of each body's first constraint).
            for (int bodyIndex = 0; bodyIndex < active.count; ++bodyIndex) {
                if (active.constraints[bodyIndex].count == 0)
                    continue;
                if (Bodies.isKinematic(active.localInertias[bodyIndex])) {
                    if (substepIndex > 0)
                        poseIntegrator.integrateKinematicPoseAndVelocity(active, bodyIndex, substepDt);
                    else if (integrateKinematicVelocities)
                        poseIntegrator.integrateKinematicVelocity(active, bodyIndex, substepDt);
                    active.worldInertias[bodyIndex].setZero();
                } else if (substepIndex > 0) {
                    poseIntegrator.integratePoseAndVelocity(active, bodyIndex, substepDt);
                } else {
                    poseIntegrator.integrateVelocity(active, bodyIndex, substepDt);
                }
            }
            for (int i = 0; i < batches.count; ++i) {
                ConstraintBatch batch = batches.get(i);
                for (int j = 0; j < batch.typeBatches.count; ++j) {
                    TypeBatch typeBatch = batch.typeBatches.get(j);
                    typeProcessors[typeBatch.typeId].warmStart(typeBatch, active, substepDt, inverseDt);
                }
            }
            int iterations = getVelocityIterationCountForSubstepIndex(substepIndex);
            for (int iterationIndex = 0; iterationIndex < iterations; ++iterationIndex) {
                for (int i = 0; i < batches.count; ++i) {
                    ConstraintBatch batch = batches.get(i);
                    for (int j = 0; j < batch.typeBatches.count; ++j) {
                        TypeBatch typeBatch = batch.typeBatches.get(j);
                        typeProcessors[typeBatch.typeId].solve(typeBatch, active, substepDt, inverseDt);
                    }
                }
            }
        }
    }

    public void clear() {
        batches.clear();
        batchReferencedHandles.clear();
        Arrays.fill(handleToBatchIndex, -1);
        handlePool.clear();
    }
}

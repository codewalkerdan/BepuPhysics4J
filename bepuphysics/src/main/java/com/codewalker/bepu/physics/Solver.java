package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.constraints.ConstraintBatch;
import com.codewalker.bepu.physics.constraints.IConstraintDescription;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.collections.IdPool;
import com.codewalker.bepu.utilities.collections.IndexSet;
import com.codewalker.bepu.utilities.collections.IntList;
import com.codewalker.bepu.utilities.collections.QuickList;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

import java.util.Arrays;
import java.util.function.IntUnaryOperator;

/**
 * Holds and solves constraints. Port of BepuPhysics.Solver / Solver&lt;TIntegrationCallbacks&gt;; the solve can be spread
 * over an {@link IThreadDispatcher}'s workers.
 * <p>
 * Constraints are grouped into batches such that no dynamic body appears twice in a batch (mirroring bepu, which
 * relies on this for multithreading). Once {@link #fallbackBatchThreshold} batches exist, further constraints go into
 * a fallback batch that allows repeated bodies; it is solved by a single worker, in order.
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

    // Handle -> location. Set index -1 means the handle is unused, 0 means active (in a batch), > 0 means the constraint
    // sleeps in that set; then handleToIndexInTypeBatch is the index in the sleeping set's constraint list.
    int[] handleToSetIndex = new int[0];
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
            handleToSetIndex = Arrays.copyOf(handleToSetIndex, n);
            Arrays.fill(handleToSetIndex, old, n, -1);
            handleToBatchIndex = Arrays.copyOf(handleToBatchIndex, n);
            handleToTypeId = Arrays.copyOf(handleToTypeId, n);
            handleToIndexInTypeBatch = Arrays.copyOf(handleToIndexInTypeBatch, n);
            Arrays.fill(handleToBatchIndex, old, n, -1);
        }
    }

    public boolean constraintExists(ConstraintHandle handle) {
        int h = handle.value();
        return h >= 0 && h < handleToSetIndex.length && handleToSetIndex[h] >= 0;
    }

    /** True if the constraint exists and is in the active set (not sleeping). */
    public boolean constraintIsActive(int handle) {
        return handle >= 0 && handle < handleToSetIndex.length && handleToSetIndex[handle] == 0;
    }

    /** Set index of the constraint: 0 when active, the sleeping set index otherwise. */
    public int getConstraintSetIndex(int handle) {
        return handleToSetIndex[handle];
    }

    /**
     * Location of a constraint: set index (0 = active), batch index, type id and index in its type batch.
     * For sleeping constraints the batch index is -1 and the last index is the position in the sleeping set.
     */
    public record ConstraintLocation(int setIndex, int batchIndex, int typeId, int indexInTypeBatch) {
    }

    public ConstraintLocation getConstraintLocation(ConstraintHandle handle) {
        int h = handle.value();
        if (!constraintExists(handle))
            throw new IllegalArgumentException("Constraint " + h + " does not exist.");
        int set = handleToSetIndex[h];
        return new ConstraintLocation(set, set == 0 ? handleToBatchIndex[h] : -1, handleToTypeId[h], handleToIndexInTypeBatch[h]);
    }

    /** Returns the type batch holding the constraint (for direct data access). */
    public TypeBatch getTypeBatchForConstraint(int handle) {
        return batches.get(handleToBatchIndex[handle]).getTypeBatch(handleToTypeId[handle]);
    }

    public int getIndexInTypeBatch(int handle) {
        return handleToIndexInTypeBatch[handle];
    }

    /** True if the constraint is in the active set (not stored with a sleeping island). */
    public boolean isConstraintActive(int handle) {
        return handleToSetIndex[handle] == 0;
    }

    public int getConstraintTypeId(int handle) {
        return handleToTypeId[handle];
    }

    /** Counts the active (awake) constraints. */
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
        handleToSetIndex[handle] = 0;
        handleToBatchIndex[handle] = batchIndex;
        handleToTypeId[handle] = processor.typeId;
        handleToIndexInTypeBatch[handle] = index;
        return typeBatch;
    }

    /**
     * Adds a constraint. Sleeping islands containing any of the bodies are woken first.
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
        // Constraints can only be added between awake bodies; wake any sleeping islands involved.
        for (int i = 0; i < bodyCount; ++i)
            if (bodies.handleToSetIndex[bodyHandles[i]] > 0)
                awakener.awakenBody(bodyHandles[i]);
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
        handleToSetIndex[handle] = -1;
    }

    /** Removes a constraint. A sleeping constraint's island is woken first, as in bepu. */
    public void remove(ConstraintHandle constraintHandle) {
        int handle = constraintHandle.value();
        if (!constraintExists(constraintHandle))
            throw new IllegalArgumentException("Constraint " + handle + " does not exist.");
        if (handleToSetIndex[handle] > 0)
            awakener.awakenConstraint(handle);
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

    /** Applies a new description to an existing constraint, waking it if it sleeps. The type must match. */
    public void applyDescription(ConstraintHandle constraintHandle, IConstraintDescription description) {
        int handle = constraintHandle.value();
        if (handleToTypeId[handle] != description.constraintTypeId())
            throw new IllegalArgumentException("Description type does not match the constraint's type.");
        if (handleToSetIndex[handle] > 0)
            awakener.awakenConstraint(handle);
        description.applyDescription(getTypeBatchForConstraint(handle), handleToIndexInTypeBatch[handle]);
    }

    /** Applies a description without waking. Sleeping constraints are updated in their sleeping set. */
    public void applyDescriptionWithoutWaking(int handle, IConstraintDescription description) {
        int set = handleToSetIndex[handle];
        if (set > 0) {
            SleepingConstraint record = sleepingSets[set].get(handleToIndexInTypeBatch[handle]);
            TypeBatch view = record.toTypeBatch(typeProcessors[record.typeId]);
            description.applyDescription(view, 0);
            System.arraycopy(view.prestep, 0, record.prestep, 0, record.prestep.length);
            return;
        }
        description.applyDescription(getTypeBatchForConstraint(handle), handleToIndexInTypeBatch[handle]);
    }

    /** Reads the current description of a constraint into the given description object. */
    public <T extends IConstraintDescription> T getDescription(ConstraintHandle constraintHandle, T description) {
        int handle = constraintHandle.value();
        if (handleToTypeId[handle] != description.constraintTypeId())
            throw new IllegalArgumentException("Description type does not match the constraint's type.");
        int set = handleToSetIndex[handle];
        if (set > 0) {
            SleepingConstraint record = sleepingSets[set].get(handleToIndexInTypeBatch[handle]);
            description.buildDescription(record.toTypeBatch(typeProcessors[record.typeId]), 0);
        } else {
            description.buildDescription(getTypeBatchForConstraint(handle), handleToIndexInTypeBatch[handle]);
        }
        return description;
    }

    /**
     * Gets the type batch holding a constraint's raw prestep and accumulated impulse data, with the constraint's index in
     * it written to {@code indexInTypeBatch[0]}. For a sleeping constraint this is a one constraint copy (index 0), so
     * writes to it are lost.
     */
    public TypeBatch getConstraintData(ConstraintHandle constraintHandle, int[] indexInTypeBatch) {
        int handle = constraintHandle.value();
        int set = handleToSetIndex[handle];
        if (set > 0) {
            SleepingConstraint record = sleepingSets[set].get(handleToIndexInTypeBatch[handle]);
            indexInTypeBatch[0] = 0;
            return record.toTypeBatch(typeProcessors[record.typeId]);
        }
        indexInTypeBatch[0] = handleToIndexInTypeBatch[handle];
        return getTypeBatchForConstraint(handle);
    }

    /** Gets the body handles referenced by a constraint. */
    public int[] getBodyHandles(ConstraintHandle constraintHandle) {
        int handle = constraintHandle.value();
        if (handleToSetIndex[handle] > 0)
            return sleepingSets[handleToSetIndex[handle]].get(handleToIndexInTypeBatch[handle]).bodyHandles.clone();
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
            if (handleToSetIndex[handle] != 0)
                continue; // Sleeping constraints reference bodies by handle.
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
            BodySet active = bodies.sets[0];
            for (int handle : handles) {
                // The body no longer blocks batches; drop it from the referenced set (it was added while dynamic).
                int batchIndex = handleToBatchIndex[handle];
                if (batchIndex < fallbackBatchThreshold)
                    batchReferencedHandles.get(batchIndex).remove(bodyHandle);
                // A constraint between kinematic bodies only would be singular; bepu removes it.
                TypeBatch typeBatch = getTypeBatchForConstraint(handle);
                int index = handleToIndexInTypeBatch[handle];
                boolean anyDynamic = false;
                for (int i = 0; i < typeBatch.bodiesPerConstraint; ++i) {
                    int other = typeBatch.bodyReferences[index * typeBatch.bodiesPerConstraint + i];
                    if (other != bodyIndex && !Bodies.isKinematic(active.localInertias[other]))
                        anyDynamic = true;
                }
                if (!anyDynamic)
                    remove(new ConstraintHandle(handle));
            }
        } else {
            // The body now blocks batches; constraints may conflict, so reinsert them.
            for (int handle : handles)
                reinsert(handle);
        }
    }

    // -------------------------------------------------------------------------------------------------------------
    // Solve
    // -------------------------------------------------------------------------------------------------------------

    /** Solves all constraints over the timestep, integrating constrained bodies during substeps. */
    public void solve(float totalDt) {
        solve(totalDt, null);
    }

    /**
     * Solves the active constraints over the substeps, spread over the dispatcher's workers if it isn't null. The result
     * is identical to the single threaded solve: constraints in a batch share no dynamic body, so their order doesn't
     * matter, and the fallback batch (which may share bodies) is solved by one worker in order.
     */
    public void solve(float totalDt, IThreadDispatcher dispatcher) {
        if (dispatcher != null && dispatcher.threadCount() > 1 && multithreadedSolve.prepare(dispatcher.threadCount())) {
            multithreadedSolve.run(totalDt, dispatcher);
            return;
        }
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
            for (int bodyIndex = 0; bodyIndex < active.count; ++bodyIndex)
                integrateConstrainedBody(poseIntegrator, active, bodyIndex, substepIndex, integrateKinematicVelocities, substepDt);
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

    // -------------------------------------------------------------------------------------------------------------
    // Multithreaded solve
    // -------------------------------------------------------------------------------------------------------------

    private final MultithreadedSolve multithreadedSolve = new MultithreadedSolve();

    /**
     * One dispatch per solve: every worker walks the same sequence of stages (substep updates, body integration, then
     * the warm start and velocity iterations batch by batch), claiming blocks of a stage's work (batch blocks with
     * affinity, see blockClaim) and meeting at a spinning barrier before the next stage.
     */
    private final class MultithreadedSolve {
        /**
         * Constraints per claimed block: a batch is cut into about BLOCKS_PER_THREAD blocks per thread, between
         * MIN_BLOCK_SIZE and CONSTRAINT_BLOCK_SIZE constraints each. Small batches (rope twist's ~100-260 contacts) need
         * the finer blocks to keep all workers busy; large ones keep the bigger blocks (fewer claims, better locality).
         */
        static final int CONSTRAINT_BLOCK_SIZE = 32;
        static final int MIN_BLOCK_SIZE = 8;
        static final int BLOCKS_PER_THREAD = 4;
        static final int BODY_BLOCK_SIZE = 64;

        /** Per worker processors (index 0 is the solver's own); processors keep scratch in fields. */
        TypeProcessor[][] workerProcessors = new TypeProcessor[1][];
        // Blocks of each batch: blockTypeBatch/blockStart/blockEnd, blocks of batch i in [batchBlockStart[i], batchBlockStart[i + 1]).
        int[] batchBlockStart = new int[9];
        int[] blockTypeBatch = new int[64];
        int[] blockStart = new int[64];
        int[] blockEnd = new int[64];
        /** Blocks of all batches holding constraints that need substep updates, as indices into the block arrays. */
        int[] incrementalBlocks = new int[64];
        int incrementalBlockCount;
        int workerCount;
        /**
         * Batch stages: stage i covers batches [stageStart[i], stageStart[i + 1]). A stage of several batches is a run of
         * consecutive single block batches (or the fallback batch) that one worker executes in order, saving a barrier per batch.
         */
        int[] stageStart = new int[9];
        boolean[] stageSequential = new boolean[8];
        int stageCount;
        /**
         * Bepu's integration responsibilities: each constrained dynamic body is integrated right before the warm start of
         * the block holding its first constraint (in batch order), so no separate integration stage (and barrier) is
         * needed. Bodies of block b are integrationBodies[blockIntegrationStart[b], blockIntegrationStart[b + 1]).
         * Integration only touches the body itself and no earlier constraint references it, so results are unchanged.
         */
        int[] blockIntegrationStart = new int[65];
        int[] integrationBodies = new int[64];
        /** Constrained kinematic bodies: a batch may reference one several times, so they keep a prepass (as in bepu). */
        int[] kinematicBodies = new int[16];
        int kinematicCount;
        boolean[] seenBodies = new boolean[64];

        /**
         * Block claims for batch stages, with affinity as in bepu: worker w first takes the w-th slice of each batch
         * (the same constraints every pass and substep, so their data stays in that core's cache), then steals unclaimed
         * blocks. blockClaim[block] holds the stamp of the stage execution that claimed it (one int per block, reset per
         * solve); stamps count stage executions, which every worker walks identically.
         */
        java.util.concurrent.atomic.AtomicIntegerArray blockClaim = new java.util.concurrent.atomic.AtomicIntegerArray(64);
        final java.util.concurrent.atomic.AtomicInteger claim = new java.util.concurrent.atomic.AtomicInteger();
        final java.util.concurrent.atomic.AtomicInteger arrived = new java.util.concurrent.atomic.AtomicInteger();
        volatile int barrierGeneration;
        /** Set when a worker throws, so the others leave the barrier instead of waiting forever. */
        volatile boolean aborted;

        /** Builds the work blocks for the current batches. Returns false if there's too little work to bother. */
        boolean prepare(int threadCount) {
            int totalConstraints = 0;
            int blockCount = 0;
            if (batchBlockStart.length < batches.count + 1)
                batchBlockStart = new int[batches.count + 1];
            incrementalBlockCount = 0;
            for (int i = 0; i < batches.count; ++i) {
                batchBlockStart[i] = blockCount;
                ConstraintBatch batch = batches.get(i);
                int batchSize = 0;
                for (int j = 0; j < batch.typeBatches.count; ++j)
                    batchSize += batch.typeBatches.get(j).constraintCount;
                int blockSize = Math.max(MIN_BLOCK_SIZE, Math.min(CONSTRAINT_BLOCK_SIZE, batchSize / (BLOCKS_PER_THREAD * threadCount)));
                for (int j = 0; j < batch.typeBatches.count; ++j) {
                    TypeBatch typeBatch = batch.typeBatches.get(j);
                    boolean incremental = typeProcessors[typeBatch.typeId].requiresIncrementalSubstepUpdates();
                    totalConstraints += typeBatch.constraintCount;
                    for (int start = 0; start < typeBatch.constraintCount; start += blockSize) {
                        if (blockCount == blockStart.length) {
                            int n = blockCount * 2;
                            blockTypeBatch = Arrays.copyOf(blockTypeBatch, n);
                            blockStart = Arrays.copyOf(blockStart, n);
                            blockEnd = Arrays.copyOf(blockEnd, n);
                            incrementalBlocks = Arrays.copyOf(incrementalBlocks, n);
                        }
                        blockTypeBatch[blockCount] = j;
                        blockStart[blockCount] = start;
                        blockEnd[blockCount] = Math.min(typeBatch.constraintCount, start + blockSize);
                        if (incremental)
                            incrementalBlocks[incrementalBlockCount++] = blockCount;
                        ++blockCount;
                    }
                }
            }
            batchBlockStart[batches.count] = blockCount;
            if (totalConstraints < 4 * CONSTRAINT_BLOCK_SIZE)
                return false;
            assignIntegrationResponsibilities(blockCount);
            if (stageStart.length < batches.count + 1) {
                stageStart = new int[batches.count + 1];
                stageSequential = new boolean[batches.count];
            }
            stageCount = 0;
            for (int i = 0; i < batches.count; ) {
                boolean sequential = i >= fallbackBatchThreshold || batchBlockStart[i + 1] - batchBlockStart[i] <= 1;
                stageStart[stageCount] = i;
                stageSequential[stageCount] = sequential;
                ++stageCount;
                ++i;
                if (sequential)
                    while (i < batches.count && (i >= fallbackBatchThreshold || batchBlockStart[i + 1] - batchBlockStart[i] <= 1))
                        ++i;
            }
            stageStart[stageCount] = batches.count;
            // Every batch ends in a barrier that all workers pass, so more workers than a typical batch has blocks only adds
            // synchronization (and exposure to a descheduled worker stalling everyone).
            int averageBlocksPerBatch = (blockCount + batches.count - 1) / batches.count;
            workerCount = Math.min(threadCount, Math.max(2, averageBlocksPerBatch));
            if (workerProcessors.length < workerCount)
                workerProcessors = Arrays.copyOf(workerProcessors, workerCount);
            workerProcessors[0] = typeProcessors;
            for (int w = 1; w < workerCount; ++w) {
                TypeProcessor[] processors = workerProcessors[w];
                if (processors == null || processors.length < typeProcessors.length)
                    workerProcessors[w] = processors = processors == null ? new TypeProcessor[typeProcessors.length] : Arrays.copyOf(processors, typeProcessors.length);
                for (int t = 0; t < typeProcessors.length; ++t)
                    if (typeProcessors[t] != null && (processors[t] == null || processors[t].getClass() != typeProcessors[t].getClass()))
                        processors[t] = typeProcessors[t].createWorkerCopy();
            }
            poseIntegrator.ensureWorkers(workerCount);
            return true;
        }

        /** Fills the per block integration lists and the constrained kinematic list, in solve order. */
        private void assignIntegrationResponsibilities(int blockCount) {
            BodySet active = bodies.sets[0];
            if (seenBodies.length < active.count)
                seenBodies = new boolean[Math.max(active.count, seenBodies.length * 2)];
            else
                Arrays.fill(seenBodies, 0, active.count, false);
            if (blockIntegrationStart.length < blockCount + 1)
                blockIntegrationStart = new int[Math.max(blockCount + 1, blockIntegrationStart.length * 2)];
            int count = 0;
            kinematicCount = 0;
            for (int i = 0; i < batches.count; ++i) {
                ConstraintBatch batch = batches.get(i);
                for (int block = batchBlockStart[i]; block < batchBlockStart[i + 1]; ++block) {
                    blockIntegrationStart[block] = count;
                    TypeBatch typeBatch = batch.typeBatches.get(blockTypeBatch[block]);
                    int bodiesPerConstraint = typeProcessors[typeBatch.typeId].bodiesPerConstraint;
                    int[] references = typeBatch.bodyReferences;
                    for (int r = blockStart[block] * bodiesPerConstraint, end = blockEnd[block] * bodiesPerConstraint; r < end; ++r) {
                        int body = references[r];
                        if (seenBodies[body])
                            continue;
                        seenBodies[body] = true;
                        if (Bodies.isKinematic(active.localInertias[body])) {
                            if (kinematicCount == kinematicBodies.length)
                                kinematicBodies = Arrays.copyOf(kinematicBodies, kinematicCount * 2);
                            kinematicBodies[kinematicCount++] = body;
                            // Constant over the solve; the old integration stage zeroed it every substep.
                            active.worldInertias[body].setZero();
                        } else {
                            if (count == integrationBodies.length)
                                integrationBodies = Arrays.copyOf(integrationBodies, count * 2);
                            integrationBodies[count++] = body;
                        }
                    }
                }
            }
            blockIntegrationStart[blockCount] = count;
        }

        void run(float totalDt, IThreadDispatcher dispatcher) {
            float substepDt = totalDt / substepCount;
            poseIntegrator.callbacks.prepareForIntegration(substepDt);
            claim.set(0);
            arrived.set(0);
            aborted = false;
            int blocks = batchBlockStart[batches.count];
            if (blockClaim.length() < blocks)
                blockClaim = new java.util.concurrent.atomic.AtomicIntegerArray(Math.max(blocks, blockClaim.length() * 2));
            else
                for (int i = 0; i < blocks; ++i)
                    blockClaim.set(i, 0);
            int workers = workerCount;
            dispatcher.dispatchWorkers(worker -> {
                try {
                    work(worker, workers, substepDt);
                } catch (Throwable t) {
                    aborted = true;
                    throw t;
                }
            }, workers);
        }

        /** Waits for all workers; the last to arrive resets the claim counter for the next stage. */
        private void barrier(int workers) {
            int generation = barrierGeneration;
            if (arrived.incrementAndGet() == workers) {
                arrived.set(0);
                claim.set(0);
                barrierGeneration = generation + 1;
            } else {
                while (barrierGeneration == generation) {
                    if (aborted)
                        throw new IllegalStateException("Another solver worker failed.");
                    Thread.onSpinWait();
                }
            }
        }

        private void work(int worker, int workers, float substepDt) {
            float inverseDt = 1f / substepDt;
            TypeProcessor[] processors = workerProcessors[worker];
            PoseIntegrator integrator = poseIntegrator.forWorker(worker);
            BodySet active = bodies.sets[0];
            boolean integrateKinematicVelocities = poseIntegrator.callbacks.integrateVelocityForKinematics();
            int kinematicBlockCount = (kinematicCount + BODY_BLOCK_SIZE - 1) / BODY_BLOCK_SIZE;
            int stamp = 0;
            for (int substepIndex = 0; substepIndex < substepCount; ++substepIndex) {
                boolean integrateKinematics = kinematicCount > 0 && (substepIndex > 0 || integrateKinematicVelocities);
                // Without kinematic velocity integration, kinematic integration only moves poses, which the incremental
                // contact updates don't read, so both share one stage.
                boolean kinematicsWithIncremental = integrateKinematics && substepIndex > 0 && !integrateKinematicVelocities;
                int incremental = substepIndex > 0 ? incrementalBlockCount : 0;
                int firstStageWork = incremental + (kinematicsWithIncremental ? kinematicBlockCount : 0);
                if (firstStageWork > 0) {
                    int b;
                    while ((b = claim.getAndIncrement()) < firstStageWork) {
                        if (b < incremental) {
                            int block = incrementalBlocks[b];
                            int batchIndex = batchOfBlock(block);
                            TypeBatch typeBatch = batches.get(batchIndex).typeBatches.get(blockTypeBatch[block]);
                            processors[typeBatch.typeId].incrementallyUpdateForSubstep(typeBatch, active, substepDt, inverseDt, blockStart[block], blockEnd[block]);
                        } else {
                            integrateKinematicBlock(integrator, active, b - incremental, substepIndex, integrateKinematicVelocities, substepDt);
                        }
                    }
                    barrier(workers);
                }
                if (integrateKinematics && !kinematicsWithIncremental) {
                    int b;
                    while ((b = claim.getAndIncrement()) < kinematicBlockCount)
                        integrateKinematicBlock(integrator, active, b, substepIndex, integrateKinematicVelocities, substepDt);
                    barrier(workers);
                }
                for (int stage = 0; stage < stageCount; ++stage) {
                    executeStage(stage, worker, workers, ++stamp, processors, integrator, active, substepIndex, substepDt, inverseDt, true);
                    barrier(workers);
                }
                int iterations = getVelocityIterationCountForSubstepIndex(substepIndex);
                for (int iterationIndex = 0; iterationIndex < iterations; ++iterationIndex) {
                    for (int stage = 0; stage < stageCount; ++stage) {
                        executeStage(stage, worker, workers, ++stamp, processors, integrator, active, substepIndex, substepDt, inverseDt, false);
                        barrier(workers);
                    }
                }
            }
        }

        private int batchOfBlock(int block) {
            int batchIndex = 0;
            while (batchBlockStart[batchIndex + 1] <= block)
                ++batchIndex;
            return batchIndex;
        }

        private void integrateKinematicBlock(PoseIntegrator integrator, BodySet active, int block, int substepIndex, boolean integrateKinematicVelocities, float substepDt) {
            for (int i = block * BODY_BLOCK_SIZE, end = Math.min(kinematicCount, i + BODY_BLOCK_SIZE); i < end; ++i) {
                if (substepIndex > 0)
                    integrator.integrateKinematicPoseAndVelocity(active, kinematicBodies[i], substepDt);
                else if (integrateKinematicVelocities)
                    integrator.integrateKinematicVelocity(active, kinematicBodies[i], substepDt);
            }
        }

        /** Integrates the dynamic bodies whose first constraint is in blocks [firstBlock, endBlock). */
        private void integrateBlockBodies(PoseIntegrator integrator, BodySet active, int firstBlock, int endBlock, int substepIndex, float substepDt) {
            for (int i = blockIntegrationStart[firstBlock], end = blockIntegrationStart[endBlock]; i < end; ++i) {
                if (substepIndex > 0)
                    integrator.integratePoseAndVelocity(active, integrationBodies[i], substepDt);
                else
                    integrator.integrateVelocity(active, integrationBodies[i], substepDt);
            }
        }

        private void executeStage(int stage, int worker, int workers, int stamp, TypeProcessor[] processors, PoseIntegrator integrator, BodySet active, int substepIndex,
                                  float substepDt, float inverseDt, boolean warmStart) {
            if (stageSequential[stage]) {
                // Batches that may share bodies (the fallback batch) or are too small to split: one worker, in order.
                if (worker == 0) {
                    for (int i = stageStart[stage]; i < stageStart[stage + 1]; ++i) {
                        ConstraintBatch batch = batches.get(i);
                        if (warmStart)
                            integrateBlockBodies(integrator, active, batchBlockStart[i], batchBlockStart[i + 1], substepIndex, substepDt);
                        for (int j = 0; j < batch.typeBatches.count; ++j) {
                            TypeBatch typeBatch = batch.typeBatches.get(j);
                            if (warmStart)
                                processors[typeBatch.typeId].warmStart(typeBatch, active, substepDt, inverseDt);
                            else
                                processors[typeBatch.typeId].solve(typeBatch, active, substepDt, inverseDt);
                        }
                    }
                }
                return;
            }
            int batchIndex = stageStart[stage];
            ConstraintBatch batch = batches.get(batchIndex);
            int first = batchBlockStart[batchIndex];
            int blockCount = batchBlockStart[batchIndex + 1] - first;
            // Own slice first, then the rest in order from the slice's end (wrapping), skipping claimed blocks.
            int sliceStart = (int) ((long) worker * blockCount / workers);
            for (int k = 0; k < blockCount; ++k) {
                int b = sliceStart + k;
                if (b >= blockCount)
                    b -= blockCount;
                int block = first + b;
                int previousStamp = blockClaim.get(block);
                if (previousStamp == stamp || !blockClaim.compareAndSet(block, previousStamp, stamp))
                    continue;
                TypeBatch typeBatch = batch.typeBatches.get(blockTypeBatch[block]);
                if (warmStart) {
                    integrateBlockBodies(integrator, active, block, block + 1, substepIndex, substepDt);
                    processors[typeBatch.typeId].warmStart(typeBatch, active, substepDt, inverseDt, blockStart[block], blockEnd[block]);
                }
                else
                    processors[typeBatch.typeId].solve(typeBatch, active, substepDt, inverseDt, blockStart[block], blockEnd[block]);
            }
        }
    }

    /** Integrates a constrained body at the start of a substep (bepu does this inside the warm start of its first constraint). */
    private static void integrateConstrainedBody(PoseIntegrator integrator, BodySet active, int bodyIndex, int substepIndex,
                                                 boolean integrateKinematicVelocities, float substepDt) {
        if (active.constraints[bodyIndex].count == 0)
            return;
        if (Bodies.isKinematic(active.localInertias[bodyIndex])) {
            if (substepIndex > 0)
                integrator.integrateKinematicPoseAndVelocity(active, bodyIndex, substepDt);
            else if (integrateKinematicVelocities)
                integrator.integrateKinematicVelocity(active, bodyIndex, substepDt);
            active.worldInertias[bodyIndex].setZero();
        } else if (substepIndex > 0) {
            integrator.integratePoseAndVelocity(active, bodyIndex, substepDt);
        } else {
            integrator.integrateVelocity(active, bodyIndex, substepDt);
        }
    }

    // -------------------------------------------------------------------------------------------------------------
    // Sleeping sets
    // -------------------------------------------------------------------------------------------------------------

    /** A constraint removed from the batches while its island sleeps. Bodies are referenced by handle. */
    static final class SleepingConstraint {
        final int handle;
        final int typeId;
        final int[] bodyHandles;
        final float[] prestep;
        final float[] impulses;

        SleepingConstraint(int handle, int typeId, int[] bodyHandles, float[] prestep, float[] impulses) {
            this.handle = handle;
            this.typeId = typeId;
            this.bodyHandles = bodyHandles;
            this.prestep = prestep;
            this.impulses = impulses;
        }

        /** Creates a one constraint type batch holding a copy of this constraint's data (for description access). */
        TypeBatch toTypeBatch(TypeProcessor processor) {
            TypeBatch view = new TypeBatch(processor, 1);
            view.allocate(handle);
            System.arraycopy(prestep, 0, view.prestep, 0, prestep.length);
            System.arraycopy(impulses, 0, view.accumulatedImpulses, 0, impulses.length);
            return view;
        }
    }

    /** Sleeping constraint lists by set index; index 0 is unused (active constraints live in {@link #batches}). */
    @SuppressWarnings("unchecked")
    java.util.ArrayList<SleepingConstraint>[] sleepingSets = new java.util.ArrayList[2];
    IslandAwakener awakener;

    void ensureSetCapacity(int setCount) {
        if (setCount > sleepingSets.length)
            sleepingSets = Arrays.copyOf(sleepingSets, Math.max(setCount, sleepingSets.length * 2));
    }

    /** Number of constraints in a sleeping set. */
    public int getSleepingConstraintCount(int setIndex) {
        var list = setIndex > 0 && setIndex < sleepingSets.length ? sleepingSets[setIndex] : null;
        return list == null ? 0 : list.size();
    }

    /** Moves an active constraint into a sleeping set. Its bodies must still be in the active set. */
    void sleepConstraint(int handle, int setIndex) {
        ensureSetCapacity(setIndex + 1);
        if (sleepingSets[setIndex] == null)
            sleepingSets[setIndex] = new java.util.ArrayList<>();
        TypeBatch typeBatch = getTypeBatchForConstraint(handle);
        int index = handleToIndexInTypeBatch[handle];
        int bodyCount = typeBatch.bodiesPerConstraint;
        int[] bodyHandles = new int[bodyCount];
        BodySet active = bodies.sets[0];
        for (int i = 0; i < bodyCount; ++i)
            bodyHandles[i] = active.indexToHandle[typeBatch.bodyReferences[index * bodyCount + i]];
        float[] prestep = Arrays.copyOfRange(typeBatch.prestep, index * typeBatch.prestepStride, (index + 1) * typeBatch.prestepStride);
        float[] impulses = Arrays.copyOfRange(typeBatch.accumulatedImpulses, index * typeBatch.impulseStride, (index + 1) * typeBatch.impulseStride);
        int typeId = typeBatch.typeId;
        removeFromBatch(handle);
        var list = sleepingSets[setIndex];
        handleToSetIndex[handle] = setIndex;
        handleToTypeId[handle] = typeId;
        handleToIndexInTypeBatch[handle] = list.size();
        list.add(new SleepingConstraint(handle, typeId, bodyHandles, prestep, impulses));
    }

    /** Returns every constraint of a sleeping set to the batches. The set's bodies must already be active. */
    void awakenSet(int setIndex) {
        var list = setIndex < sleepingSets.length ? sleepingSets[setIndex] : null;
        if (list == null)
            return;
        for (SleepingConstraint record : list) {
            TypeBatch typeBatch = insert(record.handle, record.bodyHandles, record.bodyHandles.length, typeProcessors[record.typeId]);
            int index = handleToIndexInTypeBatch[record.handle];
            System.arraycopy(record.prestep, 0, typeBatch.prestep, index * typeBatch.prestepStride, record.prestep.length);
            System.arraycopy(record.impulses, 0, typeBatch.accumulatedImpulses, index * typeBatch.impulseStride, record.impulses.length);
        }
        sleepingSets[setIndex] = null;
    }

    public void clear() {
        batches.clear();
        batchReferencedHandles.clear();
        Arrays.fill(handleToBatchIndex, -1);
        Arrays.fill(handleToSetIndex, -1);
        Arrays.fill(sleepingSets, null);
        handlePool.clear();
    }
}

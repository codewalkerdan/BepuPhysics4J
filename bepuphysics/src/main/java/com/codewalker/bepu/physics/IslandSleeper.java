package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.physics.collisiondetection.NarrowPhase;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IdPool;
import com.codewalker.bepu.utilities.collections.IndexSet;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.ArrayList;
import java.util.List;

/**
 * Finds islands of bodies connected by constraints whose members are all sleep candidates and moves them into
 * sleeping sets. Port of BepuPhysics.IslandSleeper (single threaded, same scheduling heuristics).
 * <p>
 * Each frame a small fraction of the active bodies is used as traversal starting points. A traversal walks the
 * constraint graph (through kinematic bodies too, as bepu does) and gives up as soon as it finds a body that is not a
 * sleep candidate.
 */
public final class IslandSleeper {
    private final Bodies bodies;
    private final Solver solver;
    private final BroadPhase broadPhase;
    private NarrowPhase narrowPhase;
    private final IdPool setIdPool = new IdPool(16);
    private int scheduleOffset;

    /** Fraction of active bodies used as traversal starting points per frame. */
    public float testedFractionPerFrame = 0.01f;
    /** Fraction of active bodies that may be put to sleep per frame before the sleeper stops for the frame. */
    public float targetSleptFraction = 0.005f;
    /** Fraction of active bodies that may be traversed per frame before the sleeper stops for the frame. */
    public float targetTraversedFraction = 0.01f;

    private final Vector3 min = new Vector3();
    private final Vector3 max = new Vector3();
    private final int[] movedHandle = new int[1];

    IslandSleeper(Bodies bodies, Solver solver, BroadPhase broadPhase) {
        this.bodies = bodies;
        this.solver = solver;
        this.broadPhase = broadPhase;
        // Set 0 is the active set.
        setIdPool.take();
    }

    void initialize(NarrowPhase narrowPhase) {
        this.narrowPhase = narrowPhase;
    }

    void returnSetIndex(int setIndex) {
        setIdPool.returnId(setIndex);
    }

    void clear() {
        setIdPool.clear();
        setIdPool.take();
        scheduleOffset = 0;
    }

    private record Island(int[] bodyHandles, int[] constraintHandles) {
    }

    // Traversal scratch reused across frames (bepu takes these from its pool). Only the bits a traversal set are
    // cleared afterwards, so a frame costs what it touches rather than the size of the scene.
    private final IndexSet previouslyTraversed = new IndexSet(64), consideredBodies = new IndexSet(64), consideredConstraints = new IndexSet(64);
    private final IntList traversedBodies = new IntList(64), stack = new IntList(16);
    private final IntList bodyIndices = new IntList(32), constraintHandles = new IntList(32);
    private final java.util.List<Island> islands = new java.util.ArrayList<>();
    private int[] starts = new int[16];

    /** Tests a fraction of the active bodies and sleeps qualifying islands. Port of IslandSleeper.Update. */
    public void update() {
        BodySet active = bodies.sets[0];
        if (active.count == 0)
            return;
        int candidateCount = (int) Math.max(1, active.count * testedFractionPerFrame);
        if (starts.length < candidateCount)
            starts = new int[Math.max(candidateCount, starts.length * 2)];
        int[] starts = this.starts;
        int spacing = active.count / candidateCount;
        if (scheduleOffset > active.count)
            scheduleOffset = 0;
        int index = scheduleOffset;
        for (int i = 0; i < candidateCount; ++i) {
            if (index >= active.count)
                index -= active.count;
            starts[i] = index;
            index += spacing;
        }
        ++scheduleOffset;
        sleep(starts, candidateCount, (int) Math.ceil(active.count * targetSleptFraction), (int) Math.ceil(active.count * targetTraversedFraction), false);
    }

    /**
     * Forces the island containing the active body to sleep, regardless of sleep candidacy.
     * Port of IslandSleeper.Sleep(int bodyIndex).
     */
    public void sleep(int activeBodyIndex) {
        sleep(new int[]{activeBodyIndex}, 1, Integer.MAX_VALUE, Integer.MAX_VALUE, true);
    }

    private void sleep(int[] traversalStarts, int startCount, int targetSleptBodyCount, int targetTraversedBodyCount, boolean force) {
        BodySet active = bodies.sets[0];
        islands.clear();
        int traversed = 0, slept = 0;
        for (int s = 0; s < startCount; ++s) {
            int start = traversalStarts[s];
            if (traversed >= Math.max(1, targetTraversedBodyCount) || slept >= Math.max(1, targetSleptBodyCount))
                break;
            bodyIndices.clear();
            constraintHandles.clear();
            if (collectIsland(start, previouslyTraversed, force, bodyIndices, constraintHandles)) {
                slept += bodyIndices.count;
                // Convert to handles now: body indices change as soon as the first island is moved.
                int[] handles = new int[bodyIndices.count];
                for (int i = 0; i < handles.length; ++i)
                    handles[i] = active.indexToHandle[bodyIndices.span[i]];
                islands.add(new Island(handles, constraintHandles.toArray()));
            }
            traversed += bodyIndices.count;
        }
        for (int i = 0; i < traversedBodies.count; ++i)
            previouslyTraversed.remove(traversedBodies.span[i]);
        traversedBodies.clear();
        for (Island island : islands)
            sleepIsland(island);
        islands.clear();
    }

    /** Port of IslandSleeper.CollectIsland with the TraversalTest/SleepPredicate (or forced) predicate. */
    private boolean collectIsland(int startIndex, IndexSet previouslyTraversed, boolean force, IntList bodyIndices, IntList constraintHandles) {
        boolean collected = traverseIsland(startIndex, previouslyTraversed, force, bodyIndices, constraintHandles);
        // Every body and constraint marked as considered was also listed, so clearing those bits resets the sets.
        for (int i = 0; i < bodyIndices.count; ++i)
            consideredBodies.remove(bodyIndices.span[i]);
        for (int i = 0; i < constraintHandles.count; ++i)
            consideredConstraints.remove(constraintHandles.span[i]);
        stack.clear();
        return collected;
    }

    private boolean traverseIsland(int startIndex, IndexSet previouslyTraversed, boolean force, IntList bodyIndices, IntList constraintHandles) {
        BodySet active = bodies.sets[0];
        if (!pushBody(startIndex, consideredBodies, previouslyTraversed, force, bodyIndices, stack))
            return false;
        while (stack.count > 0) {
            int bodyIndex = stack.pop();
            IntList list = active.constraints[bodyIndex];
            for (int i = 0; i < list.count; i += 2) {
                int handle = list.span[i];
                if (consideredConstraints.contains(handle))
                    continue;
                constraintHandles.add(handle);
                consideredConstraints.add(handle);
                TypeBatch typeBatch = solver.getTypeBatchForConstraint(handle);
                int base = solver.getIndexInTypeBatch(handle) * typeBatch.bodiesPerConstraint;
                for (int j = 0; j < typeBatch.bodiesPerConstraint; ++j) {
                    int connected = typeBatch.bodyReferences[base + j];
                    if (connected != bodyIndex && !pushBody(connected, consideredBodies, previouslyTraversed, force, bodyIndices, stack))
                        return false;
                }
            }
        }
        return true;
    }

    private boolean pushBody(int bodyIndex, IndexSet consideredBodies, IndexSet previouslyTraversed, boolean force, IntList bodyIndices, IntList stack) {
        if (consideredBodies.contains(bodyIndex))
            return true;
        // TraversalTest: a body already traversed this frame (by a failed or collected island) disqualifies the island.
        if (previouslyTraversed.contains(bodyIndex))
            return false;
        previouslyTraversed.add(bodyIndex);
        traversedBodies.add(bodyIndex);
        if (!force && !bodies.sets[0].activity[bodyIndex].sleepCandidate)
            return false;
        bodyIndices.add(bodyIndex);
        consideredBodies.add(bodyIndex);
        stack.add(bodyIndex);
        return true;
    }

    private void sleepIsland(Island island) {
        int setIndex = setIdPool.take();
        bodies.ensureSetCapacity(setIndex + 1);
        solver.ensureSetCapacity(setIndex + 1);
        // Pair cache entries are keyed by constraint handle, so move them before the constraints leave the solver.
        narrowPhase.sleepPairs(setIndex, island.constraintHandles());
        for (int handle : island.constraintHandles())
            solver.sleepConstraint(handle, setIndex);
        BodySet active = bodies.sets[0];
        BodySet sleeping = new BodySet(island.bodyHandles().length);
        bodies.sets[setIndex] = sleeping;
        for (int handle : island.bodyHandles()) {
            int index = bodies.handleToIndex[handle];
            int k = sleeping.transferFrom(active, index);
            Collidable collidable = sleeping.collidables[k];
            // Register the body in its new set first so the broad phase leaf listener resolves it correctly.
            bodies.handleToSetIndex[handle] = setIndex;
            bodies.handleToIndex[handle] = k;
            if (collidable.shape.exists()) {
                int activeIndex = collidable.broadPhaseIndex;
                broadPhase.getActiveBounds(activeIndex, min, max);
                int packed = broadPhase.activeLeaves[activeIndex];
                collidable.broadPhaseIndex = -1;
                broadPhase.removeActiveAt(activeIndex);
                collidable.broadPhaseIndex = broadPhase.addStatic(packed, min, max);
            }
            if (active.removeAt(index, movedHandle)) {
                bodies.handleToIndex[movedHandle[0]] = index;
                solver.updateForBodyMemoryMove(active.count, index);
            }
        }
    }
}

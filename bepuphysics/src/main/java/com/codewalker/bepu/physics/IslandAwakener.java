package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.physics.collisiondetection.NarrowPhase;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

/**
 * Wakes sleeping islands: moves their bodies back into the active set, their collidables from the static tree back
 * into the active tree, their constraints back into the solver batches and their pair cache entries back into the
 * live pair cache. Port of BepuPhysics.IslandAwakener (single threaded).
 */
public final class IslandAwakener {
    private final Bodies bodies;
    private final Solver solver;
    private final BroadPhase broadPhase;
    private NarrowPhase narrowPhase;
    private IslandSleeper sleeper;
    private final Vector3 min = new Vector3();
    private final Vector3 max = new Vector3();
    private final IntList scratchSets = new IntList(4);

    IslandAwakener(Bodies bodies, Solver solver, BroadPhase broadPhase) {
        this.bodies = bodies;
        this.solver = solver;
        this.broadPhase = broadPhase;
    }

    void initialize(NarrowPhase narrowPhase, IslandSleeper sleeper) {
        this.narrowPhase = narrowPhase;
        this.sleeper = sleeper;
    }

    /** Wakes the island containing the body, if it sleeps. */
    public void awakenBody(int bodyHandle) {
        awakenSet(bodies.handleToSetIndex[bodyHandle]);
    }

    public void awakenBody(BodyHandle bodyHandle) {
        bodies.validateExistingHandle(bodyHandle.value());
        awakenBody(bodyHandle.value());
    }

    /** Wakes the island containing the constraint, if it sleeps. */
    public void awakenConstraint(int constraintHandle) {
        awakenSet(solver.getConstraintSetIndex(constraintHandle));
    }

    /** Wakes the given set. Set 0 (the active set) and unused sets are ignored. */
    public void awakenSet(int setIndex) {
        if (setIndex <= 0 || setIndex >= bodies.sets.length || bodies.sets[setIndex] == null)
            return;
        BodySet sleeping = bodies.sets[setIndex];
        BodySet active = bodies.sets[0];
        for (int k = 0; k < sleeping.count; ++k) {
            int handle = sleeping.indexToHandle[k];
            int index = active.transferFrom(sleeping, k);
            bodies.handleToSetIndex[handle] = 0;
            bodies.handleToIndex[handle] = index;
            // Give the body a fresh start so it does not fall asleep again immediately.
            BodyActivity activity = active.activity[index];
            activity.timestepsUnderThresholdCount = 0;
            activity.sleepCandidate = false;
            BodyInertia local = active.localInertias[index];
            BodyInertia world = active.worldInertias[index];
            PoseIntegration.rotateInverseInertia(local.inverseInertiaTensor, active.poses[index].orientation, world.inverseInertiaTensor);
            world.inverseMass = local.inverseMass;
            Collidable collidable = active.collidables[index];
            if (collidable.shape.exists()) {
                int staticIndex = collidable.broadPhaseIndex;
                broadPhase.getStaticBounds(staticIndex, min, max);
                int packed = broadPhase.staticLeaves[staticIndex];
                // The leaf move listener may need to fix a moved leaf; the moving body is already registered as active.
                collidable.broadPhaseIndex = -1;
                broadPhase.removeStaticAt(staticIndex);
                collidable.broadPhaseIndex = broadPhase.addActive(packed, min, max);
            }
        }
        solver.awakenSet(setIndex);
        narrowPhase.awakenPairs(setIndex);
        bodies.sets[setIndex] = null;
        sleeper.returnSetIndex(setIndex);
    }

    /** Wakes every distinct set in the list. */
    public void awakenSets(IntList setIndices) {
        scratchSets.clear();
        for (int i = 0; i < setIndices.count; ++i) {
            int set = setIndices.span[i];
            if (set > 0 && !scratchSets.contains(set))
                scratchSets.add(set);
        }
        for (int i = 0; i < scratchSets.count; ++i)
            awakenSet(scratchSets.span[i]);
    }

    /** Wakes every sleeping body whose bounds overlap the box (used when statics change). */
    public void awakenBodiesInBounds(Vector3 boundsMin, Vector3 boundsMax) {
        IntList sets = new IntList(4);
        broadPhase.staticTree.getOverlaps(boundsMin, boundsMax, leafIndex -> {
            int packed = broadPhase.staticLeaves[leafIndex];
            if (com.codewalker.bepu.physics.collidables.CollidableReference.mobilityOf(packed) != com.codewalker.bepu.physics.collidables.CollidableMobility.STATIC) {
                int set = bodies.handleToSetIndex[com.codewalker.bepu.physics.collidables.CollidableReference.rawHandleOf(packed)];
                if (!sets.contains(set))
                    sets.add(set);
            }
        });
        awakenSets(sets);
    }
}

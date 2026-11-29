package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.Bodies;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Solver;
import com.codewalker.bepu.physics.Statics;
import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.contact.ContactConvexDescription;
import com.codewalker.bepu.physics.constraints.contact.ContactConvexTypeProcessor;
import com.codewalker.bepu.physics.constraints.contact.ContactNonconvexDescription;
import com.codewalker.bepu.physics.constraints.contact.ContactNonconvexTypeProcessor;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;

import com.codewalker.bepu.utilities.collections.IntList;

import java.util.ArrayList;
import java.util.Arrays;

/**
 * Turns broad phase overlaps into contact manifolds and contact constraints. Port of
 * BepuPhysics.CollisionDetection.NarrowPhase&lt;TCallbacks&gt; (single threaded, executed immediately per overlap).
 * Convex pairs go straight to the {@link CollisionTaskRegistry}; pairs with compounds or meshes go through
 * {@link CompoundCollisions}.
 */
public final class NarrowPhase {
    final Bodies bodies;
    final Statics statics;
    final Shapes shapes;
    final Solver solver;
    public final INarrowPhaseCallbacks callbacks;
    public final CollisionTaskRegistry collisionTaskRegistry;
    public final PairCache pairCache = new PairCache();

    private int frameIndex;
    private long[] constraintToPairKey = new long[256];
    private boolean[] constraintHasPair = new boolean[256];

    private final FloatRef speculativeMargin = new FloatRef();
    private final ConvexContactManifold manifold = new ConvexContactManifold();
    private final PairMaterialProperties material = new PairMaterialProperties();
    private final Vector3 offsetB = new Vector3();
    private final ContactConvexDescription[] oneBodyDescriptions = new ContactConvexDescription[4];
    private final ContactConvexDescription[] twoBodyDescriptions = new ContactConvexDescription[4];
    private final ContactNonconvexDescription[] oneBodyNonconvexDescriptions = new ContactNonconvexDescription[3];
    private final ContactNonconvexDescription[] twoBodyNonconvexDescriptions = new ContactNonconvexDescription[3];
    private CompoundCollisions compoundCollisions;
    private float dt;
    private final Vector3 relativeLinearVelocityA = new Vector3();
    private final BodyVelocity zeroVelocity = new BodyVelocity();
    private final int[] newFeatureIds = new int[4];
    private final float[] oldImpulses = new float[4];
    private final float[] newImpulses = new float[4];
    private final int[] bodyHandles = new int[2];

    /** Pair cache entries whose constraints belong to a sleeping island, by set index. Port of PairCache.SleepingSets. */
    private ArrayList<SleepingPair>[] sleepingPairs = newSleepingArray(4);
    /** Sets that must be woken at the end of overlap dispatch because a new constraint touches them. */
    private final IntList pendingSetAwakenings = new IntList(8);
    /** Pairs (packed A, packed B) deferred until their sleeping sets are woken. */
    private final ArrayList<Long> deferredPairs = new ArrayList<>();
    private boolean dispatching;
    /** Wakes sleeping sets; installed by the Simulation. */
    private java.util.function.Consumer<IntList> setAwakener;

    private record SleepingPair(long pairKey, int constraintHandle, int[] featureIds, int featureCount) {
    }

    @SuppressWarnings("unchecked")
    private static ArrayList<SleepingPair>[] newSleepingArray(int n) {
        return new ArrayList[n];
    }

    public void setSetAwakener(java.util.function.Consumer<IntList> awakener) {
        this.setAwakener = awakener;
    }

    public NarrowPhase(Bodies bodies, Statics statics, Shapes shapes, Solver solver, INarrowPhaseCallbacks callbacks, CollisionTaskRegistry registry) {
        this.bodies = bodies;
        this.statics = statics;
        this.shapes = shapes;
        this.solver = solver;
        this.callbacks = callbacks;
        this.collisionTaskRegistry = registry;
        for (int i = 0; i < 4; ++i) {
            oneBodyDescriptions[i] = new ContactConvexDescription(i + 1, false);
            twoBodyDescriptions[i] = new ContactConvexDescription(i + 1, true);
        }
        for (int i = 0; i < 3; ++i) {
            oneBodyNonconvexDescriptions[i] = new ContactNonconvexDescription(i + 2, false);
            twoBodyNonconvexDescriptions[i] = new ContactNonconvexDescription(i + 2, true);
        }
        compoundCollisions = new CompoundCollisions(registry, shapes);
        solver.setConstraintRemovedListener(this::onConstraintRemoved);
    }

    private void onConstraintRemoved(int handle) {
        if (handle < constraintHasPair.length && constraintHasPair[handle]) {
            constraintHasPair[handle] = false;
            int index = pairCache.indexOf(constraintToPairKey[handle]);
            if (index >= 0 && pairCache.getConstraintHandle(index) == handle)
                pairCache.setConstraintHandle(index, -1);
        }
    }

    private void trackConstraint(int handle, long pairKey) {
        if (handle >= constraintHasPair.length) {
            int n = Math.max(handle + 1, constraintHasPair.length * 2);
            constraintToPairKey = Arrays.copyOf(constraintToPairKey, n);
            constraintHasPair = Arrays.copyOf(constraintHasPair, n);
        }
        constraintToPairKey[handle] = pairKey;
        constraintHasPair[handle] = true;
    }

    /** Begins a new frame of overlap processing. */
    public void prepare(float dt) {
        this.dt = dt;
        ++frameIndex;
        dispatching = true;
    }

    /** Port of NarrowPhase.SortCollidableReferencesForPair: statics go to B, otherwise the lower body handle is A. */
    public static long sortForPair(int a, int b) {
        CollidableMobility aMobility = CollidableReference.mobilityOf(a);
        CollidableMobility bMobility = CollidableReference.mobilityOf(b);
        boolean swap = (aMobility != CollidableMobility.STATIC && bMobility != CollidableMobility.STATIC
                && CollidableReference.rawHandleOf(a) > CollidableReference.rawHandleOf(b)) || aMobility == CollidableMobility.STATIC;
        return swap ? CollidablePair.pack(b, a) : CollidablePair.pack(a, b);
    }

    /** Handles an overlap reported by the broad phase between two packed collidable references. */
    public void handleOverlap(int workerIndex, int packedA, int packedB) {
        long pairKey = sortForPair(packedA, packedB);
        int a = CollidablePair.unpackA(pairKey);
        int b = CollidablePair.unpackB(pairKey);
        boolean twoBodies = CollidableReference.mobilityOf(b) != CollidableMobility.STATIC;
        int handleA = CollidableReference.rawHandleOf(a);
        int handleB = CollidableReference.rawHandleOf(b);
        // One of the bodies may sleep: the active tree is tested against the static tree, which also holds sleeping bodies.
        int setIndexA = bodies.handleToSetIndex[handleA];
        BodySet setA = bodies.sets[setIndexA];
        int indexA = bodies.handleToIndex[handleA];
        Collidable collidableA = setA.collidables[indexA];
        RigidPose poseA = setA.poses[indexA];
        TypedIndex shapeIndexB;
        RigidPose poseB;
        float speculativeMarginB;
        int indexB = -1;
        int setIndexB = 0;
        BodySet setB = null;
        if (twoBodies) {
            setIndexB = bodies.handleToSetIndex[handleB];
            setB = bodies.sets[setIndexB];
            indexB = bodies.handleToIndex[handleB];
            Collidable collidableB = setB.collidables[indexB];
            speculativeMarginB = collidableB.speculativeMargin;
            shapeIndexB = collidableB.shape;
            poseB = setB.poses[indexB];
        } else {
            int staticIndex = statics.handleToIndex[handleB];
            speculativeMarginB = 0;
            shapeIndexB = statics.shapes[staticIndex];
            poseB = statics.poses[staticIndex];
        }
        speculativeMargin.value = collidableA.speculativeMargin + speculativeMarginB;
        CollidableReference referenceA = new CollidableReference(a);
        CollidableReference referenceB = new CollidableReference(b);
        if (!callbacks.allowContactGeneration(workerIndex, referenceA, referenceB, speculativeMargin))
            return;
        IShape shapeA = shapes.getShape(collidableA.shape.type(), collidableA.shape.index());
        IShape shapeB = shapes.getShape(shapeIndexB.type(), shapeIndexB.index());
        offsetB.sub(poseB.position, poseA.position);
        CollidablePair pair = new CollidablePair(referenceA, referenceB);
        IContactManifold pairManifold;
        if (shapeA instanceof IConvexShape convexA && shapeB instanceof IConvexShape convexB) {
            if (!collisionTaskRegistry.test(convexA, convexB, speculativeMargin.value, offsetB, poseA.orientation, poseB.orientation, manifold))
                return;
            pairManifold = manifold;
        } else {
            BodyVelocity velocityA = setA.velocities[indexA];
            BodyVelocity velocityB = twoBodies ? setB.velocities[indexB] : zeroVelocity;
            relativeLinearVelocityA.sub(velocityA.linear, velocityB.linear);
            ContinuousDetection continuityB = twoBodies ? setB.collidables[indexB].continuity : statics.continuity[statics.handleToIndex[handleB]];
            // Port of NarrowPhase.AddBatchEntries: passive/continuous collidables may expand their child queries beyond the margin.
            boolean allowExpansion = collidableA.continuity.allowExpansionBeyondSpeculativeMargin() || continuityB.allowExpansionBeyondSpeculativeMargin();
            float maximumExpansion = allowExpansion ? Float.MAX_VALUE : speculativeMargin.value;
            int worker = workerIndex;
            pairManifold = compoundCollisions.test(shapeA, shapeB, speculativeMargin.value, offsetB, poseA.orientation, poseB.orientation,
                    relativeLinearVelocityA, velocityA.angular, velocityB.angular, dt, maximumExpansion, new CompoundCollisions.ChildCallbacks() {
                        @Override
                        public boolean allowChild(int childIndexA, int childIndexB) {
                            return callbacks.allowContactGeneration(worker, pair, childIndexA, childIndexB);
                        }

                        @Override
                        public boolean configureChild(int childIndexA, int childIndexB, ConvexContactManifold childManifold) {
                            return callbacks.configureContactManifold(worker, pair, childIndexA, childIndexB, childManifold);
                        }
                    });
        }
        boolean allowConstraint = callbacks.configureContactManifold(workerIndex, pair, pairManifold, material);
        boolean anyDynamic = !Bodies.isKinematic(setA.localInertias[indexA]) || (twoBodies && !Bodies.isKinematic(setB.localInertias[indexB]));
        allowConstraint = allowConstraint && pairManifold.count() > 0 && anyDynamic;
        if (allowConstraint && setIndexA != setIndexB && twoBodies) {
            // A new constraint would connect an active body to a sleeping island. The island cannot be woken while the
            // broad phase trees are being traversed, so wake it after dispatch and retest the pair then (bepu's
            // PendingSetAwakenings). Outside dispatch the island can be woken right away.
            int sleepingSet = setIndexA > 0 ? setIndexA : setIndexB;
            if (dispatching) {
                pendingSetAwakenings.add(sleepingSet);
                deferredPairs.add(CollidablePair.pack(packedA, packedB));
                return;
            }
            IntList one = new IntList(1);
            one.add(sleepingSet);
            setAwakener.accept(one);
        }
        bodyHandles[0] = handleA;
        bodyHandles[1] = handleB;
        updateConstraint(pairKey, twoBodies, allowConstraint, pairManifold);
    }

    /** Port of NarrowPhase.RedistributeImpulses. */
    private static void redistributeImpulses(int oldContactCount, int[] oldFeatureIds, int oldFeatureOffset, float[] oldImpulses,
                                             int newContactCount, int[] newFeatureIds, float[] newImpulses) {
        int unmatchedCount = 0;
        for (int i = 0; i < newContactCount; ++i) {
            newImpulses[i] = -1;
            int featureId = newFeatureIds[i];
            for (int j = 0; j < oldContactCount; ++j) {
                if (oldFeatureIds[oldFeatureOffset + j] == featureId) {
                    newImpulses[i] = oldImpulses[j];
                    oldImpulses[j] = 0;
                    break;
                }
            }
            if (newImpulses[i] < 0)
                ++unmatchedCount;
        }
        if (unmatchedCount > 0) {
            float unmatchedImpulse = 0;
            for (int i = 0; i < oldContactCount; ++i)
                unmatchedImpulse += oldImpulses[i];
            float impulsePerUnmatched = unmatchedImpulse / unmatchedCount;
            for (int i = 0; i < newContactCount; ++i)
                if (newImpulses[i] < 0)
                    newImpulses[i] = impulsePerUnmatched;
        }
    }

    /**
     * Port of NarrowPhase.UpdateConstraintForManifold's type selection: convex manifolds (and nonconvex manifolds with a
     * single contact, using that contact's normal) become convex contact constraints, the rest nonconvex ones.
     */
    private com.codewalker.bepu.physics.constraints.IConstraintDescription buildDescription(boolean twoBodies, IContactManifold m) {
        int count = m.count();
        if (m.isConvex() || count == 1) {
            ContactConvexDescription description = twoBodies ? twoBodyDescriptions[count - 1] : oneBodyDescriptions[count - 1];
            for (int i = 0; i < count; ++i) {
                description.contacts[i].offsetA.set(m.getOffset(i));
                description.contacts[i].penetrationDepth = m.getDepth(i);
            }
            description.offsetB.set(m.getOffsetB());
            description.normal.set(m.getNormal(0));
            description.frictionCoefficient = material.frictionCoefficient;
            description.springSettings.set(material.contactSpringSettings);
            description.maximumRecoveryVelocity = material.maximumRecoveryVelocity;
            return description;
        }
        ContactNonconvexDescription description = twoBodies ? twoBodyNonconvexDescriptions[count - 2] : oneBodyNonconvexDescriptions[count - 2];
        for (int i = 0; i < count; ++i) {
            ContactNonconvexDescription.Contact c = description.contacts[i];
            c.offsetA.set(m.getOffset(i));
            c.normal.set(m.getNormal(i));
            c.penetrationDepth = m.getDepth(i);
        }
        description.offsetB.set(m.getOffsetB());
        description.frictionCoefficient = material.frictionCoefficient;
        description.springSettings.set(material.contactSpringSettings);
        description.maximumRecoveryVelocity = material.maximumRecoveryVelocity;
        return description;
    }

    /** Index of a contact's penetration impulse within a contact constraint's accumulated impulses. */
    private static int penetrationImpulseIndex(int constraintTypeId, int contactIndex) {
        return ContactNonconvexTypeProcessor.isNonconvexContactType(constraintTypeId)
                ? ContactNonconvexTypeProcessor.penetrationImpulseIndex(contactIndex)
                : ContactConvexTypeProcessor.penetrationImpulseIndex(contactIndex);
    }

    private void writePenetrationImpulses(int constraintHandle, int count) {
        TypeBatch typeBatch = solver.getTypeBatchForConstraint(constraintHandle);
        int typeId = solver.getConstraintTypeId(constraintHandle);
        int base = solver.getIndexInTypeBatch(constraintHandle) * typeBatch.impulseStride;
        for (int i = 0; i < count; ++i)
            typeBatch.accumulatedImpulses[base + penetrationImpulseIndex(typeId, i)] = newImpulses[i];
    }

    private void updateConstraint(long pairKey, boolean twoBodies, boolean allowConstraint, IContactManifold manifold) {
        int index = pairCache.indexOf(pairKey);
        int oldHandle = index >= 0 ? pairCache.getConstraintHandle(index) : -1;
        if (!allowConstraint) {
            if (oldHandle >= 0)
                solver.remove(new ConstraintHandle(oldHandle));
            if (index < 0)
                index = pairCache.add(pairKey, -1);
            pairCache.setConstraintHandle(index, -1);
            pairCache.featureCounts[index] = 0;
            pairCache.freshness[index] = frameIndex;
            return;
        }
        int newCount = manifold.count();
        for (int i = 0; i < newCount; ++i)
            newFeatureIds[i] = manifold.getFeatureId(i);
        com.codewalker.bepu.physics.constraints.IConstraintDescription description = buildDescription(twoBodies, manifold);
        int newTypeId = description.constraintTypeId();
        int newHandle;
        if (oldHandle >= 0) {
            TypeBatch oldBatch = solver.getTypeBatchForConstraint(oldHandle);
            int oldBase = solver.getIndexInTypeBatch(oldHandle) * oldBatch.impulseStride;
            int oldCount = pairCache.featureCounts[index];
            int oldTypeId = solver.getConstraintTypeId(oldHandle);
            for (int i = 0; i < oldCount; ++i)
                oldImpulses[i] = oldBatch.accumulatedImpulses[oldBase + penetrationImpulseIndex(oldTypeId, i)];
            redistributeImpulses(oldCount, pairCache.featureIds, index * 4, oldImpulses, newCount, newFeatureIds, newImpulses);
            if (solver.getConstraintTypeId(oldHandle) == newTypeId) {
                newHandle = oldHandle;
                solver.applyDescriptionWithoutWaking(oldHandle, description);
                writePenetrationImpulses(newHandle, newCount);
            } else {
                newHandle = solver.add(bodyHandles, twoBodies ? 2 : 1, description).value();
                writePenetrationImpulses(newHandle, newCount);
                solver.remove(new ConstraintHandle(oldHandle));
                trackConstraint(newHandle, pairKey);
            }
        } else {
            Arrays.fill(newImpulses, 0);
            newHandle = solver.add(bodyHandles, twoBodies ? 2 : 1, description).value();
            trackConstraint(newHandle, pairKey);
            if (index < 0)
                index = pairCache.add(pairKey, newHandle);
        }
        // The removal listener may have modified the entry; index stays valid because entries are only removed in flush.
        pairCache.setConstraintHandle(index, newHandle);
        pairCache.featureCounts[index] = newCount;
        for (int i = 0; i < newCount; ++i)
            pairCache.featureIds[index * 4 + i] = newFeatureIds[i];
        pairCache.freshness[index] = frameIndex;
    }

    /** Removes pairs (and their constraints) that were not updated during this frame. Port of PairCache stale removal. */
    public void flush() {
        dispatching = false;
        if (pendingSetAwakenings.count > 0) {
            // Woken pair cache entries are marked fresh, so the stale removal below keeps them.
            setAwakener.accept(pendingSetAwakenings);
            pendingSetAwakenings.clear();
            for (long pair : deferredPairs) {
                handleOverlap(0, CollidablePair.unpackA(pair), CollidablePair.unpackB(pair));
            }
            deferredPairs.clear();
        }
        for (int i = pairCache.count() - 1; i >= 0; --i) {
            if (pairCache.freshness[i] != frameIndex) {
                int handle = pairCache.getConstraintHandle(i);
                if (handle >= 0)
                    solver.remove(new ConstraintHandle(handle));
                pairCache.removeAt(i);
            }
        }
    }

    /**
     * Moves the pair cache entries of the given (still active) constraints into the sleeping set's storage.
     * Port of PairCache.SleepTypeBatchPairs.
     */
    public void sleepPairs(int setIndex, int[] constraintHandles) {
        if (setIndex >= sleepingPairs.length)
            sleepingPairs = Arrays.copyOf(sleepingPairs, Math.max(setIndex + 1, sleepingPairs.length * 2));
        ArrayList<SleepingPair> list = new ArrayList<>(constraintHandles.length);
        for (int handle : constraintHandles) {
            if (handle >= constraintHasPair.length || !constraintHasPair[handle])
                continue; // Not a contact constraint.
            long key = constraintToPairKey[handle];
            int index = pairCache.indexOf(key);
            if (index < 0)
                continue;
            int count = pairCache.featureCounts[index];
            list.add(new SleepingPair(key, handle, Arrays.copyOfRange(pairCache.featureIds, index * 4, index * 4 + 4), count));
            pairCache.removeAt(index);
        }
        sleepingPairs[setIndex] = list;
    }

    /** Restores the pair cache entries of a woken set, marking them fresh for the current frame. */
    public void awakenPairs(int setIndex) {
        if (setIndex >= sleepingPairs.length || sleepingPairs[setIndex] == null)
            return;
        for (SleepingPair pair : sleepingPairs[setIndex]) {
            int index = pairCache.add(pair.pairKey(), pair.constraintHandle());
            System.arraycopy(pair.featureIds(), 0, pairCache.featureIds, index * 4, 4);
            pairCache.featureCounts[index] = pair.featureCount();
            pairCache.freshness[index] = frameIndex;
        }
        sleepingPairs[setIndex] = null;
    }

    /** Number of pair cache entries stored for sleeping sets. */
    public int getSleepingPairCount() {
        int count = 0;
        for (ArrayList<SleepingPair> list : sleepingPairs)
            if (list != null)
                count += list.size();
        return count;
    }

    public void clear() {
        pairCache.clear();
        Arrays.fill(constraintHasPair, false);
        Arrays.fill(sleepingPairs, null);
        pendingSetAwakenings.clear();
        deferredPairs.clear();
        dispatching = false;
    }
}

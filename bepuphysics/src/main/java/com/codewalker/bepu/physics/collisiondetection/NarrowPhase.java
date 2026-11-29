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
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Arrays;

/**
 * Turns broad phase overlaps into contact manifolds and contact constraints. Port of the convex path of
 * BepuPhysics.CollisionDetection.NarrowPhase&lt;TCallbacks&gt; (single threaded, executed immediately per overlap).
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
    private final float[] oldImpulses = new float[4];
    private final float[] newImpulses = new float[4];
    private final int[] bodyHandles = new int[2];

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
        ++frameIndex;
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
        BodySet set = bodies.sets[0];
        int handleA = CollidableReference.rawHandleOf(a);
        int handleB = CollidableReference.rawHandleOf(b);
        int indexA = bodies.handleToIndex[handleA];
        Collidable collidableA = set.collidables[indexA];
        RigidPose poseA = set.poses[indexA];
        TypedIndex shapeIndexB;
        RigidPose poseB;
        float speculativeMarginB;
        int indexB = -1;
        if (twoBodies) {
            indexB = bodies.handleToIndex[handleB];
            Collidable collidableB = set.collidables[indexB];
            speculativeMarginB = collidableB.speculativeMargin;
            shapeIndexB = collidableB.shape;
            poseB = set.poses[indexB];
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
        if (!(shapeA instanceof IConvexShape convexA) || !(shapeB instanceof IConvexShape convexB))
            return; // Compounds and meshes are not ported yet.
        offsetB.sub(poseB.position, poseA.position);
        if (!collisionTaskRegistry.test(convexA, convexB, speculativeMargin.value, offsetB, poseA.orientation, poseB.orientation, manifold))
            return;
        CollidablePair pair = new CollidablePair(referenceA, referenceB);
        boolean allowConstraint = callbacks.configureContactManifold(workerIndex, pair, manifold, material);
        boolean anyDynamic = !Bodies.isKinematic(set.localInertias[indexA]) || (twoBodies && !Bodies.isKinematic(set.localInertias[indexB]));
        allowConstraint = allowConstraint && manifold.count > 0 && anyDynamic;
        bodyHandles[0] = handleA;
        bodyHandles[1] = handleB;
        updateConstraint(pairKey, twoBodies, allowConstraint);
    }

    /** Port of NarrowPhase.RedistributeImpulses. */
    private static void redistributeImpulses(int oldContactCount, int[] oldFeatureIds, int oldFeatureOffset, float[] oldImpulses,
                                             int newContactCount, ConvexContactManifold manifold, float[] newImpulses) {
        int unmatchedCount = 0;
        for (int i = 0; i < newContactCount; ++i) {
            newImpulses[i] = -1;
            int featureId = manifold.contacts[i].featureId;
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

    private ContactConvexDescription buildDescription(boolean twoBodies) {
        int count = manifold.count;
        ContactConvexDescription description = twoBodies ? twoBodyDescriptions[count - 1] : oneBodyDescriptions[count - 1];
        for (int i = 0; i < count; ++i) {
            ConvexContactManifold.Contact c = manifold.contacts[i];
            description.contacts[i].offsetA.set(c.offset);
            description.contacts[i].penetrationDepth = c.depth;
        }
        description.offsetB.set(manifold.offsetB);
        description.normal.set(manifold.normal);
        description.frictionCoefficient = material.frictionCoefficient;
        description.springSettings.set(material.contactSpringSettings);
        description.maximumRecoveryVelocity = material.maximumRecoveryVelocity;
        return description;
    }

    private void writePenetrationImpulses(int constraintHandle, int count) {
        TypeBatch typeBatch = solver.getTypeBatchForConstraint(constraintHandle);
        int base = solver.getIndexInTypeBatch(constraintHandle) * typeBatch.impulseStride;
        for (int i = 0; i < count; ++i)
            typeBatch.accumulatedImpulses[base + 2 + i] = newImpulses[i];
    }

    private void updateConstraint(long pairKey, boolean twoBodies, boolean allowConstraint) {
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
        int newCount = manifold.count;
        ContactConvexDescription description = buildDescription(twoBodies);
        int newTypeId = description.constraintTypeId();
        int newHandle;
        if (oldHandle >= 0) {
            TypeBatch oldBatch = solver.getTypeBatchForConstraint(oldHandle);
            int oldBase = solver.getIndexInTypeBatch(oldHandle) * oldBatch.impulseStride;
            int oldCount = pairCache.featureCounts[index];
            for (int i = 0; i < oldCount; ++i)
                oldImpulses[i] = oldBatch.accumulatedImpulses[oldBase + 2 + i];
            redistributeImpulses(oldCount, pairCache.featureIds, index * 4, oldImpulses, newCount, manifold, newImpulses);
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
            pairCache.featureIds[index * 4 + i] = manifold.contacts[i].featureId;
        pairCache.freshness[index] = frameIndex;
    }

    /** Removes pairs (and their constraints) that were not updated during this frame. Port of PairCache stale removal. */
    public void flush() {
        for (int i = pairCache.count() - 1; i >= 0; --i) {
            if (pairCache.freshness[i] != frameIndex) {
                int handle = pairCache.getConstraintHandle(i);
                if (handle >= 0)
                    solver.remove(new ConstraintHandle(handle));
                pairCache.removeAt(i);
            }
        }
    }

    public void clear() {
        pairCache.clear();
        Arrays.fill(constraintHasPair, false);
    }
}

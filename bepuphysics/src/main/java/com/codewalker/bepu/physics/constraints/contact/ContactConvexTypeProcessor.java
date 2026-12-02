package com.codewalker.bepu.physics.constraints.contact;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.constraints.Helpers;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Convex contact manifold constraint with 1-4 contacts against one body (a static) or two bodies.
 * Generalizes bepu's generated Contact1OneBody..Contact4OneBody and Contact1..Contact4 type processors
 * (ContactConvexTypes.cs); type ids match bepu: {@code (contactCount - 1) | (twoBody ? 4 : 0)}.
 * <p>
 * Prestep layout per constraint: for each contact {offsetA.xyz, depth}, then (two body only) offsetB.xyz, then
 * normal.xyz, frictionCoefficient, spring angularFrequency, spring twiceDampingRatio, maximumRecoveryVelocity.
 * Accumulated impulse layout: tangent.xy, penetration[contactCount], twist.
 */
public final class ContactConvexTypeProcessor extends TypeProcessor {
    public final int contactCount;
    public final boolean twoBody;
    final int offsetBIndex;
    final int normalIndex;
    final int frictionIndex;

    public static int typeIdFor(int contactCount, boolean twoBody) {
        return (contactCount - 1) | (twoBody ? 4 : 0);
    }

    public static int prestepStrideFor(int contactCount, boolean twoBody) {
        return contactCount * 4 + (twoBody ? 3 : 0) + 3 + 4;
    }

    public ContactConvexTypeProcessor(int contactCount, boolean twoBody) {
        super(typeIdFor(contactCount, twoBody), twoBody ? 2 : 1, prestepStrideFor(contactCount, twoBody), contactCount + 3);
        if (contactCount < 1 || contactCount > 4)
            throw new IllegalArgumentException("Convex contact constraints support 1 to 4 contacts.");
        this.contactCount = contactCount;
        this.twoBody = twoBody;
        offsetBIndex = contactCount * 4;
        normalIndex = offsetBIndex + (twoBody ? 3 : 0);
        frictionIndex = normalIndex + 3;
    }

    /** Index of penetration impulse i within a constraint's accumulated impulses. */
    public static int penetrationImpulseIndex(int contactIndex) {
        return 2 + contactIndex;
    }

    public int twistImpulseIndex() {
        return 2 + contactCount;
    }

    private final ContactSolverMath math = new ContactSolverMath();
    private final Vector3[] offsetsA = {new Vector3(), new Vector3(), new Vector3(), new Vector3()};
    private final float[] depths = new float[4];
    private final Vector3 offsetB = new Vector3();
    private final Vector3 normal = new Vector3();
    private final Vector3 x = new Vector3();
    private final Vector3 z = new Vector3();
    private final Vector3 contactOffsetB = new Vector3();
    private final Vector3 centerA = new Vector3();
    private final Vector3 centerB = new Vector3();
    private final SpringSettings.Springiness springiness = new SpringSettings.Springiness();
    private final BodyInertia zeroInertia = new BodyInertia();
    private final BodyVelocity dummyVelocity = new BodyVelocity();

    private void load(float[] p, int base) {
        for (int i = 0; i < contactCount; ++i) {
            int c = base + i * 4;
            offsetsA[i].set(p[c], p[c + 1], p[c + 2]);
            depths[i] = p[c + 3];
        }
        if (twoBody)
            offsetB.set(p[base + offsetBIndex], p[base + offsetBIndex + 1], p[base + offsetBIndex + 2]);
        else
            offsetB.setZero();
        normal.set(p[base + normalIndex], p[base + normalIndex + 1], p[base + normalIndex + 2]);
    }

    /** Port of FrictionHelpers.ComputeFrictionCenter (or the contact offset itself for one contact). */
    private void computeFrictionCenter() {
        if (contactCount == 1) {
            centerA.set(offsetsA[0]);
            return;
        }
        float weightSum = 0;
        for (int i = 0; i < contactCount; ++i)
            weightSum += depths[i] < 0 ? 0 : 1;
        boolean useFallback = weightSum == 0;
        if (useFallback)
            weightSum = contactCount;
        float inverseWeightSum = 1f / weightSum;
        centerA.setZero();
        for (int i = 0; i < contactCount; ++i) {
            float weight = useFallback ? inverseWeightSum : (depths[i] < 0 ? 0 : 1) * inverseWeightSum;
            centerA.addScaled(offsetsA[i], weight);
        }
    }

    @Override
    public TypeProcessor createWorkerCopy() {
        return new ContactConvexTypeProcessor(contactCount, twoBody);
    }

    @Override
    public boolean requiresIncrementalSubstepUpdates() {
        return true;
    }

    @Override
    public void incrementallyUpdateForSubstep(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        float[] p = typeBatch.prestep;
        int[] refs = typeBatch.bodyReferences;
        for (int i = start; i < end; ++i) {
            int base = i * prestepStride;
            load(p, base);
            BodyVelocity va = bodies.velocities[refs[i * bodiesPerConstraint]];
            BodyVelocity vb = twoBody ? bodies.velocities[refs[i * bodiesPerConstraint + 1]] : dummyVelocity.setZero();
            for (int c = 0; c < contactCount; ++c) {
                p[base + c * 4 + 3] = math.updatePenetrationDepth(dt, offsetsA[c], offsetB, normal, va, vb, depths[c]);
            }
        }
    }

    @Override
    public void warmStart(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        float[] p = typeBatch.prestep;
        float[] impulses = typeBatch.accumulatedImpulses;
        int[] refs = typeBatch.bodyReferences;
        for (int i = start; i < end; ++i) {
            int base = i * prestepStride;
            int ib = i * impulseStride;
            load(p, base);
            int a = refs[i * bodiesPerConstraint];
            BodyInertia inertiaA = bodies.worldInertias[a];
            BodyVelocity wsvA = bodies.velocities[a];
            BodyInertia inertiaB;
            BodyVelocity wsvB;
            if (twoBody) {
                int b = refs[i * bodiesPerConstraint + 1];
                inertiaB = bodies.worldInertias[b];
                wsvB = bodies.velocities[b];
            } else {
                inertiaB = zeroInertia;
                wsvB = dummyVelocity;
            }
            Helpers.buildOrthonormalBasis(normal, x, z);
            computeFrictionCenter();
            centerB.sub(centerA, offsetB);
            math.tangentWarmStart(x, z, centerA, centerB, inertiaA, inertiaB, impulses[ib], impulses[ib + 1], wsvA, wsvB);
            for (int c = 0; c < contactCount; ++c) {
                contactOffsetB.sub(offsetsA[c], offsetB);
                math.penetrationWarmStart(inertiaA, inertiaB, normal, offsetsA[c], contactOffsetB, impulses[ib + 2 + c], wsvA, wsvB);
            }
            math.twistWarmStart(normal, inertiaA, inertiaB, impulses[ib + 2 + contactCount], wsvA, wsvB);
        }
    }

    @Override
    public void solve(TypeBatch typeBatch, BodySet bodies, float dt, float inverseDt, int start, int end) {
        float[] p = typeBatch.prestep;
        float[] impulses = typeBatch.accumulatedImpulses;
        int[] refs = typeBatch.bodyReferences;
        for (int i = start; i < end; ++i) {
            int base = i * prestepStride;
            int ib = i * impulseStride;
            load(p, base);
            float frictionCoefficient = p[base + frictionIndex];
            float angularFrequency = p[base + frictionIndex + 1];
            float twiceDampingRatio = p[base + frictionIndex + 2];
            float maximumRecoveryVelocity = p[base + frictionIndex + 3];
            int a = refs[i * bodiesPerConstraint];
            BodyInertia inertiaA = bodies.worldInertias[a];
            BodyVelocity wsvA = bodies.velocities[a];
            BodyInertia inertiaB;
            BodyVelocity wsvB;
            if (twoBody) {
                int b = refs[i * bodiesPerConstraint + 1];
                inertiaB = bodies.worldInertias[b];
                wsvB = bodies.velocities[b];
            } else {
                inertiaB = zeroInertia;
                wsvB = dummyVelocity;
            }
            SpringSettings.computeSpringiness(angularFrequency, twiceDampingRatio, dt, springiness);
            float penetrationSum = 0;
            for (int c = 0; c < contactCount; ++c) {
                contactOffsetB.sub(offsetsA[c], offsetB);
                float impulse = math.penetrationSolve(inertiaA, inertiaB, normal, offsetsA[c], contactOffsetB, depths[c],
                        springiness.positionErrorToVelocity, springiness.effectiveMassCFMScale, maximumRecoveryVelocity, inverseDt, springiness.softnessImpulseScale,
                        impulses[ib + 2 + c], wsvA, wsvB);
                impulses[ib + 2 + c] = impulse;
                penetrationSum += impulse;
            }
            Helpers.buildOrthonormalBasis(normal, x, z);
            float maximumTwistImpulse;
            if (contactCount == 1) {
                float maximumTangentImpulse = frictionCoefficient * penetrationSum;
                centerA.set(offsetsA[0]);
                centerB.sub(centerA, offsetB);
                math.tangentSolve(x, z, centerA, centerB, inertiaA, inertiaB, maximumTangentImpulse, impulses, ib, wsvA, wsvB);
                maximumTwistImpulse = frictionCoefficient * penetrationSum * Math.max(0, depths[0]);
            } else {
                float premultipliedFrictionCoefficient = (1f / contactCount) * frictionCoefficient;
                float maximumTangentImpulse = premultipliedFrictionCoefficient * penetrationSum;
                computeFrictionCenter();
                centerB.sub(centerA, offsetB);
                math.tangentSolve(x, z, centerA, centerB, inertiaA, inertiaB, maximumTangentImpulse, impulses, ib, wsvA, wsvB);
                float twistSum = 0;
                for (int c = 0; c < contactCount; ++c)
                    twistSum += impulses[ib + 2 + c] * Vector3.distance(centerA, offsetsA[c]);
                maximumTwistImpulse = premultipliedFrictionCoefficient * twistSum;
            }
            impulses[ib + 2 + contactCount] = math.twistSolve(normal, inertiaA, inertiaB, maximumTwistImpulse, impulses[ib + 2 + contactCount], wsvA, wsvB);
        }
    }
}

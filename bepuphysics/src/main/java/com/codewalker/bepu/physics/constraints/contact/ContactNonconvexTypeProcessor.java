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
 * Nonconvex contact manifold constraint with 2-4 contacts, each with its own normal, against one body (a static) or two
 * bodies. Every contact has a penetration limit and its own tangent friction; there is no twist friction. Generalizes
 * bepu's generated Contact2NonconvexOneBody..Contact4Nonconvex type processors (ContactNonconvexTypes.cs,
 * ContactNonconvexCommon.cs); type ids match bepu: {@code 8 + (contactCount - 2)}, plus 7 for two bodies.
 * <p>
 * Prestep layout per constraint: (two body only) offsetB.xyz, then frictionCoefficient, spring angularFrequency, spring
 * twiceDampingRatio, maximumRecoveryVelocity, then for each contact {offsetA.xyz, depth, normal.xyz}.
 * Accumulated impulse layout per contact: tangent.xy, penetration.
 */
public final class ContactNonconvexTypeProcessor extends TypeProcessor {
    public static final int MAXIMUM_CONTACT_COUNT = 4;
    static final int CONTACT_STRIDE = 7;
    static final int IMPULSES_PER_CONTACT = 3;

    public final int contactCount;
    public final boolean twoBody;
    final int materialIndex;
    final int contactsIndex;

    public static int typeIdFor(int contactCount, boolean twoBody) {
        return 8 + (contactCount - 2) + (twoBody ? 7 : 0);
    }

    /** Whether a constraint type id is a nonconvex contact type (8-21 in bepu's numbering). */
    public static boolean isNonconvexContactType(int typeId) {
        return typeId >= 8 && typeId <= 21;
    }

    public static int prestepStrideFor(int contactCount, boolean twoBody) {
        return (twoBody ? 3 : 0) + 4 + contactCount * CONTACT_STRIDE;
    }

    /** Index of penetration impulse i within a constraint's accumulated impulses. */
    public static int penetrationImpulseIndex(int contactIndex) {
        return contactIndex * IMPULSES_PER_CONTACT + 2;
    }

    public ContactNonconvexTypeProcessor(int contactCount, boolean twoBody) {
        super(typeIdFor(contactCount, twoBody), twoBody ? 2 : 1, prestepStrideFor(contactCount, twoBody), contactCount * IMPULSES_PER_CONTACT);
        if (contactCount < 2 || contactCount > MAXIMUM_CONTACT_COUNT)
            throw new IllegalArgumentException("Nonconvex contact constraints support 2 to 4 contacts (one contact manifolds use the convex constraint).");
        this.contactCount = contactCount;
        this.twoBody = twoBody;
        materialIndex = twoBody ? 3 : 0;
        contactsIndex = materialIndex + 4;
    }

    private final ContactSolverMath math = new ContactSolverMath();
    private final Vector3 offsetA = new Vector3();
    private final Vector3 offsetB = new Vector3();
    private final Vector3 normal = new Vector3();
    private final Vector3 contactOffsetB = new Vector3();
    private final Vector3 x = new Vector3();
    private final Vector3 z = new Vector3();
    private final SpringSettings.Springiness springiness = new SpringSettings.Springiness();
    private final BodyInertia zeroInertia = new BodyInertia();
    private final BodyVelocity dummyVelocity = new BodyVelocity();

    private void loadOffsetB(float[] p, int base) {
        if (twoBody)
            offsetB.set(p[base], p[base + 1], p[base + 2]);
        else
            offsetB.setZero();
    }

    /** Loads contact c into offsetA/normal and returns its depth. */
    private float loadContact(float[] p, int base, int c) {
        int o = base + contactsIndex + c * CONTACT_STRIDE;
        offsetA.set(p[o], p[o + 1], p[o + 2]);
        normal.set(p[o + 4], p[o + 5], p[o + 6]);
        return p[o + 3];
    }

    @Override
    public TypeProcessor createWorkerCopy() {
        return new ContactNonconvexTypeProcessor(contactCount, twoBody);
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
            loadOffsetB(p, base);
            BodyVelocity va = bodies.velocities[refs[i * bodiesPerConstraint]];
            BodyVelocity vb = twoBody ? bodies.velocities[refs[i * bodiesPerConstraint + 1]] : dummyVelocity.setZero();
            for (int c = 0; c < contactCount; ++c) {
                float depth = loadContact(p, base, c);
                p[base + contactsIndex + c * CONTACT_STRIDE + 3] = math.updatePenetrationDepth(dt, offsetA, offsetB, normal, va, vb, depth);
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
            loadOffsetB(p, base);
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
            for (int c = 0; c < contactCount; ++c) {
                loadContact(p, base, c);
                int ic = ib + c * IMPULSES_PER_CONTACT;
                Helpers.buildOrthonormalBasis(normal, x, z);
                contactOffsetB.sub(offsetA, offsetB);
                math.tangentWarmStart(x, z, offsetA, contactOffsetB, inertiaA, inertiaB, impulses[ic], impulses[ic + 1], wsvA, wsvB);
                math.penetrationWarmStart(inertiaA, inertiaB, normal, offsetA, contactOffsetB, impulses[ic + 2], wsvA, wsvB);
            }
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
            loadOffsetB(p, base);
            float frictionCoefficient = p[base + materialIndex];
            float angularFrequency = p[base + materialIndex + 1];
            float twiceDampingRatio = p[base + materialIndex + 2];
            float maximumRecoveryVelocity = p[base + materialIndex + 3];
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
            for (int c = 0; c < contactCount; ++c) {
                float depth = loadContact(p, base, c);
                int ic = ib + c * IMPULSES_PER_CONTACT;
                contactOffsetB.sub(offsetA, offsetB);
                float penetrationImpulse = math.penetrationSolve(inertiaA, inertiaB, normal, offsetA, contactOffsetB, depth,
                        springiness.positionErrorToVelocity, springiness.effectiveMassCFMScale, maximumRecoveryVelocity, inverseDt, springiness.softnessImpulseScale,
                        impulses[ic + 2], wsvA, wsvB);
                impulses[ic + 2] = penetrationImpulse;
                Helpers.buildOrthonormalBasis(normal, x, z);
                float maximumTangentImpulse = frictionCoefficient * penetrationImpulse;
                math.tangentSolve(x, z, offsetA, contactOffsetB, inertiaA, inertiaB, maximumTangentImpulse, impulses, ic, wsvA, wsvB);
            }
        }
    }
}

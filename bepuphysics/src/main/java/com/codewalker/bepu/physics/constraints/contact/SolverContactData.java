package com.codewalker.bepu.physics.constraints.contact;

import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.Vector3;

/**
 * The contacts of a contact constraint as the solver stores them, filled by
 * {@link com.codewalker.bepu.physics.collisiondetection.NarrowPhase#tryExtractSolverContactData}. A plain object version
 * of what bepu hands an {@code ISolverContactDataExtractor}: offsets are from body A's position, convex manifolds share
 * one normal, and impulses are those accumulated by the last solve.
 */
public final class SolverContactData {
    public static final int MAXIMUM_CONTACT_COUNT = 4;

    public BodyHandle bodyA;
    /** Null for a contact against a static (one body constraint). */
    public BodyHandle bodyB;
    public boolean convex;
    public int contactCount;
    public final Vector3[] offsetsA = new Vector3[MAXIMUM_CONTACT_COUNT];
    public final float[] depths = new float[MAXIMUM_CONTACT_COUNT];
    /** Per contact normals (all equal for convex manifolds), pointing from B to A. */
    public final Vector3[] normals = new Vector3[MAXIMUM_CONTACT_COUNT];
    /** Offset from A's position to B's (zero for one body constraints). */
    public final Vector3 offsetB = new Vector3();
    public float frictionCoefficient, springFrequency, springDampingRatio, maximumRecoveryVelocity;
    public final float[] penetrationImpulses = new float[MAXIMUM_CONTACT_COUNT];
    /**
     * Tangent friction impulses: for convex manifolds one shared pair (index 0 and 1), for nonconvex manifolds a pair
     * per contact (2i and 2i + 1).
     */
    public final float[] tangentImpulses = new float[2 * MAXIMUM_CONTACT_COUNT];
    /** Twist friction impulse of a convex manifold (nonconvex manifolds have none). */
    public float twistImpulse;

    public SolverContactData() {
        for (int i = 0; i < MAXIMUM_CONTACT_COUNT; ++i) {
            offsetsA[i] = new Vector3();
            normals[i] = new Vector3();
        }
    }

    /**
     * Reads the contacts, material and impulses of the constraint at {@code index} in a contact type batch (body handles
     * are left to the caller). Returns false if the processor is not a contact constraint type.
     */
    public boolean read(TypeProcessor processor, TypeBatch typeBatch, int index) {
        float[] p = typeBatch.prestep;
        float[] impulses = typeBatch.accumulatedImpulses;
        int ib = index * typeBatch.impulseStride;
        if (processor instanceof ContactConvexTypeProcessor convexProcessor) {
            int base = index * typeBatch.prestepStride;
            convex = true;
            contactCount = convexProcessor.contactCount;
            int n = base + convexProcessor.normalIndex;
            for (int i = 0; i < contactCount; ++i) {
                int c = base + i * 4;
                offsetsA[i].set(p[c], p[c + 1], p[c + 2]);
                depths[i] = p[c + 3];
                normals[i].set(p[n], p[n + 1], p[n + 2]);
                penetrationImpulses[i] = impulses[ib + ContactConvexTypeProcessor.penetrationImpulseIndex(i)];
            }
            int o = base + convexProcessor.offsetBIndex;
            if (convexProcessor.twoBody)
                offsetB.set(p[o], p[o + 1], p[o + 2]);
            else
                offsetB.setZero();
            readMaterial(p, base + convexProcessor.frictionIndex);
            tangentImpulses[0] = impulses[ib];
            tangentImpulses[1] = impulses[ib + 1];
            twistImpulse = impulses[ib + convexProcessor.twistImpulseIndex()];
            return true;
        }
        if (processor instanceof ContactNonconvexTypeProcessor nonconvexProcessor) {
            int base = index * typeBatch.prestepStride;
            convex = false;
            contactCount = nonconvexProcessor.contactCount;
            if (nonconvexProcessor.twoBody)
                offsetB.set(p[base], p[base + 1], p[base + 2]);
            else
                offsetB.setZero();
            readMaterial(p, base + nonconvexProcessor.materialIndex);
            for (int i = 0; i < contactCount; ++i) {
                int c = base + nonconvexProcessor.contactsIndex + i * ContactNonconvexTypeProcessor.CONTACT_STRIDE;
                offsetsA[i].set(p[c], p[c + 1], p[c + 2]);
                depths[i] = p[c + 3];
                normals[i].set(p[c + 4], p[c + 5], p[c + 6]);
                int ci = ib + i * ContactNonconvexTypeProcessor.IMPULSES_PER_CONTACT;
                tangentImpulses[2 * i] = impulses[ci];
                tangentImpulses[2 * i + 1] = impulses[ci + 1];
                penetrationImpulses[i] = impulses[ci + 2];
            }
            twistImpulse = 0;
            return true;
        }
        return false;
    }

    private void readMaterial(float[] p, int m) {
        frictionCoefficient = p[m];
        springFrequency = p[m + 1] / (2 * (float) Math.PI);
        springDampingRatio = p[m + 2] / 2;
        maximumRecoveryVelocity = p[m + 3];
    }
}

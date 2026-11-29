package com.codewalker.bepu.physics.constraints.contact;

import com.codewalker.bepu.physics.constraints.IConstraintDescription;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Description of a convex contact constraint with 1-4 contacts and one or two bodies.
 * Generalizes bepu's Contact1OneBody..Contact4 description structs.
 */
public final class ContactConvexDescription implements IConstraintDescription {
    public final ConstraintContactData[] contacts = {new ConstraintContactData(), new ConstraintContactData(), new ConstraintContactData(), new ConstraintContactData()};
    public int contactCount;
    public final boolean twoBody;
    /** Offset from body A to body B (two body constraints only). */
    public final Vector3 offsetB = new Vector3();
    /** Contact normal, pointing from B to A. */
    public final Vector3 normal = new Vector3();
    public float frictionCoefficient;
    public final SpringSettings springSettings = new SpringSettings();
    public float maximumRecoveryVelocity;

    public ContactConvexDescription(int contactCount, boolean twoBody) {
        this.contactCount = contactCount;
        this.twoBody = twoBody;
    }

    @Override
    public int constraintTypeId() {
        return ContactConvexTypeProcessor.typeIdFor(contactCount, twoBody);
    }

    @Override
    public TypeProcessor createTypeProcessor() {
        return new ContactConvexTypeProcessor(contactCount, twoBody);
    }

    @Override
    public void applyDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int base = index * batch.prestepStride;
        for (int i = 0; i < contactCount; ++i) {
            ConstraintContactData c = contacts[i];
            int o = base + i * 4;
            p[o] = c.offsetA.x;
            p[o + 1] = c.offsetA.y;
            p[o + 2] = c.offsetA.z;
            p[o + 3] = c.penetrationDepth;
        }
        int o = base + contactCount * 4;
        if (twoBody) {
            p[o++] = offsetB.x;
            p[o++] = offsetB.y;
            p[o++] = offsetB.z;
        }
        p[o++] = normal.x;
        p[o++] = normal.y;
        p[o++] = normal.z;
        p[o++] = frictionCoefficient;
        p[o++] = springSettings.angularFrequency;
        p[o++] = springSettings.twiceDampingRatio;
        p[o] = maximumRecoveryVelocity;
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int base = index * batch.prestepStride;
        for (int i = 0; i < contactCount; ++i) {
            ConstraintContactData c = contacts[i];
            int o = base + i * 4;
            c.offsetA.set(p[o], p[o + 1], p[o + 2]);
            c.penetrationDepth = p[o + 3];
        }
        int o = base + contactCount * 4;
        if (twoBody) {
            offsetB.set(p[o], p[o + 1], p[o + 2]);
            o += 3;
        }
        normal.set(p[o], p[o + 1], p[o + 2]);
        o += 3;
        frictionCoefficient = p[o++];
        springSettings.angularFrequency = p[o++];
        springSettings.twiceDampingRatio = p[o++];
        maximumRecoveryVelocity = p[o];
    }
}

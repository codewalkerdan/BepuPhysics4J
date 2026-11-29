package com.codewalker.bepu.physics.constraints.contact;

import com.codewalker.bepu.physics.constraints.IConstraintDescription;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.TypeProcessor;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Description of a nonconvex contact constraint with 2-4 contacts (each with its own normal) and one or two bodies.
 * Generalizes bepu's Contact2NonconvexOneBody..Contact4Nonconvex description structs.
 */
public final class ContactNonconvexDescription implements IConstraintDescription {
    /** Per contact data. Port of NonconvexConstraintContactData. */
    public static final class Contact {
        public final Vector3 offsetA = new Vector3();
        /** Contact normal, pointing from B to A. */
        public final Vector3 normal = new Vector3();
        public float penetrationDepth;
    }

    public final Contact[] contacts = {new Contact(), new Contact(), new Contact(), new Contact()};
    public final int contactCount;
    public final boolean twoBody;
    /** Offset from body A to body B (two body constraints only). */
    public final Vector3 offsetB = new Vector3();
    public float frictionCoefficient;
    public final SpringSettings springSettings = new SpringSettings();
    public float maximumRecoveryVelocity;

    public ContactNonconvexDescription(int contactCount, boolean twoBody) {
        if (contactCount < 2 || contactCount > ContactNonconvexTypeProcessor.MAXIMUM_CONTACT_COUNT)
            throw new IllegalArgumentException("Nonconvex contact constraints support 2 to 4 contacts.");
        this.contactCount = contactCount;
        this.twoBody = twoBody;
    }

    @Override
    public int constraintTypeId() {
        return ContactNonconvexTypeProcessor.typeIdFor(contactCount, twoBody);
    }

    @Override
    public TypeProcessor createTypeProcessor() {
        return new ContactNonconvexTypeProcessor(contactCount, twoBody);
    }

    @Override
    public void applyDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * batch.prestepStride;
        if (twoBody) {
            p[o++] = offsetB.x;
            p[o++] = offsetB.y;
            p[o++] = offsetB.z;
        }
        p[o++] = frictionCoefficient;
        p[o++] = springSettings.angularFrequency;
        p[o++] = springSettings.twiceDampingRatio;
        p[o++] = maximumRecoveryVelocity;
        for (int i = 0; i < contactCount; ++i) {
            Contact c = contacts[i];
            p[o++] = c.offsetA.x;
            p[o++] = c.offsetA.y;
            p[o++] = c.offsetA.z;
            p[o++] = c.penetrationDepth;
            p[o++] = c.normal.x;
            p[o++] = c.normal.y;
            p[o++] = c.normal.z;
        }
    }

    @Override
    public void buildDescription(TypeBatch batch, int index) {
        float[] p = batch.prestep;
        int o = index * batch.prestepStride;
        if (twoBody) {
            offsetB.set(p[o], p[o + 1], p[o + 2]);
            o += 3;
        }
        frictionCoefficient = p[o++];
        springSettings.angularFrequency = p[o++];
        springSettings.twiceDampingRatio = p[o++];
        maximumRecoveryVelocity = p[o++];
        for (int i = 0; i < contactCount; ++i) {
            Contact c = contacts[i];
            c.offsetA.set(p[o], p[o + 1], p[o + 2]);
            c.penetrationDepth = p[o + 3];
            c.normal.set(p[o + 4], p[o + 5], p[o + 6]);
            o += 7;
        }
    }
}

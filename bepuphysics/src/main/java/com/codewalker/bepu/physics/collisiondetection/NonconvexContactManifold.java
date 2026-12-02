package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.utilities.Vector3;

/**
 * Contact manifold with a normal per contact (up to 4 contacts), produced for compound and mesh pairs. Port of
 * BepuPhysics.CollisionDetection.NonconvexContactManifold. Offsets are relative to collidable A; normals point from B to A.
 */
public final class NonconvexContactManifold implements IContactManifold {
    public static final int MAXIMUM_CONTACT_COUNT = 4;

    public static final class Contact {
        public final Vector3 offset = new Vector3();
        public float depth;
        public final Vector3 normal = new Vector3();
        public int featureId;

        public void set(Contact other) {
            offset.set(other.offset);
            depth = other.depth;
            normal.set(other.normal);
            featureId = other.featureId;
        }
    }

    public final Vector3 offsetB = new Vector3();
    public int count;
    public final Contact[] contacts = {new Contact(), new Contact(), new Contact(), new Contact()};

    public void set(NonconvexContactManifold other) {
        offsetB.set(other.offsetB);
        count = other.count;
        for (int i = 0; i < count; ++i)
            contacts[i].set(other.contacts[i]);
    }

    public Contact get(int index) {
        return contacts[index];
    }

    /** Port of NonconvexContactManifold.Allocate: appends a contact slot and returns it. */
    public Contact allocate() {
        return contacts[count++];
    }

    @Override
    public int count() {
        return count;
    }

    @Override
    public boolean isConvex() {
        return false;
    }

    @Override
    public Vector3 getOffsetB() {
        return offsetB;
    }

    @Override
    public Vector3 getOffset(int contactIndex) {
        return contacts[contactIndex].offset;
    }

    @Override
    public Vector3 getNormal(int contactIndex) {
        return contacts[contactIndex].normal;
    }

    @Override
    public float getDepth(int contactIndex) {
        return contacts[contactIndex].depth;
    }

    @Override
    public void setDepth(int contactIndex, float depth) {
        contacts[contactIndex].depth = depth;
    }

    @Override
    public int getFeatureId(int contactIndex) {
        return contacts[contactIndex].featureId;
    }

    @Override
    public void fastRemoveAt(int index) {
        --count;
        if (index < count)
            contacts[index].set(contacts[count]);
    }

    @Override
    public String toString() {
        StringBuilder sb = new StringBuilder("NonconvexContactManifold{count=").append(count).append(", offsetB=").append(offsetB);
        for (int i = 0; i < count; ++i)
            sb.append(", [").append(contacts[i].offset).append(" n=").append(contacts[i].normal).append(" d=").append(contacts[i].depth).append(" id=").append(contacts[i].featureId).append(']');
        return sb.append('}').toString();
    }
}

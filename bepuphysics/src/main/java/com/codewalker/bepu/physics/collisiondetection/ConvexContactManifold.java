package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.utilities.Vector3;

/**
 * Contact manifold between two convex shapes (up to 4 contacts). Port of BepuPhysics.CollisionDetection.ConvexContactManifold.
 * Contact offsets are relative to collidable A; the normal points from B to A.
 */
public final class ConvexContactManifold implements IContactManifold {
    public static final int MAXIMUM_CONTACT_COUNT = 4;

    public static final class Contact {
        /** Offset from the position of collidable A to the contact position. */
        public final Vector3 offset = new Vector3();
        /** Penetration depth; negative values are speculative separation. */
        public float depth;
        /** Id of the features involved in the collision, used for warm starting. */
        public int featureId;

        public void set(Contact other) {
            offset.set(other.offset);
            depth = other.depth;
            featureId = other.featureId;
        }
    }

    /** Offset from collidable A to collidable B. */
    public final Vector3 offsetB = new Vector3();
    public int count;
    /** Surface basis of the manifold, pointing from B to A. */
    public final Vector3 normal = new Vector3();
    public final Contact[] contacts = {new Contact(), new Contact(), new Contact(), new Contact()};

    public Contact get(int index) {
        return contacts[index];
    }

    /** Appends a contact. */
    public void add(Vector3 offset, float depth, int featureId) {
        Contact c = contacts[count++];
        c.offset.set(offset);
        c.depth = depth;
        c.featureId = featureId;
    }

    public void add(float ox, float oy, float oz, float depth, int featureId) {
        Contact c = contacts[count++];
        c.offset.set(ox, oy, oz);
        c.depth = depth;
        c.featureId = featureId;
    }

    @Override
    public int count() {
        return count;
    }

    @Override
    public boolean isConvex() {
        return true;
    }

    @Override
    public Vector3 getOffsetB() {
        return offsetB;
    }

    @Override
    public Vector3 getOffset(int contactIndex) {
        return contacts[contactIndex].offset;
    }

    /** All contacts share the manifold's normal. */
    @Override
    public Vector3 getNormal(int contactIndex) {
        return normal;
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

    /** Removes the contact at the index by moving the last contact into its slot. */
    @Override
    public void fastRemoveAt(int index) {
        --count;
        if (index < count)
            contacts[index].set(contacts[count]);
    }

    /** Converts a manifold computed for (B, A) into one for (A, B). Port of Convex*ContactManifoldWide.ApplyFlipMask. */
    public void flip() {
        for (int i = 0; i < count; ++i)
            contacts[i].offset.sub(offsetB);
        normal.negate();
        offsetB.negate();
    }

    public void set(ConvexContactManifold other) {
        offsetB.set(other.offsetB);
        normal.set(other.normal);
        count = other.count;
        for (int i = 0; i < count; ++i)
            contacts[i].set(other.contacts[i]);
    }

    @Override
    public String toString() {
        StringBuilder sb = new StringBuilder("ConvexContactManifold{count=").append(count).append(", normal=").append(normal).append(", offsetB=").append(offsetB);
        for (int i = 0; i < count; ++i)
            sb.append(", [").append(contacts[i].offset).append(" d=").append(contacts[i].depth).append(" id=").append(contacts[i].featureId).append(']');
        return sb.append('}').toString();
    }
}

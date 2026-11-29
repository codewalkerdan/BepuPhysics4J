package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.utilities.Vector3;

/**
 * Common view of convex and nonconvex contact manifolds, as passed to
 * {@link INarrowPhaseCallbacks#configureContactManifold}. Port of BepuPhysics.CollisionDetection.IContactManifold.
 * Offsets are relative to collidable A; normals point from B to A. The returned vectors are the manifold's own storage
 * and may be modified.
 */
public interface IContactManifold {
    int count();

    /** True for {@link ConvexContactManifold} (one shared normal), false for {@link NonconvexContactManifold}. */
    boolean isConvex();

    Vector3 getOffsetB();

    Vector3 getOffset(int contactIndex);

    Vector3 getNormal(int contactIndex);

    float getDepth(int contactIndex);

    void setDepth(int contactIndex, float depth);

    int getFeatureId(int contactIndex);

    /** Removes the contact by moving the last contact into its slot. */
    void fastRemoveAt(int contactIndex);
}

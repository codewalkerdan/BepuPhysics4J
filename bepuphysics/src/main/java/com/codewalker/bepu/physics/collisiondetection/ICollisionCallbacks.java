package com.codewalker.bepu.physics.collisiondetection;

/** Receives the results of {@link CollisionBatcher} pair tests. Port of BepuPhysics.CollisionDetection.ICollisionCallbacks. */
public interface ICollisionCallbacks {
    /**
     * Called when a pair's manifold is complete. The manifold is owned by the batcher and only valid for the duration of
     * the call. Offsets are relative to shape A's position; normals point from B to A.
     */
    void onPairCompleted(int pairId, IContactManifold manifold);

    /**
     * Called for each child pair of a pair involving a compound or mesh before the child manifolds are combined. The
     * manifold may be modified. Child indices are zero for convex shapes and triangle indices for meshes.
     */
    default void onChildPairCompleted(int pairId, int childA, int childB, ConvexContactManifold manifold) {
    }

    /** Whether a child pair of a pair involving a compound or mesh should be tested at all. */
    default boolean allowCollisionTesting(int pairId, int childA, int childB) {
        return true;
    }
}

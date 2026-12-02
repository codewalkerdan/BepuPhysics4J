package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;

/** Filters sweep candidates and receives sweep hits. Port of BepuPhysics.ISweepHitHandler. */
public interface ISweepHitHandler {
    /** Returns whether a detailed sweep test should be run against the collidable. */
    default boolean allowTest(CollidableReference collidable) {
        return true;
    }

    /**
     * For compounds and meshes: returns whether the child (compound child or mesh triangle) should be swept against.
     * Not called for convex targets.
     */
    default boolean allowTest(CollidableReference collidable, int childIndex) {
        return true;
    }

    /**
     * Called when the sweep hits the collidable at a t greater than zero. {@code maximumT} may be lowered to skip
     * farther candidates (set it to t for the closest hit). The location (world space) and normal (pointing from the
     * hit collidable towards the swept shape) are only valid for the duration of the call.
     */
    void onHit(FloatRef maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable);

    /**
     * Called when the swept shape already touches the collidable at t = 0, where no location or normal can be computed.
     */
    void onHitAtZeroT(FloatRef maximumT, CollidableReference collidable);
}

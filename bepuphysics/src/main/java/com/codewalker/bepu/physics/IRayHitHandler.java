package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;

/** Receives ray cast hits. Port of BepuPhysics.Trees.IRayHitHandler (convex shapes only, so no child index). */
public interface IRayHitHandler {
    /** Returns whether the collidable should be tested at all. */
    default boolean allowTest(CollidableReference collidable) {
        return true;
    }

    /**
     * Called for each hit. {@code maximumT} may be lowered to discard farther hits (e.g. set it to t for closest hit).
     * The normal is only valid for the duration of the call.
     */
    void onRayHit(Vector3 origin, Vector3 direction, FloatRef maximumT, float t, Vector3 normal, CollidableReference collidable);
}

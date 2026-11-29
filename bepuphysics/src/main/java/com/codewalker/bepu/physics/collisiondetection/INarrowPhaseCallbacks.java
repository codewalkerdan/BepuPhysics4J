package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.utilities.FloatRef;

/**
 * Callbacks invoked by the narrow phase. Port of BepuPhysics.CollisionDetection.INarrowPhaseCallbacks
 * (convex part; the child callbacks for compounds will be added with compound support).
 */
public interface INarrowPhaseCallbacks {
    void initialize(Simulation simulation);

    /**
     * Chooses whether to allow contact generation between two overlapping collidables. The speculative margin may be
     * modified; it starts as the sum of both collidables' margins.
     */
    boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin);

    /**
     * Provides a notification that a manifold has been created for a pair, and lets the callback modify it and fill in
     * the material properties. Return true to create (or keep) a constraint for the manifold.
     */
    boolean configureContactManifold(int workerIndex, CollidablePair pair, ConvexContactManifold manifold, PairMaterialProperties pairMaterial);

    default void dispose() {
    }
}

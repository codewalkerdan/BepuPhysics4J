package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.utilities.FloatRef;

/** Callbacks invoked by the narrow phase. Port of BepuPhysics.CollisionDetection.INarrowPhaseCallbacks. */
public interface INarrowPhaseCallbacks {
    void initialize(Simulation simulation);

    /**
     * Chooses whether to allow contact generation between two overlapping collidables. The speculative margin may be
     * modified; it starts as the sum of both collidables' margins.
     */
    boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin);

    /**
     * Provides a notification that a manifold has been created for a pair, and lets the callback modify it and fill in
     * the material properties. Return true to create (or keep) a constraint for the manifold. The manifold is a
     * {@link ConvexContactManifold} for convex pairs and for compound/mesh pairs with a single contributing child pair,
     * otherwise a {@link NonconvexContactManifold}.
     */
    boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial);

    /**
     * For pairs involving compounds or meshes: whether to test a pair of children. Called only if
     * {@link #allowContactGeneration(int, CollidableReference, CollidableReference, FloatRef)} allowed the pair. For a
     * convex collidable the child index is 0.
     */
    default boolean allowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) {
        return true;
    }

    /**
     * For pairs involving compounds or meshes: lets the callback inspect or modify a child pair's manifold before it is
     * combined into the pair's manifold. Returning false discards the child manifold's contacts (it does not decide
     * whether a constraint is created).
     */
    default boolean configureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ConvexContactManifold manifold) {
        return true;
    }

    default void dispose() {
    }
}

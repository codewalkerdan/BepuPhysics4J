package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Computes contact manifolds for shape pairs outside a simulation, the way the narrow phase does. Port of
 * BepuPhysics.CollisionDetection.CollisionBatcher (and the usage in bepu's BatchedCollisionTests).
 * <p>
 * Bepu collects pairs into SIMD batches per type pair and reports results whenever a batch fills or on
 * {@link #flush()}. The port has no SIMD batches, so every pair is tested as it is added and its callbacks run before
 * {@code add} returns; {@link #flush()} is kept for API parity. Code written against bepu's contract (results arrive
 * at some point before {@code flush} returns) works unchanged. Not thread safe; use one batcher per thread.
 */
public final class CollisionBatcher {
    public final Shapes shapes;
    public final CollisionTaskRegistry registry;
    public final ICollisionCallbacks callbacks;
    /** Timestep duration used by compound and mesh pairs to expand child bounds by velocity. */
    public float dt;

    private final CompoundCollisions compoundCollisions;
    private final ConvexContactManifold convexManifold = new ConvexContactManifold();
    private final BodyVelocity zeroVelocity = new BodyVelocity();
    private final Vector3 relativeLinearVelocityA = new Vector3();
    private int currentPairId;
    private final CompoundCollisions.ChildCallbacks childCallbacks = new CompoundCollisions.ChildCallbacks() {
        @Override
        public boolean allowChild(int childIndexA, int childIndexB) {
            return callbacks.allowCollisionTesting(currentPairId, childIndexA, childIndexB);
        }

        @Override
        public boolean configureChild(int childIndexA, int childIndexB, ConvexContactManifold manifold) {
            callbacks.onChildPairCompleted(currentPairId, childIndexA, childIndexB, manifold);
            return true;
        }
    };

    public CollisionBatcher(Shapes shapes, CollisionTaskRegistry registry, float dt, ICollisionCallbacks callbacks) {
        this.shapes = shapes;
        this.registry = registry;
        this.dt = dt;
        this.callbacks = callbacks;
        compoundCollisions = new CompoundCollisions(registry, shapes);
    }

    /**
     * Tests a pair of stationary shapes. Compound and mesh children must be in {@link #shapes}.
     *
     * @param offsetB offset from A's position to B's position
     */
    public void add(IShape a, IShape b, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, float speculativeMargin, int pairId) {
        add(a, b, offsetB, orientationA, orientationB, zeroVelocity, zeroVelocity, speculativeMargin, 0, pairId);
    }

    /** Tests a pair of shapes stored in {@link #shapes}. */
    public void add(TypedIndex a, TypedIndex b, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, float speculativeMargin, int pairId) {
        add(shapes.getShape(a.type(), a.index()), shapes.getShape(b.type(), b.index()), offsetB, orientationA, orientationB, speculativeMargin, pairId);
    }

    /**
     * Tests a pair of moving shapes. Velocities only affect which children of compounds and meshes are tested: child
     * bounds are expanded by the motion over {@link #dt}, up to {@code maximumExpansion}.
     */
    public void add(IShape a, IShape b, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, BodyVelocity velocityA, BodyVelocity velocityB,
                    float speculativeMargin, float maximumExpansion, int pairId) {
        IContactManifold manifold;
        if (a instanceof IConvexShape convexA && b instanceof IConvexShape convexB) {
            // Without a tester (no default pair lacks one), bepu reports an empty manifold.
            registry.test(convexA, convexB, speculativeMargin, offsetB, orientationA, orientationB, convexManifold);
            if (convexManifold.count == 0)
                convexManifold.offsetB.set(offsetB);
            manifold = convexManifold;
        } else {
            currentPairId = pairId;
            relativeLinearVelocityA.sub(velocityA.linear, velocityB.linear);
            manifold = compoundCollisions.test(a, b, speculativeMargin, offsetB, orientationA, orientationB, relativeLinearVelocityA,
                    velocityA.angular, velocityB.angular, dt, maximumExpansion, childCallbacks);
        }
        callbacks.onPairCompleted(pairId, manifold);
    }

    /** Kept for parity with bepu: pairs are completed as they are added, so there is nothing left to flush. */
    public void flush() {
    }
}

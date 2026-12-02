package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Computes a contact manifold for a pair of convex shapes. Port of IPairTester (scalar). The shapes arrive in type order
 * (the type id of a is not greater than the type id of b). The tester sets {@code manifold.count}, normal and contacts;
 * the caller sets offsetB.
 */
@FunctionalInterface
public interface ConvexPairTester {
    /**
     * Creates an independent tester for another narrow phase worker (testers keep scratch in fields). The default uses
     * the class's no-argument constructor; testers without one must override this.
     */
    default ConvexPairTester createWorkerCopy() {
        return WorkerCopies.create(this);
    }

    void test(IConvexShape a, IConvexShape b, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold);
}

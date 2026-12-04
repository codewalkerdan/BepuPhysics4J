package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.DepthRefiner;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of SphereConvexHullTester: one contact at the closest point on the hull found by the depth refiner. */
public final class SphereConvexHullTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new SphereConvexHullTester();
    }

    private final DepthRefiner<ConvexHull, Sphere> refiner = new DepthRefiner<>(SupportFinder.CONVEX_HULL, SupportFinder.SPHERE);
    private final ConvexHullTestHelper setup = new ConvexHullTestHelper();
    private final Matrix3x3 identity = Matrix3x3.identity();
    private final Vector3 contact = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Sphere a = (Sphere) shapeA;
        ConvexHull b = (ConvexHull) shapeB;
        manifold.count = 0;
        setup.setup(offsetB, Quaternion.identity(), orientationB);
        float epsilonScale = Math.min(a.radius, b.estimateEpsilonScale());
        refiner.findMinimumDepth(b, a, setup.localOffsetA, identity, setup.initialNormal, 1e-5f * epsilonScale, -speculativeMargin, 25);
        Matrix3x3.transform(refiner.normal, setup.worldRB, manifold.normal);
        if (refiner.depth < -speculativeMargin)
            return;
        Matrix3x3.transform(refiner.witnessOnA, setup.worldRB, contact).add(offsetB);
        manifold.add(contact, refiner.depth, 0);
    }
}

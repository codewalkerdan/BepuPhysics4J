package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of SpherePairTester. */
public final class SpherePairTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new SpherePairTester();
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Sphere a = (Sphere) shapeA;
        Sphere b = (Sphere) shapeB;
        float centerDistance = offsetB.length();
        float nx, ny, nz;
        if (centerDistance > 0) {
            float inverseDistance = -1f / centerDistance;
            nx = offsetB.x * inverseDistance;
            ny = offsetB.y * inverseDistance;
            nz = offsetB.z * inverseDistance;
        } else {
            nx = 0;
            ny = 1;
            nz = 0;
        }
        float depth = a.radius + b.radius - centerDistance;
        manifold.count = 0;
        manifold.normal.set(nx, ny, nz);
        if (depth > -speculativeMargin) {
            float negativeOffsetFromA = depth * 0.5f - a.radius;
            manifold.add(nx * negativeOffsetFromA, ny * negativeOffsetFromA, nz * negativeOffsetFromA, depth, 0);
        }
    }
}

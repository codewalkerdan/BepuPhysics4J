package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of SphereCapsuleTester. */
public final class SphereCapsuleTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new SphereCapsuleTester();
    }

    private final Vector3 x = new Vector3();
    private final Vector3 y = new Vector3();
    private final Vector3 sphereToInternalSegment = new Vector3();
    private final Vector3 normal = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Sphere a = (Sphere) shapeA;
        Capsule b = (Capsule) shapeB;
        Quaternion.transformUnitX(orientationB, x);
        Quaternion.transformUnitY(orientationB, y);
        float t = Vector3.dot(y, offsetB);
        t = Math.min(b.halfLength, Math.max(-b.halfLength, -t));
        sphereToInternalSegment.addScaled(offsetB, y, t);
        float internalDistance = sphereToInternalSegment.length();
        if (internalDistance > 0)
            normal.scale(sphereToInternalSegment, -1f / internalDistance);
        else
            normal.set(x);
        float depth = a.radius + b.radius - internalDistance;
        manifold.count = 0;
        manifold.normal.set(normal);
        if (depth > -speculativeMargin) {
            float negativeOffsetFromSphere = depth * 0.5f - a.radius;
            manifold.add(normal.x * negativeOffsetFromSphere, normal.y * negativeOffsetFromSphere, normal.z * negativeOffsetFromSphere, depth, 0);
        }
    }
}

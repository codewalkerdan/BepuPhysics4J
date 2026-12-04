package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of SphereBoxTester. */
public final class SphereBoxTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new SphereBoxTester();
    }

    private final Matrix3x3 orientationMatrixB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Vector3 localNormal = new Vector3();
    private final Vector3 normal = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Sphere a = (Sphere) shapeA;
        Box b = (Box) shapeB;
        Matrix3x3.createFromQuaternion(orientationB, orientationMatrixB);
        Matrix3x3.transformTranspose(offsetB, orientationMatrixB, localOffsetB);
        float cx = Math.min(Math.max(localOffsetB.x, -b.halfWidth), b.halfWidth);
        float cy = Math.min(Math.max(localOffsetB.y, -b.halfHeight), b.halfHeight);
        float cz = Math.min(Math.max(localOffsetB.z, -b.halfLength), b.halfLength);
        float ox = cx - localOffsetB.x, oy = cy - localOffsetB.y, oz = cz - localOffsetB.z;
        float distance = (float) Math.sqrt(ox * ox + oy * oy + oz * oz);
        float depth;
        if (distance == 0) {
            float depthX = b.halfWidth - Math.abs(localOffsetB.x);
            float depthY = b.halfHeight - Math.abs(localOffsetB.y);
            float depthZ = b.halfLength - Math.abs(localOffsetB.z);
            float insideDepth = Math.min(depthX, Math.min(depthY, depthZ));
            boolean useX = insideDepth == depthX;
            boolean useY = !useX && insideDepth == depthY;
            boolean useZ = !(useX || useY);
            localNormal.set(
                    useX ? (localOffsetB.x < 0 ? 1f : -1f) : 0,
                    useY ? (localOffsetB.y < 0 ? 1f : -1f) : 0,
                    useZ ? (localOffsetB.z < 0 ? 1f : -1f) : 0);
            depth = insideDepth + a.radius;
        } else {
            float inverseDistance = 1f / distance;
            localNormal.set(ox * inverseDistance, oy * inverseDistance, oz * inverseDistance);
            depth = a.radius - distance;
        }
        Matrix3x3.transform(localNormal, orientationMatrixB, normal);
        manifold.count = 0;
        manifold.normal.set(normal);
        if (depth > -speculativeMargin) {
            float negativeOffsetFromSphere = depth * 0.5f - a.radius;
            manifold.add(normal.x * negativeOffsetFromSphere, normal.y * negativeOffsetFromSphere, normal.z * negativeOffsetFromSphere, depth, 0);
        }
    }
}

package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Port of bepu's {@code SphereBoxDistanceTester}: the sphere center clamped to the box. */
public final class SphereBoxDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new SphereBoxDistanceTester();
    }

    private final Matrix3x3 orientationMatrixB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3(), localNormal = new Vector3();

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Sphere a = (Sphere) shapeA;
        Box b = (Box) shapeB;
        Matrix3x3.createFromQuaternion(lanes.orientationB[i], orientationMatrixB);
        // Works with the offset from A to B; the box's symmetry makes the implicit negation harmless.
        Matrix3x3.transformTranspose(lanes.offsetB[i], orientationMatrixB, localOffsetB);
        float cx = Math.min(Math.max(localOffsetB.x, -b.halfWidth), b.halfWidth);
        float cy = Math.min(Math.max(localOffsetB.y, -b.halfHeight), b.halfHeight);
        float cz = Math.min(Math.max(localOffsetB.z, -b.halfLength), b.halfLength);
        localNormal.set(cx - localOffsetB.x, cy - localOffsetB.y, cz - localOffsetB.z);
        float innerDistance = (float) Math.sqrt(localNormal.x * localNormal.x + localNormal.y * localNormal.y + localNormal.z * localNormal.z);
        float inverseDistance = 1f / innerDistance;
        localNormal.set(localNormal.x * inverseDistance, localNormal.y * inverseDistance, localNormal.z * inverseDistance);
        Vector3 normal = Matrix3x3.transform(localNormal, orientationMatrixB, lanes.normal[i]);
        float negativeRadius = -a.radius;
        lanes.closestA[i].set(normal.x * negativeRadius, normal.y * negativeRadius, normal.z * negativeRadius);
        float distance = innerDistance - a.radius;
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance <= 0;
    }
}

package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/** Port of bepu's {@code SphereCylinderDistanceTester} (with {@code SphereCylinderTester.ComputeSphereToClosest}). */
public final class SphereCylinderDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new SphereCylinderDistanceTester();
    }

    private final Matrix3x3 orientationMatrixB = new Matrix3x3();
    private final Vector3 cylinderLocalOffsetB = new Vector3(), sphereToClosestLocalB = new Vector3();

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Sphere a = (Sphere) shapeA;
        Cylinder b = (Cylinder) shapeB;
        Matrix3x3.createFromQuaternion(lanes.orientationB[i], orientationMatrixB);
        // ComputeSphereToClosest: clamp the sphere position to the cylinder's volume.
        Matrix3x3.transformTranspose(lanes.offsetB[i], orientationMatrixB, cylinderLocalOffsetB);
        float ax = -cylinderLocalOffsetB.x, ay = -cylinderLocalOffsetB.y, az = -cylinderLocalOffsetB.z;
        float horizontalOffsetLength = (float) Math.sqrt(ax * ax + az * az);
        float inverseHorizontalOffsetLength = 1f / horizontalOffsetLength;
        float horizontalClampMultiplier = b.radius * inverseHorizontalOffsetLength;
        boolean horizontalClampRequired = horizontalOffsetLength > b.radius;
        float clampedX = horizontalClampRequired ? ax * horizontalClampMultiplier : ax;
        float clampedY = Math.min(b.halfLength, Math.max(-b.halfLength, ay));
        float clampedZ = horizontalClampRequired ? az * horizontalClampMultiplier : az;
        sphereToClosestLocalB.set(clampedX + cylinderLocalOffsetB.x, clampedY + cylinderLocalOffsetB.y, clampedZ + cylinderLocalOffsetB.z);
        Vector3 closestA = Matrix3x3.transform(sphereToClosestLocalB, orientationMatrixB, lanes.closestA[i]);
        float contactDistanceFromSphereCenter = (float) Math.sqrt(closestA.x * closestA.x + closestA.y * closestA.y + closestA.z * closestA.z);
        // The normal points from B to A.
        float scale = -1f / contactDistanceFromSphereCenter;
        lanes.normal[i].set(closestA.x * scale, closestA.y * scale, closestA.z * scale);
        float distance = contactDistanceFromSphereCenter - a.radius;
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance < 0;
    }
}

package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of SphereCylinderTester. */
public final class SphereCylinderTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new SphereCylinderTester();
    }

    private final Matrix3x3 orientationMatrixB = new Matrix3x3();
    private final Vector3 cylinderLocalOffsetA = new Vector3(), sphereToContactLocalB = new Vector3(), localNormal = new Vector3();
    private final Vector3 offsetA = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Sphere a = (Sphere) shapeA;
        Cylinder b = (Cylinder) shapeB;
        Matrix3x3.createFromQuaternion(orientationB, orientationMatrixB);
        // ComputeSphereToClosest: clamp the sphere center onto the cylinder in its local space.
        Matrix3x3.transformTranspose(offsetB, orientationMatrixB, cylinderLocalOffsetA).negate();
        float horizontalOffsetLength = (float) Math.sqrt(cylinderLocalOffsetA.x * cylinderLocalOffsetA.x + cylinderLocalOffsetA.z * cylinderLocalOffsetA.z);
        float inverseHorizontalOffsetLength = 1f / horizontalOffsetLength;
        boolean horizontalClampRequired = horizontalOffsetLength > b.radius;
        float horizontalClampMultiplier = b.radius * inverseHorizontalOffsetLength;
        float clampedX = horizontalClampRequired ? cylinderLocalOffsetA.x * horizontalClampMultiplier : cylinderLocalOffsetA.x;
        float clampedY = Math.min(b.halfLength, Math.max(-b.halfLength, cylinderLocalOffsetA.y));
        float clampedZ = horizontalClampRequired ? cylinderLocalOffsetA.z * horizontalClampMultiplier : cylinderLocalOffsetA.z;
        sphereToContactLocalB.set(clampedX - cylinderLocalOffsetA.x, clampedY - cylinderLocalOffsetA.y, clampedZ - cylinderLocalOffsetA.z);
        Matrix3x3.transform(sphereToContactLocalB, orientationMatrixB, offsetA);

        float depthY = b.halfLength - Math.abs(cylinderLocalOffsetA.y);
        float horizontalDepth = b.radius - horizontalOffsetLength;
        boolean useDepthY = depthY <= horizontalDepth;
        float contactDistanceFromSphereCenter = sphereToContactLocalB.length();
        boolean useInternal = contactDistanceFromSphereCenter < 1e-7f;
        if (useInternal) {
            // The sphere center is inside the cylinder: push out along the axis of least depth.
            if (useDepthY) {
                localNormal.set(0, cylinderLocalOffsetA.y > 0 ? 1 : -1, 0);
            } else if (horizontalOffsetLength <= b.radius * 1e-5f) {
                localNormal.set(1, 0, 0);
            } else {
                localNormal.set(cylinderLocalOffsetA.x * inverseHorizontalOffsetLength, 0, cylinderLocalOffsetA.z * inverseHorizontalOffsetLength);
            }
        } else {
            localNormal.scale(sphereToContactLocalB, -1f / contactDistanceFromSphereCenter);
        }
        float depth = (useInternal ? (useDepthY ? depthY : horizontalDepth) : -contactDistanceFromSphereCenter) + a.radius;
        manifold.count = 0;
        Matrix3x3.transform(localNormal, orientationMatrixB, manifold.normal);
        if (depth >= -speculativeMargin)
            manifold.add(offsetA, depth, 0);
    }
}

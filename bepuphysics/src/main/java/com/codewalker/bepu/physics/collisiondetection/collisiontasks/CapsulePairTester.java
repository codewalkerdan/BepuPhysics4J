package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of CapsulePairTester. */
public final class CapsulePairTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CapsulePairTester();
    }

    private final Vector3 xa = new Vector3();
    private final Vector3 da = new Vector3();
    private final Vector3 db = new Vector3();
    private final Vector3 normal = new Vector3();
    private final Vector3 planeNormal = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Capsule a = (Capsule) shapeA;
        Capsule b = (Capsule) shapeB;
        Quaternion.transformUnitX(orientationA, xa);
        Quaternion.transformUnitY(orientationA, da);
        Quaternion.transformUnitY(orientationB, db);
        float daOffsetB = Vector3.dot(da, offsetB);
        float dbOffsetB = Vector3.dot(db, offsetB);
        float dadb = Vector3.dot(da, db);
        // Closest points between the infinite lines.
        float ta = (daOffsetB - dbOffsetB * dadb) / Math.max(1e-15f, 1f - dadb * dadb);
        float tb = ta * dadb - dbOffsetB;
        // Clamp to the overlapping interval of the segments projected onto each other.
        float absdadb = Math.abs(dadb);
        float bOntoAOffset = b.halfLength * absdadb;
        float aOntoBOffset = a.halfLength * absdadb;
        float aMin = Math.max(-a.halfLength, Math.min(a.halfLength, daOffsetB - bOntoAOffset));
        float aMax = Math.min(a.halfLength, Math.max(-a.halfLength, daOffsetB + bOntoAOffset));
        float bMin = Math.max(-b.halfLength, Math.min(b.halfLength, -aOntoBOffset - dbOffsetB));
        float bMax = Math.min(b.halfLength, Math.max(-b.halfLength, aOntoBOffset - dbOffsetB));
        ta = Math.min(Math.max(ta, aMin), aMax);
        tb = Math.min(Math.max(tb, bMin), bMax);

        float nx = da.x * ta - (db.x * tb + offsetB.x);
        float ny = da.y * ta - (db.y * tb + offsetB.y);
        float nz = da.z * ta - (db.z * tb + offsetB.z);
        float distance = (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (distance > 1e-7f) {
            float inverseDistance = 1f / distance;
            normal.set(nx * inverseDistance, ny * inverseDistance, nz * inverseDistance);
        } else {
            normal.set(xa);
        }
        // Blend toward a two contact interval when the capsules are nearly parallel in the plane of the normal.
        planeNormal.cross(db, normal);
        float planeNormalLengthSquared = planeNormal.lengthSquared();
        float numeratorUnsquared = Vector3.dot(da, planeNormal);
        float squaredAngle = planeNormalLengthSquared < 1e-10f ? 0 : numeratorUnsquared * numeratorUnsquared / planeNormalLengthSquared;
        final float lowerThresholdAngle = 0.01f;
        final float upperThresholdAngle = 0.05f;
        final float lowerThreshold = lowerThresholdAngle * lowerThresholdAngle;
        final float upperThreshold = upperThresholdAngle * upperThresholdAngle;
        float intervalWeight = Math.max(0, Math.min(1, (upperThreshold - squaredAngle) * (1f / (upperThreshold - lowerThreshold))));
        float weightedTa = ta - ta * intervalWeight;
        aMin = intervalWeight * aMin + weightedTa;
        aMax = intervalWeight * aMax + weightedTa;

        float a0x = da.x * aMin, a0y = da.y * aMin, a0z = da.z * aMin;
        float a1x = da.x * aMax, a1y = da.y * aMax, a1z = da.z * aMax;
        float dbNormal = Vector3.dot(db, normal);
        float b0Normal = (a0x - offsetB.x) * normal.x + (a0y - offsetB.y) * normal.y + (a0z - offsetB.z) * normal.z;
        float b1Normal = (a1x - offsetB.x) * normal.x + (a1y - offsetB.y) * normal.y + (a1z - offsetB.z) * normal.z;
        float inverseDadb = 1f / dadb;
        float projectedTb0 = Math.max(bMin, Math.min(bMax, (aMin - daOffsetB) * inverseDadb));
        float projectedTb1 = Math.max(bMin, Math.min(bMax, (aMax - daOffsetB) * inverseDadb));
        boolean capsulesArePerpendicular = Math.abs(dadb) < 1e-7f;
        float distance0 = capsulesArePerpendicular ? distance : b0Normal - dbNormal * projectedTb0;
        float distance1 = capsulesArePerpendicular ? distance : b1Normal - dbNormal * projectedTb1;
        float combinedRadius = a.radius + b.radius;
        float depth0 = combinedRadius - distance0;
        float depth1 = combinedRadius - distance1;
        float push0 = depth0 * 0.5f - a.radius;
        float push1 = depth1 * 0.5f - a.radius;

        float minimumAcceptedDepth = -speculativeMargin;
        manifold.count = 0;
        manifold.normal.set(normal);
        if (depth0 >= minimumAcceptedDepth)
            manifold.add(a0x + normal.x * push0, a0y + normal.y * push0, a0z + normal.z * push0, depth0, 0);
        if (depth1 >= minimumAcceptedDepth && aMax - aMin > 1e-7f * a.halfLength)
            manifold.add(a1x + normal.x * push1, a1y + normal.y * push1, a1z + normal.z * push1, depth1, 1);
    }
}

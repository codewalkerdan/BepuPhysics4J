package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Port of CapsuleCylinderTester. Also hosts the segment helpers shared with {@link CylinderPairTester}. */
public final class CapsuleCylinderTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CapsuleCylinderTester();
    }

    private final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3(), rA = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3(), localOffsetA = new Vector3(), localNormal = new Vector3();
    private final Vector3 p = new Vector3(), clamped = new Vector3(), scratch = new Vector3(), internalEdgeNormal = new Vector3();
    private final Vector3 aToSideSegmentCenter = new Vector3(), contact0 = new Vector3(), contact1 = new Vector3();
    private final Vector3 capsuleTangent = new Vector3(), faceNormalA = new Vector3(), offset0 = new Vector3(), offset1 = new Vector3();
    private final float[] segment = new float[6];
    private final float[] interval = new float[2];

    /** Point on the line at t (p) and that point clamped to the cylinder volume (clamped). */
    private void bounce(Vector3 lineOrigin, Vector3 lineDirection, float t, Cylinder b, float radiusSquared) {
        p.set(lineOrigin).addScaled(lineDirection, t);
        float horizontalDistanceSquared = p.x * p.x + p.z * p.z;
        boolean needHorizontalClamp = horizontalDistanceSquared > radiusSquared;
        float clampScale = b.radius / (float) Math.sqrt(horizontalDistanceSquared);
        clamped.set(needHorizontalClamp ? clampScale * p.x : p.x, Math.max(-b.halfLength, Math.min(b.halfLength, p.y)), needHorizontalClamp ? clampScale * p.z : p.z);
    }

    /**
     * Finds the closest point between a segment (origin, direction, half length) and a cylinder at the origin by
     * bisection-guided "bouncing". Writes the offset from the cylinder to the segment point into {@code offsetFromCylinderToLineSegment}.
     */
    private void getClosestPointBetweenLineSegmentAndCylinder(Vector3 lineOrigin, Vector3 lineDirection, float halfLength, Cylinder b, Vector3 offsetFromCylinderToLineSegment) {
        float min = -halfLength, max = halfLength, t = 0;
        float radiusSquared = b.radius * b.radius;
        float originDot = lineDirection.dot(lineOrigin);
        float epsilon = halfLength * 1e-7f;
        for (int i = 0; i < 12; ++i) {
            bounce(lineOrigin, lineDirection, t, b, radiusSquared);
            float conservativeNewT = Math.max(min, Math.min(max, clamped.dot(lineDirection) - originDot));
            float change = conservativeNewT - t;
            if (Math.abs(change) < epsilon)
                break;
            if (change > 0)
                min = conservativeNewT;
            else
                max = conservativeNewT;
            t = 0.5f * (min + max);
        }
        bounce(lineOrigin, lineDirection, t, b, radiusSquared);
        offsetFromCylinderToLineSegment.sub(p, clamped);
    }

    /**
     * Closest points between segment A (direction da, centered at the origin) and segment B (along local Y, centered at
     * localOffsetB). Outputs {ta, taMin, taMax, tb, tbMin, tbMax}.
     */
    static void getClosestPointsBetweenSegments(Vector3 da, Vector3 localOffsetB, float aHalfLength, float bHalfLength, float[] result) {
        float daOffsetB = da.dot(localOffsetB);
        float dbOffsetB = localOffsetB.y;
        float dadb = da.y;
        float ta = (daOffsetB - dbOffsetB * dadb) / Math.max(1e-15f, 1 - dadb * dadb);
        float tb = ta * dadb - dbOffsetB;
        float absdadb = Math.abs(dadb);
        float bOntoAOffset = bHalfLength * absdadb;
        float aOntoBOffset = aHalfLength * absdadb;
        float taMin = Math.max(-aHalfLength, Math.min(aHalfLength, daOffsetB - bOntoAOffset));
        float taMax = Math.min(aHalfLength, Math.max(-aHalfLength, daOffsetB + bOntoAOffset));
        float tbMin = Math.max(-bHalfLength, Math.min(bHalfLength, -aOntoBOffset - dbOffsetB));
        float tbMax = Math.min(bHalfLength, Math.max(-bHalfLength, aOntoBOffset - dbOffsetB));
        result[0] = Math.min(Math.max(ta, taMin), taMax);
        result[1] = taMin;
        result[2] = taMax;
        result[3] = Math.min(Math.max(tb, tbMin), tbMax);
        result[4] = tbMin;
        result[5] = tbMax;
    }

    /**
     * Interval along segment B (local Y) over which contacts are generated: the full overlap interval when the segments
     * are nearly parallel (as seen along the normal), collapsing to the closest point as they diverge. Outputs {tMin, tMax}.
     */
    static void getContactIntervalBetweenSegments(float aHalfLength, float bHalfLength, Vector3 axisA, Vector3 localNormal,
                                                  float inverseHorizontalNormalLengthSquaredB, Vector3 offsetB, float[] segmentScratch, float[] result) {
        getClosestPointsBetweenSegments(axisA, offsetB, aHalfLength, bHalfLength, segmentScratch);
        float tb = segmentScratch[3], tbMin = segmentScratch[4], tbMax = segmentScratch[5];
        float dot = axisA.x * localNormal.z - axisA.z * localNormal.x;
        float squaredAngle = dot * dot * inverseHorizontalNormalLengthSquaredB;
        final float lowerThreshold = 0.02f * 0.02f;
        final float upperThreshold = 0.15f * 0.15f;
        float intervalWeight = Math.max(0, Math.min(1, (upperThreshold - squaredAngle) * (1f / (upperThreshold - lowerThreshold))));
        float weightedTb = tb - tb * intervalWeight;
        result[0] = intervalWeight * tbMin + weightedTb;
        result[1] = intervalWeight * tbMax + weightedTb;
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Capsule a = (Capsule) shapeA;
        Cylinder b = (Cylinder) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRA, worldRB, rA);
        Vector3 capsuleAxis = rA.y;
        Matrix3x3.transformTranspose(offsetB, worldRB, localOffsetB);
        localOffsetA.set(localOffsetB).negate();
        getClosestPointBetweenLineSegmentAndCylinder(localOffsetA, capsuleAxis, a.halfLength, b, localNormal);
        float distanceSquared = localNormal.lengthSquared();
        boolean internalLineSegmentIntersected = distanceSquared < 1e-12f;
        float distance = (float) Math.sqrt(distanceSquared);
        localNormal.scale(1f / distance);
        float depth = internalLineSegmentIntersected ? Float.MAX_VALUE : -distance;
        float negativeMargin = -speculativeMargin;
        if (depth + a.radius < negativeMargin)
            return;
        if (internalLineSegmentIntersected) {
            // The capsule's inner segment touches the cylinder: pick the least-depth direction among the cap and edge candidates.
            float endpointVsCapDepth = b.halfLength + Math.abs(capsuleAxis.y * a.halfLength) - Math.abs(localOffsetA.y);
            if (endpointVsCapDepth < depth) {
                depth = endpointVsCapDepth;
                localNormal.set(0, localOffsetA.y > 0 ? 1 : -1, 0);
            }
            getClosestPointsBetweenSegments(capsuleAxis, localOffsetB, a.halfLength, b.halfLength, segment);
            float ta = segment[0], tb = segment[3];
            scratch.scale(capsuleAxis, ta).sub(localOffsetB);
            scratch.y -= tb;
            float offsetLength = scratch.length();
            if (offsetLength < 1e-7f)
                internalEdgeNormal.set(1, 0, 0);
            else
                internalEdgeNormal.scale(scratch, 1f / offsetLength);
            float centerSeparationAlongNormal = localOffsetA.dot(internalEdgeNormal);
            float cylinderContribution = Math.abs(b.halfLength * internalEdgeNormal.y)
                    + b.radius * (float) Math.sqrt(Math.max(0, 1 - internalEdgeNormal.y * internalEdgeNormal.y));
            float capsuleContribution = Math.abs(capsuleAxis.dot(internalEdgeNormal)) * a.halfLength;
            float internalEdgeDepth = cylinderContribution + capsuleContribution - centerSeparationAlongNormal;
            if (internalEdgeDepth < depth) {
                depth = internalEdgeDepth;
                localNormal.set(internalEdgeNormal);
            }
        }
        depth += a.radius;
        if (depth < negativeMargin)
            return;

        boolean useCapContacts = Math.abs(localNormal.y) > 0.70710678118f;
        int contactCount;
        if (useCapContacts) {
            // Clip the capsule's segment (projected along the normal onto the cap plane) against the cap circle.
            float capHeight = localNormal.y > 0 ? b.halfLength : -b.halfLength;
            float inverseNormalY = 1f / localNormal.y;
            float ex = capsuleAxis.x * a.halfLength, ey = capsuleAxis.y * a.halfLength, ez = capsuleAxis.z * a.halfLength;
            float px = localOffsetA.x + ex, py = localOffsetA.y + ey - capHeight, pz = localOffsetA.z + ez;
            float nx = localOffsetA.x - ex, ny = localOffsetA.y - ey - capHeight, nz = localOffsetA.z - ez;
            float tNegative = ny * inverseNormalY;
            float tPositive = py * inverseNormalY;
            float projectedNegativeX = nx - localNormal.x * tNegative, projectedNegativeY = nz - localNormal.z * tNegative;
            float projectedPositiveX = px - localNormal.x * tPositive, projectedPositiveY = pz - localNormal.z * tPositive;
            float projectedOffsetX = projectedPositiveX - projectedNegativeX, projectedOffsetY = projectedPositiveY - projectedNegativeY;
            float coefficientC = projectedNegativeX * projectedNegativeX + projectedNegativeY * projectedNegativeY - b.radius * b.radius;
            float coefficientB = projectedNegativeX * projectedOffsetX + projectedNegativeY * projectedOffsetY;
            float coefficientA = projectedOffsetX * projectedOffsetX + projectedOffsetY * projectedOffsetY;
            float inverseA = 1f / coefficientA;
            float tOffset = (float) Math.sqrt(Math.max(0, coefficientB * coefficientB - coefficientA * coefficientC)) * inverseA;
            float tBase = -coefficientB * inverseA;
            float tMin = Math.max(0, Math.min(1, tBase - tOffset));
            float tMax = Math.max(0, Math.min(1, tBase + tOffset));
            if (Math.abs(coefficientA) < 1e-12f) {
                tMin = 0;
                tMax = 0;
            }
            contact0.set(tMin * projectedOffsetX + projectedNegativeX, capHeight, tMin * projectedOffsetY + projectedNegativeY);
            contact1.set(tMax * projectedOffsetX + projectedNegativeX, capHeight, tMax * projectedOffsetY + projectedNegativeY);
            contactCount = tMax - tMin > 1e-5f ? 2 : 1;
        } else {
            // Side contacts: the capsule segment against the cylinder's side line closest to the normal.
            float inverseHorizontalNormalLengthSquared = 1f / (localNormal.x * localNormal.x + localNormal.z * localNormal.z);
            float scale = b.radius * (float) Math.sqrt(inverseHorizontalNormalLengthSquared);
            float cylinderSegmentOffsetX = localNormal.x * scale;
            float cylinderSegmentOffsetZ = localNormal.z * scale;
            aToSideSegmentCenter.set(localOffsetB.x + cylinderSegmentOffsetX, localOffsetB.y, localOffsetB.z + cylinderSegmentOffsetZ);
            getContactIntervalBetweenSegments(a.halfLength, b.halfLength, capsuleAxis, localNormal, inverseHorizontalNormalLengthSquared, aToSideSegmentCenter, segment, interval);
            contact0.set(cylinderSegmentOffsetX, interval[0], cylinderSegmentOffsetZ);
            contact1.set(cylinderSegmentOffsetX, interval[1], cylinderSegmentOffsetZ);
            contactCount = Math.abs(interval[1] - interval[0]) < b.halfLength * 1e-5f ? 1 : 2;
        }
        // Depths: distance along the normal from the capsule's "face" (the plane containing its axis) to the contacts.
        capsuleTangent.cross(localNormal, capsuleAxis);
        faceNormalA.cross(capsuleTangent, capsuleAxis);
        float faceNormalADotLocalNormal = faceNormalA.dot(localNormal);
        float inverseFaceNormalADotLocalNormal = 1f / faceNormalADotLocalNormal;
        float t0 = offset0.add(localOffsetB, contact0).dot(faceNormalA) * inverseFaceNormalADotLocalNormal;
        float t1 = offset1.add(localOffsetB, contact1).dot(faceNormalA) * inverseFaceNormalADotLocalNormal;
        float depth0 = a.radius + t0;
        float depth1 = a.radius + t1;
        boolean collapse = Math.abs(faceNormalADotLocalNormal) < 1e-7f;
        if (collapse)
            depth0 = depth;
        Matrix3x3.transform(localNormal, worldRB, manifold.normal);
        if (depth0 >= negativeMargin) {
            Matrix3x3.transform(offset0, worldRB, scratch);
            manifold.add(scratch, depth0, 0);
        }
        if (contactCount == 2 && !collapse && depth1 >= negativeMargin) {
            Matrix3x3.transform(offset1, worldRB, scratch);
            manifold.add(scratch, depth1, 1);
        }
    }
}

package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.DepthRefiner;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of CylinderPairTester. After the depth refiner finds the normal (in B's local space), the contact feature is
 * chosen per cylinder (cap if the normal is within 45 degrees of its axis, side otherwise) and contacts come from
 * cap-cap, cap-side or side-side clipping.
 */
public final class CylinderPairTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CylinderPairTester();
    }

    private final DepthRefiner<Cylinder, Cylinder> refiner = new DepthRefiner<>(SupportFinder.CYLINDER, SupportFinder.CYLINDER);
    private final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3(), rA = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3(), localOffsetA = new Vector3(), localNormal = new Vector3();
    private final Vector3 capCenterA = new Vector3(), extremeAHorizontalOffset = new Vector3(), capFeatureNormalA = new Vector3();
    private final Vector3 featureNormalA = new Vector3(), featurePositionA = new Vector3(), sideFeatureNormalA = new Vector3();
    private final Vector3 sideCenterA = new Vector3(), sideCenterB = new Vector3(), sideLineEndA = new Vector3(), sideLineEndB = new Vector3();
    private final Vector3 point3D = new Vector3(), scratch = new Vector3(), worldContact = new Vector3(), sideCenterAToLineB = new Vector3();
    private final Vector3[] contacts = {new Vector3(), new Vector3(), new Vector3(), new Vector3()};
    private final boolean[] contactExists = new boolean[4];
    private final float[] segment = new float[6], interval = new float[2];
    // 2D projection output and line-circle intersection output.
    private float projectedX, projectedY, tMin, tMax;

    private void projectOntoCapA(float inverseNDotAY, Vector3 point) {
        float tDistance = scratch.sub(capCenterA, point).dot(rA.y);
        float tBOnA = tDistance * inverseNDotAY;
        scratch.set(point).addScaled(localNormal, tBOnA).sub(capCenterA);
        projectedX = scratch.dot(rA.x);
        projectedY = scratch.dot(rA.z);
    }

    private void projectOntoCapA(float capCenterBY, float inverseNDotAY, float x, float y) {
        point3D.set(x, capCenterBY, y);
        projectOntoCapA(inverseNDotAY, point3D);
    }

    private void projectOntoCapB(float capCenterBY, float inverseLocalNormalY, Vector3 point) {
        float tAOnB = (point.y - capCenterBY) * inverseLocalNormalY;
        projectedX = point.x - localNormal.x * tAOnB;
        projectedY = point.z - localNormal.z * tAOnB;
    }

    private void intersectLineCircle(float positionX, float positionY, float directionX, float directionY, float radius) {
        float a = directionX * directionX + directionY * directionY;
        float inverseA = 1f / a;
        float b = positionX * directionX + positionY * directionY;
        float c = positionX * positionX + positionY * positionY - radius * radius;
        float tOffset = (float) Math.sqrt(Math.max(0, b * b - a * c)) * inverseA;
        float tBase = -b * inverseA;
        if (Math.abs(a) < 1e-12f) {
            tMin = tBase;
            tMax = tBase;
        } else {
            tMin = tBase - tOffset;
            tMax = tBase + tOffset;
        }
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Cylinder a = (Cylinder) shapeA;
        Cylinder b = (Cylinder) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRA, worldRB, rA);
        Matrix3x3.transformTranspose(offsetB, worldRB, localOffsetB);
        localOffsetA.set(localOffsetB).negate();
        float length = localOffsetA.length();
        if (length < 1e-10f)
            localNormal.set(0, 1, 0);
        else
            localNormal.scale(localOffsetA, 1f / length);
        float depthThreshold = -speculativeMargin;
        float epsilonScale = Math.min(Math.max(a.halfLength, a.radius), Math.max(b.halfLength, b.radius));
        refiner.findMinimumDepth(b, a, localOffsetA, rA, localNormal, epsilonScale * 1e-6f, depthThreshold, 25);
        float depth = refiner.depth;
        localNormal.set(refiner.normal);
        Vector3 closestOnB = refiner.witnessOnA;
        Matrix3x3.transform(localNormal, worldRB, manifold.normal);
        if (depth < depthThreshold)
            return;

        float nDotAY = rA.y.dot(localNormal);
        float inverseNDotAY = 1f / nDotAY;
        float inverseLocalNormalY = 1f / localNormal.y;
        capCenterA.scale(rA.y, nDotAY > 0 ? -a.halfLength : a.halfLength).add(localOffsetA);
        float capCenterBY = localNormal.y < 0 ? -b.halfLength : b.halfLength;
        final float capThreshold = 0.70710678118f;
        boolean useCapA = Math.abs(nDotAY) > capThreshold;
        boolean useCapB = Math.abs(localNormal.y) > capThreshold;
        for (int i = 0; i < 4; ++i)
            contactExists[i] = false;

        // Extreme point of A along the normal, made horizontal relative to A's axis (for the side features).
        extremeAHorizontalOffset.set(closestOnB).addScaled(localNormal, -depth).sub(localOffsetA);
        float verticalDot = extremeAHorizontalOffset.dot(rA.y);
        extremeAHorizontalOffset.addScaled(rA.y, -verticalDot);
        float extremeBX = closestOnB.x, extremeBY = closestOnB.z;
        capFeatureNormalA.set(rA.y);
        if (nDotAY > 0)
            capFeatureNormalA.negate();
        featureNormalA.set(capFeatureNormalA);
        featurePositionA.set(capCenterA);

        if (useCapA && useCapB) {
            final float parallelThreshold = 0.9999f;
            final float inverseParallelInterpolationSpan = 1f / (0.99995f - parallelThreshold);
            float absADot = Math.abs(nDotAY);
            float absBDot = Math.abs(localNormal.y);
            boolean bothNotParallel = absADot < parallelThreshold && absBDot < parallelThreshold;
            float capContact0X = extremeBX, capContact0Y = extremeBY;
            if (!bothNotParallel) {
                // At least one cap is (nearly) parallel to the other: generate a four point manifold from two lines.
                projectOntoCapB(capCenterBY, inverseLocalNormalY, capCenterA);
                float capCenterAOnBX = projectedX, capCenterAOnBY = projectedY;
                float horizontalOffsetLength = (float) Math.sqrt(capCenterAOnBX * capCenterAOnBX + capCenterAOnBY * capCenterAOnBY);
                float inverseHorizontalOffsetLength = 1f / horizontalOffsetLength;
                float directionX, directionY;
                if (horizontalOffsetLength < 1e-14f) {
                    directionX = 1;
                    directionY = 0;
                } else {
                    directionX = capCenterAOnBX * inverseHorizontalOffsetLength;
                    directionY = capCenterAOnBY * inverseHorizontalOffsetLength;
                }
                // First line: through B's cap center along the center offset, clipped by both circles.
                float initialLineStartX = directionX * b.radius, initialLineStartY = directionY * b.radius;
                float lineEndX = -initialLineStartX, lineEndY = -initialLineStartY;
                projectOntoCapA(capCenterBY, inverseNDotAY, initialLineStartX, initialLineStartY);
                float lineStartOnAX = projectedX, lineStartOnAY = projectedY;
                projectOntoCapA(capCenterBY, inverseNDotAY, lineEndX, lineEndY);
                intersectLineCircle(lineStartOnAX, lineStartOnAY, projectedX - lineStartOnAX, projectedY - lineStartOnAY, a.radius);
                float firstLineTMin = Math.max(tMin, 0);
                float firstLineTMax = Math.min(tMax, 1);
                float lineDirectionOnBX = lineEndX - initialLineStartX, lineDirectionOnBY = lineEndY - initialLineStartY;
                capContact0X = initialLineStartX + lineDirectionOnBX * firstLineTMin;
                capContact0Y = initialLineStartY + lineDirectionOnBY * firstLineTMin;
                float capContact1X = initialLineStartX + lineDirectionOnBX * firstLineTMax;
                float capContact1Y = initialLineStartY + lineDirectionOnBY * firstLineTMax;
                // Second line: perpendicular, through the circles' intersection chord.
                // Concentric caps: bepu computes 0 * inf (NaN) here when the radii match; start the second line at the center.
                float circleIntersectionT = horizontalOffsetLength < 1e-14f ? 0
                        : 0.5f * (horizontalOffsetLength + (b.radius * b.radius - a.radius * a.radius) * inverseHorizontalOffsetLength);
                float secondLineStartT = Math.min(horizontalOffsetLength, Math.max(0, circleIntersectionT));
                float secondLineStartOnBX = directionX * secondLineStartT, secondLineStartOnBY = directionY * secondLineStartT;
                float secondLineDirectionOnBX = directionY, secondLineDirectionOnBY = -directionX;
                projectOntoCapA(capCenterBY, inverseNDotAY, secondLineStartOnBX, secondLineStartOnBY);
                float secondLineStartOnAX = projectedX, secondLineStartOnAY = projectedY;
                projectOntoCapA(capCenterBY, inverseNDotAY, secondLineStartOnBX + secondLineDirectionOnBX, secondLineStartOnBY + secondLineDirectionOnBY);
                intersectLineCircle(secondLineStartOnAX, secondLineStartOnAY, projectedX - secondLineStartOnAX, projectedY - secondLineStartOnAY, a.radius);
                float secondLineTMinA = tMin, secondLineTMaxA = tMax;
                intersectLineCircle(secondLineStartOnBX, secondLineStartOnBY, secondLineDirectionOnBX, secondLineDirectionOnBY, b.radius);
                float secondLineTMin = Math.max(secondLineTMinA, tMin);
                float secondLineTMax = Math.min(secondLineTMaxA, tMax);
                float capContact2X = secondLineStartOnBX + secondLineDirectionOnBX * secondLineTMin;
                float capContact2Y = secondLineStartOnBY + secondLineDirectionOnBY * secondLineTMin;
                float capContact3X = secondLineStartOnBX + secondLineDirectionOnBX * secondLineTMax;
                float capContact3Y = secondLineStartOnBY + secondLineDirectionOnBY * secondLineTMax;
                // Replace the contact closest to the deepest point with it, unless the caps are fully parallel.
                float weightAParallel = Math.max(0, Math.min(1, (absADot - parallelThreshold) * inverseParallelInterpolationSpan));
                float weightBParallel = Math.max(0, Math.min(1, (absBDot - parallelThreshold) * inverseParallelInterpolationSpan));
                float parallelWeight = weightAParallel * weightBParallel;
                float extremeWeight = 1 - parallelWeight;
                float centerToExtremeX = extremeBX - secondLineStartOnBX, centerToExtremeY = extremeBY - secondLineStartOnBY;
                float replaceDot0 = directionX * centerToExtremeX + directionY * centerToExtremeY;
                float replaceDot2 = secondLineDirectionOnBX * centerToExtremeX + secondLineDirectionOnBY * centerToExtremeY;
                boolean replace0Or1 = Math.abs(replaceDot0) > Math.abs(replaceDot2);
                if (replace0Or1 && replaceDot0 > 0) {
                    capContact0X = extremeBX * extremeWeight + capContact0X * parallelWeight;
                    capContact0Y = extremeBY * extremeWeight + capContact0Y * parallelWeight;
                } else if (replace0Or1) {
                    capContact1X = extremeBX * extremeWeight + capContact1X * parallelWeight;
                    capContact1Y = extremeBY * extremeWeight + capContact1Y * parallelWeight;
                } else if (replaceDot2 < 0) {
                    capContact2X = extremeBX * extremeWeight + capContact2X * parallelWeight;
                    capContact2Y = extremeBY * extremeWeight + capContact2Y * parallelWeight;
                } else {
                    capContact3X = extremeBX * extremeWeight + capContact3X * parallelWeight;
                    capContact3Y = extremeBY * extremeWeight + capContact3Y * parallelWeight;
                }
                contacts[1].set(capContact1X, capCenterBY, capContact1Y);
                contacts[2].set(capContact2X, capCenterBY, capContact2Y);
                contacts[3].set(capContact3X, capCenterBY, capContact3Y);
                contactExists[1] = firstLineTMax > firstLineTMin;
                contactExists[2] = contactExists[1];
                contactExists[3] = contactExists[1] && secondLineTMax > secondLineTMin;
            }
            contacts[0].set(capContact0X, capCenterBY, capContact0Y);
            contactExists[0] = true;
        }

        // Side feature of A: the line on A's side through the extreme point, with normal perpendicular to A's axis.
        float ax = rA.x.dot(localNormal);
        float az = rA.z.dot(localNormal);
        float inverseHorizontalNormalLengthA = 1f / (float) Math.sqrt(ax * ax + az * az);
        sideFeatureNormalA.scale(rA.x, ax * inverseHorizontalNormalLengthA).addScaled(rA.z, az * inverseHorizontalNormalLengthA);
        sideCenterA.add(extremeAHorizontalOffset, localOffsetA);
        sideCenterB.set(extremeBX, 0, extremeBY);

        if (useCapA != useCapB) {
            // Cap versus side: clip the side line, projected onto the cap plane, against the cap circle.
            float lineStartX, lineStartY, lineEndX, lineEndY;
            if (useCapA) {
                sideLineEndB.set(sideCenterB.x, 1, sideCenterB.z);
                projectOntoCapA(inverseNDotAY, sideCenterB);
                lineStartX = projectedX;
                lineStartY = projectedY;
                projectOntoCapA(inverseNDotAY, sideLineEndB);
            } else {
                sideLineEndA.add(sideCenterA, rA.y);
                projectOntoCapB(capCenterBY, inverseLocalNormalY, sideCenterA);
                lineStartX = projectedX;
                lineStartY = projectedY;
                projectOntoCapB(capCenterBY, inverseLocalNormalY, sideLineEndA);
            }
            lineEndX = projectedX;
            lineEndY = projectedY;
            float radius = useCapA ? a.radius : b.radius;
            float sideHalfLength = useCapA ? b.halfLength : a.halfLength;
            float directionX = lineEndX - lineStartX, directionY = lineEndY - lineStartY;
            intersectLineCircle(lineStartX, lineStartY, directionX, directionY, radius);
            float clampedTMin = Math.min(sideHalfLength, Math.max(-sideHalfLength, tMin));
            float clampedTMax = Math.min(sideHalfLength, tMax);
            if (useCapA) {
                contacts[0].set(sideCenterB.x, clampedTMin, sideCenterB.z);
                contacts[1].set(sideCenterB.x, clampedTMax, sideCenterB.z);
                featureNormalA.set(capFeatureNormalA);
                featurePositionA.set(capCenterA);
            } else {
                contacts[0].set(lineStartX + clampedTMin * directionX, capCenterBY, lineStartY + clampedTMin * directionY);
                contacts[1].set(lineStartX + clampedTMax * directionX, capCenterBY, lineStartY + clampedTMax * directionY);
                featureNormalA.set(sideFeatureNormalA);
                featurePositionA.set(sideCenterA);
            }
            contactExists[0] = true;
            contactExists[1] = clampedTMax > clampedTMin;
        }

        if (!useCapA && !useCapB) {
            // Side versus side: the interval along B's side line facing A's side line.
            sideCenterAToLineB.set(sideCenterA).negate();
            float inverseHorizontalNormalLengthSquaredB = 1f / (localNormal.x * localNormal.x + localNormal.z * localNormal.z);
            CapsuleCylinderTester.getContactIntervalBetweenSegments(a.halfLength, b.halfLength, rA.y, localNormal, inverseHorizontalNormalLengthSquaredB, sideCenterAToLineB, segment, interval);
            contacts[0].set(extremeBX, interval[0], extremeBY);
            contacts[1].set(extremeBX, interval[1], extremeBY);
            contactExists[0] = true;
            contactExists[1] = interval[1] > interval[0];
            featureNormalA.set(sideFeatureNormalA);
            featurePositionA.set(sideCenterA);
        }

        // Depth of each contact: distance along the normal from A's feature plane.
        float inverseFeatureNormalADotLocalNormal = 1f / featureNormalA.dot(localNormal);
        for (int i = 0; i < 4; ++i) {
            if (!contactExists[i])
                continue;
            float contactDepth = scratch.sub(contacts[i], featurePositionA).dot(featureNormalA) * inverseFeatureNormalADotLocalNormal;
            if (contactDepth < depthThreshold)
                continue;
            scratch.add(contacts[i], localOffsetB);
            Matrix3x3.transform(scratch, worldRB, worldContact);
            manifold.add(worldContact, contactDepth, i);
        }
    }
}

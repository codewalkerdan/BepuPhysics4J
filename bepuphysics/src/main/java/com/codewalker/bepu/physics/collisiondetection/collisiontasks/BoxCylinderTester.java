package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Box;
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
 * Port of BoxCylinderTester. The depth refiner finds the minimum depth normal (in the cylinder's local space), then
 * contacts come either from clipping the box face against the cylinder cap (cap case) or from clipping the cylinder's
 * side line against the box face (side case).
 */
public final class BoxCylinderTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new BoxCylinderTester();
    }

    private final DepthRefiner<Cylinder, Box> refiner = new DepthRefiner<>(SupportFinder.CYLINDER, SupportFinder.BOX);
    private final ManifoldCandidates candidates = new ManifoldCandidates(12);
    private final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3(), rA = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3(), localOffsetA = new Vector3(), localNormal = new Vector3(), localNormalInA = new Vector3();
    private final Vector3 boxFaceNormal = new Vector3(), boxFaceX = new Vector3(), boxFaceY = new Vector3(), boxFaceCenter = new Vector3();
    private final Vector3 boxFaceXOffset = new Vector3(), boxFaceYOffset = new Vector3();
    private final Vector3 v00 = new Vector3(), v01 = new Vector3(), v10 = new Vector3(), v11 = new Vector3();
    private final Vector3 capCenterToBoxFaceCenter = new Vector3(), tangentBX = new Vector3(1, 0, 0), tangentBY = new Vector3(0, 0, 1);
    private final Vector3 edgeNormalX = new Vector3(), edgeNormalY = new Vector3(), scratch = new Vector3(), worldContact = new Vector3();
    // 2D points projected onto the cap plane: p00, p01, p10, p11 and the four interior points.
    private final float[] px = new float[4], py = new float[4];
    private final float[] interiorX = new float[4], interiorY = new float[4];
    private float tMin, tMax;
    private boolean intersected;

    /** Line vs circle (centered at the origin) intersection interval in units of the line direction. */
    void intersectLineCircle(float positionX, float positionY, float directionX, float directionY, float radius) {
        float a = Math.max(directionX * directionX + directionY * directionY, 2e-38f);
        float inverseA = 1f / a;
        float b = positionX * directionX + positionY * directionY;
        float c = positionX * positionX + positionY * positionY - radius * radius;
        float d = b * b - a * c;
        intersected = d >= 0;
        float tOffset = (float) Math.sqrt(Math.max(0, d)) * inverseA;
        float tBase = -b * inverseA;
        tMin = Math.min(Math.max(tBase - tOffset, 0), 1);
        tMax = Math.min(Math.max(tBase + tOffset, 0), 1);
    }

    private void addCandidatesForEdge(int start, int end, int edgeId, float radius) {
        float startX = px[start], startY = py[start];
        float offsetX = px[end] - startX, offsetY = py[end] - startY;
        intersectLineCircle(startX, startY, offsetX, offsetY, radius);
        if (!intersected)
            return;
        if (tMin < tMax && tMin > 0)
            candidates.add(startX + offsetX * tMin, startY + offsetY * tMin, edgeId);
        if (tMax > 0)
            candidates.add(startX + offsetX * tMax, startY + offsetY * tMax, edgeId + 4);
    }

    /** Port of GenerateInteriorPoints: four cap points (one replaced by the deepest point unless the cap is parallel). */
    static void generateInteriorPoints(Cylinder cylinder, Vector3 cylinderLocalNormal, Vector3 localClosestOnCylinder, float[] x, float[] y) {
        float parallelWeight = Math.max(0, Math.min(1, (Math.abs(cylinderLocalNormal.y) - 0.9999f) * (1f / 0.00005f)));
        float deepestWeight = 1 - parallelWeight;
        boolean replaceX = Math.abs(localClosestOnCylinder.x) > Math.abs(localClosestOnCylinder.z);
        boolean replace0 = localClosestOnCylinder.x > 0 && replaceX;
        boolean replace1 = localClosestOnCylinder.x <= 0 && replaceX;
        boolean replace2 = localClosestOnCylinder.z > 0 && !replaceX;
        boolean replace3 = localClosestOnCylinder.z <= 0 && !replaceX;
        float scaledRadius = parallelWeight * cylinder.radius;
        x[0] = replace0 ? deepestWeight * localClosestOnCylinder.x + scaledRadius : cylinder.radius;
        y[0] = replace0 ? deepestWeight * localClosestOnCylinder.z : 0;
        x[1] = replace1 ? deepestWeight * localClosestOnCylinder.x - scaledRadius : -cylinder.radius;
        y[1] = replace1 ? deepestWeight * localClosestOnCylinder.z : 0;
        x[2] = replace2 ? deepestWeight * localClosestOnCylinder.x : 0;
        y[2] = replace2 ? deepestWeight * localClosestOnCylinder.z + scaledRadius : cylinder.radius;
        x[3] = replace3 ? deepestWeight * localClosestOnCylinder.x : 0;
        y[3] = replace3 ? deepestWeight * localClosestOnCylinder.z - scaledRadius : -cylinder.radius;
    }

    private static void projectOntoCapB(float capCenterBY, float inverseLocalNormalY, Vector3 localNormal, Vector3 point, float[] x, float[] y, int index) {
        float tAOnB = (point.y - capCenterBY) * inverseLocalNormalY;
        x[index] = point.x - localNormal.x * tAOnB;
        y[index] = point.z - localNormal.z * tAOnB;
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Box a = (Box) shapeA;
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
        float epsilonScale = Math.min(Math.max(a.halfWidth, Math.max(a.halfHeight, a.halfLength)), Math.max(b.halfLength, b.radius));
        refiner.findMinimumDepth(b, a, localOffsetA, rA, localNormal, epsilonScale * 1e-6f, depthThreshold, 25);
        float depth = refiner.depth;
        localNormal.set(refiner.normal);
        Vector3 closestOnB = refiner.witnessOnA;
        Matrix3x3.transform(localNormal, worldRB, manifold.normal);
        if (depth < depthThreshold)
            return;

        // Choose the box face most aligned with the normal (facing the cylinder).
        Matrix3x3.transformTranspose(localNormal, rA, localNormalInA);
        float absX = Math.abs(localNormalInA.x), absY = Math.abs(localNormalInA.y), absZ = Math.abs(localNormalInA.z);
        boolean useX = absX > absY && absX > absZ;
        boolean useY = !useX && absY > absZ;
        boxFaceNormal.set(useX ? rA.x : useY ? rA.y : rA.z);
        boxFaceX.set(useX ? rA.y : useY ? rA.z : rA.x);
        boxFaceY.set(useX ? rA.z : useY ? rA.x : rA.y);
        boolean negateFace = useX ? localNormalInA.x > 0 : useY ? localNormalInA.y > 0 : localNormalInA.z > 0;
        if (negateFace) {
            boxFaceNormal.negate();
            boxFaceX.negate();
            boxFaceY.negate();
        }
        float boxFaceHalfWidth = useX ? a.halfHeight : useY ? a.halfLength : a.halfWidth;
        float boxFaceHalfHeight = useX ? a.halfLength : useY ? a.halfWidth : a.halfHeight;
        float boxFaceNormalOffset = useX ? a.halfWidth : useY ? a.halfHeight : a.halfLength;
        boxFaceCenter.scale(boxFaceNormal, boxFaceNormalOffset).add(localOffsetA);
        boxFaceXOffset.scale(boxFaceX, boxFaceHalfWidth);
        boxFaceYOffset.scale(boxFaceY, boxFaceHalfHeight);
        v00.sub(boxFaceCenter, boxFaceXOffset).sub(boxFaceYOffset);
        v11.add(boxFaceCenter, boxFaceXOffset).add(boxFaceYOffset);
        float capCenterBY = localNormal.y < 0 ? -b.halfLength : b.halfLength;
        boolean useCap = Math.abs(localNormal.y) > 0.70710678118f;
        float inverseFaceNormalDotLocalNormal = 1f / boxFaceNormal.dot(localNormal);
        if (useCap) {
            candidates.clear();
            float inverseLocalNormalY = 1f / localNormal.y;
            v01.sub(boxFaceCenter, boxFaceXOffset).add(boxFaceYOffset);
            v10.add(boxFaceCenter, boxFaceXOffset).sub(boxFaceYOffset);
            // Indices: 0 = p00, 1 = p01, 2 = p10, 3 = p11.
            projectOntoCapB(capCenterBY, inverseLocalNormalY, localNormal, v00, px, py, 0);
            projectOntoCapB(capCenterBY, inverseLocalNormalY, localNormal, v01, px, py, 1);
            projectOntoCapB(capCenterBY, inverseLocalNormalY, localNormal, v10, px, py, 2);
            projectOntoCapB(capCenterBY, inverseLocalNormalY, localNormal, v11, px, py, 3);
            addCandidatesForEdge(0, 2, 0, b.radius); // 00 -> 10
            addCandidatesForEdge(1, 0, 1, b.radius); // 01 -> 00
            addCandidatesForEdge(2, 3, 2, b.radius); // 10 -> 11
            addCandidatesForEdge(3, 1, 3, b.radius); // 11 -> 01
            generateInteriorPoints(b, localNormal, closestOnB, interiorX, interiorY);
            float edge0010X = px[2] - px[0], edge0010Y = py[2] - py[0];
            float edge1011X = px[3] - px[2], edge1011Y = py[3] - py[2];
            float edge0010Plane0 = px[0] * edge0010Y - py[0] * edge0010X;
            float edge0010Plane1 = px[1] * edge0010Y - py[1] * edge0010X;
            float edge1011Plane0 = px[2] * edge1011Y - py[2] * edge1011X;
            float edge1011Plane1 = px[0] * edge1011Y - py[0] * edge1011X;
            float edge0010PlaneMin = Math.min(edge0010Plane0, edge0010Plane1), edge0010PlaneMax = Math.max(edge0010Plane0, edge0010Plane1);
            float edge1011PlaneMin = Math.min(edge1011Plane0, edge1011Plane1), edge1011PlaneMax = Math.max(edge1011Plane0, edge1011Plane1);
            for (int i = 0; i < 4; ++i) {
                float edge0010Dot = interiorX[i] * edge0010Y - interiorY[i] * edge0010X;
                float edge1011Dot = interiorX[i] * edge1011Y - interiorY[i] * edge1011X;
                if (edge0010Dot >= edge0010PlaneMin && edge0010Dot <= edge0010PlaneMax && edge1011Dot >= edge1011PlaneMin && edge1011Dot <= edge1011PlaneMax)
                    candidates.add(interiorX[i], interiorY[i], 8 + i);
            }
            capCenterToBoxFaceCenter.set(boxFaceCenter.x, boxFaceCenter.y - capCenterBY, boxFaceCenter.z);
            candidates.computeDepths(boxFaceNormal, inverseFaceNormalDotLocalNormal, capCenterToBoxFaceCenter, tangentBX, tangentBY);
            candidates.reduce(epsilonScale, depthThreshold);
            for (int i = 0; i < 4; ++i) {
                int c = candidates.reduced[i];
                if (c < 0)
                    continue;
                scratch.set(candidates.x[c], capCenterBY, candidates.y[c]).add(localOffsetB);
                Matrix3x3.transform(scratch, worldRB, worldContact);
                manifold.add(worldContact, candidates.depth[c], candidates.featureId[c]);
            }
        } else {
            // Side case: clip the cylinder's side line (through the witness point) against the box face's edge planes.
            edgeNormalX.cross(boxFaceX, localNormal);
            edgeNormalY.cross(boxFaceY, localNormal);
            float xDenominator = -1f / edgeNormalX.y;
            float yDenominator = -1f / edgeNormalY.y;
            float inverseEdgeNormalXLengthSquared = 1f / edgeNormalX.lengthSquared();
            float inverseEdgeNormalYLengthSquared = 1f / edgeNormalY.lengthSquared();
            float v00ToSideLineX = closestOnB.x - v00.x, v00ToSideLineY = -v00.y, v00ToSideLineZ = closestOnB.z - v00.z;
            float v11ToSideLineX = closestOnB.x - v11.x, v11ToSideLineY = -v11.y, v11ToSideLineZ = closestOnB.z - v11.z;
            float bottomNumerator = edgeNormalX.x * v00ToSideLineX + edgeNormalX.y * v00ToSideLineY + edgeNormalX.z * v00ToSideLineZ;
            float leftNumerator = edgeNormalY.x * v00ToSideLineX + edgeNormalY.y * v00ToSideLineY + edgeNormalY.z * v00ToSideLineZ;
            float topNumerator = edgeNormalX.x * v11ToSideLineX + edgeNormalX.y * v11ToSideLineY + edgeNormalX.z * v11ToSideLineZ;
            float rightNumerator = edgeNormalY.x * v11ToSideLineX + edgeNormalY.y * v11ToSideLineY + edgeNormalY.z * v11ToSideLineZ;
            boolean xInvalid = edgeNormalX.y == 0;
            boolean yInvalid = edgeNormalY.y == 0;
            float tX0 = bottomNumerator * xDenominator, tX1 = topNumerator * xDenominator;
            float tY0 = leftNumerator * yDenominator, tY1 = rightNumerator * yDenominator;
            // When an edge is nearly parallel to the side line, its bounds become unreliable; blend toward the full line.
            final float lowerThreshold = 0.01f * 0.01f;
            final float upperThreshold = 0.02f * 0.02f;
            float inverseInterpolationSpan = 1f / (upperThreshold - lowerThreshold);
            float unrestrictWeightX = Math.max(0, Math.min(1, (upperThreshold - edgeNormalX.y * edgeNormalX.y * inverseEdgeNormalXLengthSquared) * inverseInterpolationSpan));
            float unrestrictWeightY = Math.max(0, Math.min(1, (upperThreshold - edgeNormalY.y * edgeNormalY.y * inverseEdgeNormalYLengthSquared) * inverseInterpolationSpan));
            float regularWeightX = 1 - unrestrictWeightX, regularWeightY = 1 - unrestrictWeightY;
            float negativeHalfLength = -b.halfLength;
            float tXMin = xInvalid ? -Float.MAX_VALUE : unrestrictWeightX * negativeHalfLength + regularWeightX * Math.min(tX0, tX1);
            float tXMax = xInvalid ? Float.MAX_VALUE : unrestrictWeightX * b.halfLength + regularWeightX * Math.max(tX0, tX1);
            float tYMin = yInvalid ? -Float.MAX_VALUE : unrestrictWeightY * negativeHalfLength + regularWeightY * Math.min(tY0, tY1);
            float tYMax = yInvalid ? Float.MAX_VALUE : unrestrictWeightY * b.halfLength + regularWeightY * Math.max(tY0, tY1);
            float sideTMax = Math.min(Math.max(negativeHalfLength, Math.min(tXMax, tYMax)), b.halfLength);
            float sideTMin = Math.min(Math.max(negativeHalfLength, Math.max(tXMin, tYMin)), b.halfLength);
            for (int i = 0; i < 2; ++i) {
                float t = i == 0 ? sideTMin : sideTMax;
                scratch.set(closestOnB.x, t, closestOnB.z);
                float contactDepth = scratch.sub(boxFaceCenter).dot(boxFaceNormal) * inverseFaceNormalDotLocalNormal;
                boolean exists = contactDepth >= depthThreshold && (i == 0 || sideTMax > sideTMin);
                if (exists) {
                    scratch.set(closestOnB.x + localOffsetB.x, t + localOffsetB.y, closestOnB.z + localOffsetB.z);
                    Matrix3x3.transform(scratch, worldRB, worldContact);
                    manifold.add(worldContact, contactDepth, i);
                }
            }
        }
    }
}

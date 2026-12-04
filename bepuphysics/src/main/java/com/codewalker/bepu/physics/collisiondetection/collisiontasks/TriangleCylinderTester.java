package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.DepthRefiner;
import com.codewalker.bepu.physics.collisiondetection.MeshReduction;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of TriangleCylinderTester. Works in the cylinder's local space. The triangle face normal is used directly when
 * it is provably minimal, otherwise the depth refiner finds the normal. Contacts come from the cap (triangle edges
 * clipped against the cap circle plus cap interior points inside the triangle) or the side line clipped against the
 * triangle.
 */
public final class TriangleCylinderTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new TriangleCylinderTester();
    }

    private final DepthRefiner<Cylinder, Triangle> refiner = new DepthRefiner<>(SupportFinder.CYLINDER, SupportFinder.PRETRANSFORMED_TRIANGLE);
    private final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3(), rA = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Triangle triangle = new Triangle(new Vector3(), new Vector3(), new Vector3());
    private final Vector3 centroid = new Vector3(), localTriangleCenter = new Vector3(), initialNormal = new Vector3();
    private final Vector3 triangleAB = new Vector3(), triangleBC = new Vector3(), triangleCA = new Vector3();
    private final Vector3 triangleA = new Vector3(), triangleB = new Vector3(), triangleC = new Vector3();
    private final Vector3 triangleNormal = new Vector3(), negatedTriangleNormal = new Vector3();
    private final Vector3 edgePlaneAB = new Vector3(), edgePlaneBC = new Vector3(), edgePlaneCA = new Vector3();
    private final Vector3 cylinderSupport = new Vector3(), localNormal = new Vector3(), closestOnB = new Vector3();
    private final Vector3 triangleTangentX = new Vector3(), triangleTangentY = new Vector3();
    private final Vector3 capNormal = new Vector3(), triangleCenterToCapCenter = new Vector3();
    private final Vector3 offset0 = new Vector3(), offset1 = new Vector3(), minOnTriangle = new Vector3(), minToMax = new Vector3();
    private final Vector3 s0 = new Vector3(), s1 = new Vector3();
    private final ManifoldCandidates candidates = new ManifoldCandidates(10);
    // Triangle vertices projected onto the cap plane (cap space) and in the triangle's tangent space.
    private final float[] px = new float[3], py = new float[3], tx = new float[3], ty = new float[3];
    private final float[] interiorX = new float[4], interiorY = new float[4];
    private float tMin, tMax;
    private boolean intersected;

    /** Port of BoxCylinderTester.IntersectLineCircle (unclamped). */
    private void intersectLineCircle(float positionX, float positionY, float directionX, float directionY, float radius) {
        float a = Math.max(directionX * directionX + directionY * directionY, 2e-38f);
        float inverseA = 1f / a;
        float b = positionX * directionX + positionY * directionY;
        float c = positionX * positionX + positionY * positionY - radius * radius;
        float d = b * b - a * c;
        intersected = d >= 0;
        float tOffset = (float) Math.sqrt(Math.max(0, d)) * inverseA;
        float tBase = -b * inverseA;
        tMin = tBase - tOffset;
        tMax = tBase + tOffset;
    }

    /**
     * Clips triangle edge (start, end) against the cap circle in cap space, then adds the clipped points in the
     * triangle's tangent space (port of the IntersectLineCircle + AddCandidateForEdge pair).
     */
    private void addCandidatesForEdge(int start, int end, int edgeId, float radius) {
        intersectLineCircle(px[start], py[start], px[end] - px[start], py[end] - py[start], radius);
        float clampedMin = Math.min(Math.max(tMin, 0), 1);
        float clampedMax = Math.min(Math.max(tMax, 0), 1);
        if (!intersected)
            return;
        float startX = tx[start], startY = ty[start], offsetX = tx[end] - startX, offsetY = ty[end] - startY;
        if (clampedMin < clampedMax && clampedMin > 0)
            candidates.add(startX + offsetX * clampedMin, startY + offsetY * clampedMin, edgeId);
        if (clampedMax > 0)
            candidates.add(startX + offsetX * clampedMax, startY + offsetY * clampedMax, edgeId + 4);
    }

    /** Port of TryAddInteriorPoint: adds the point if it is on the same side of all three tangent space edges. */
    private void tryAddInteriorPoint(float x, float y, int featureId) {
        int positive = 0;
        for (int i = 0; i < 3; ++i) {
            int next = i == 2 ? 0 : i + 1;
            float edgeX = tx[next] - tx[i], edgeY = ty[next] - ty[i];
            float dot = (x - tx[i]) * edgeY - (y - ty[i]) * edgeX;
            if (dot > 0)
                ++positive;
        }
        if (positive == 0 || positive == 3)
            candidates.add(x, y, featureId);
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Triangle a = (Triangle) shapeA;
        Cylinder b = (Cylinder) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRA, worldRB, rA);
        Matrix3x3.transformTranspose(offsetB, worldRB, localOffsetB);
        // Triangle in the cylinder's local orientation, recentered on its centroid.
        Matrix3x3.transform(a.a, rA, triangle.a);
        Matrix3x3.transform(a.b, rA, triangle.b);
        Matrix3x3.transform(a.c, rA, triangle.c);
        centroid.set(triangle.a).add(triangle.b).add(triangle.c).scale(1f / 3f);
        triangle.a.sub(centroid);
        triangle.b.sub(centroid);
        triangle.c.sub(centroid);
        localTriangleCenter.sub(centroid, localOffsetB);
        float length = localTriangleCenter.length();
        if (length < 1e-10f)
            initialNormal.set(0, 1, 0);
        else
            initialNormal.set(localTriangleCenter).scale(1f / length);
        triangleAB.sub(triangle.b, triangle.a);
        triangleBC.sub(triangle.c, triangle.b);
        triangleCA.sub(triangle.a, triangle.c);
        triangleA.set(triangle.a).add(localTriangleCenter);
        triangleB.set(triangle.b).add(localTriangleCenter);
        triangleC.set(triangle.c).add(localTriangleCenter);
        triangleNormal.cross(triangleAB, triangleCA);
        float triangleNormalLength = triangleNormal.length();
        triangleNormal.scale(1f / triangleNormalLength);

        // A cylinder center behind the triangle and inside its edge planes cannot generate contacts.
        float cylinderToTriangleDot = Vector3.dot(triangleNormal, localTriangleCenter);
        boolean cylinderBelowPlane = cylinderToTriangleDot >= 0;
        edgePlaneAB.cross(triangleAB, triangleNormal);
        edgePlaneBC.cross(triangleBC, triangleNormal);
        edgePlaneCA.cross(triangleCA, triangleNormal);
        boolean cylinderInsideTriangleEdgePlanes = Vector3.dot(edgePlaneAB, triangleA) <= 0
                && Vector3.dot(edgePlaneBC, triangleB) <= 0
                && Vector3.dot(edgePlaneCA, triangleC) <= 0;
        boolean nondegenerate = Triangle.isNondegenerate(triangleAB.lengthSquared(), triangleCA.lengthSquared(), triangleNormalLength);
        if (!nondegenerate || (cylinderInsideTriangleEdgePlanes && cylinderBelowPlane))
            return;

        // If the cylinder's deepest point along the face normal is inside the triangle's edge planes, the face normal is
        // the minimum depth direction; otherwise refine.
        negatedTriangleNormal.set(triangleNormal).negate();
        SupportFinder.CYLINDER.computeLocalSupport(b, negatedTriangleNormal, cylinderSupport);
        float triangleFaceDepth = Vector3.dot(s0.sub(cylinderSupport, localTriangleCenter), negatedTriangleNormal);
        boolean triangleNormalIsMinimal = cylinderInsideTriangleEdgePlanes && !cylinderBelowPlane
                && Vector3.dot(edgePlaneAB, s0.sub(triangleA, cylinderSupport)) <= 0
                && Vector3.dot(edgePlaneBC, s0.sub(triangleB, cylinderSupport)) <= 0
                && Vector3.dot(edgePlaneCA, s0.sub(triangleC, cylinderSupport)) <= 0;
        float depthThreshold = -speculativeMargin;
        float epsilonScale = Math.max(b.halfLength, b.radius);
        float depth;
        if (triangleNormalIsMinimal) {
            localNormal.set(negatedTriangleNormal);
            closestOnB.set(cylinderSupport);
            depth = triangleFaceDepth;
        } else {
            refiner.findMinimumDepth(b, triangle, localTriangleCenter, rA, initialNormal, 1e-5f * epsilonScale, depthThreshold, 25);
            closestOnB.set(refiner.witnessOnA);
            localNormal.set(refiner.normal);
            depth = refiner.depth;
        }
        float faceNormalADotNormal = Vector3.dot(triangleNormal, localNormal);
        if (faceNormalADotNormal > -Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD || depth < depthThreshold)
            return;

        boolean useTriangleEdgeCase = Math.abs(faceNormalADotNormal) < 0.2f;
        float capCenterBY = localNormal.y < 0 ? -b.halfLength : b.halfLength;
        boolean useCap = Math.abs(localNormal.y) > 0.70710678118f;
        Matrix3x3.transform(localNormal, worldRB, manifold.normal);
        int faceCollisionFlag = faceNormalADotNormal < -MeshReduction.MINIMUM_DOT_FOR_FACE_COLLISION ? MeshReduction.FACE_COLLISION_FLAG : 0;
        if (useCap) {
            candidates.clear();
            float inverseLocalNormalY = 1f / localNormal.y;
            projectOntoCapB(capCenterBY, inverseLocalNormalY, triangleA, 0);
            projectOntoCapB(capCenterBY, inverseLocalNormalY, triangleB, 1);
            projectOntoCapB(capCenterBY, inverseLocalNormalY, triangleC, 2);
            float triangleABLength = triangleAB.length();
            triangleTangentX.set(triangleAB).scale(1f / triangleABLength);
            triangleTangentY.cross(triangleTangentX, triangleNormal);
            tangent(triangle.a, 0);
            tangent(triangle.b, 1);
            tangent(triangle.c, 2);
            addCandidatesForEdge(0, 1, 0, b.radius);
            addCandidatesForEdge(1, 2, 1, b.radius);
            addCandidatesForEdge(2, 0, 2, b.radius);
            if (!useTriangleEdgeCase) {
                // Cap interior points, cast along the normal onto the triangle plane, in tangent space.
                BoxCylinderTester.generateInteriorPoints(b, localNormal, closestOnB, interiorX, interiorY);
                float inverseDenominator = -1f / faceNormalADotNormal;
                float yOffset = localTriangleCenter.y - capCenterBY;
                float tangentLocalNormalX = Vector3.dot(localNormal, triangleTangentX);
                float tangentLocalNormalY = Vector3.dot(localNormal, triangleTangentY);
                float yOnTangentX = yOffset * triangleTangentX.y;
                float yOnTangentY = yOffset * triangleTangentY.y;
                for (int i = 0; i < 4; ++i) {
                    float xOffset = localTriangleCenter.x - interiorX[i];
                    float zOffset = localTriangleCenter.z - interiorY[i];
                    float t = (xOffset * localNormal.x + yOffset * localNormal.y + zOffset * localNormal.z) * inverseDenominator;
                    float x = tangentLocalNormalX * t - xOffset * triangleTangentX.x - yOnTangentX - zOffset * triangleTangentX.z;
                    float y = tangentLocalNormalY * t - xOffset * triangleTangentY.x - yOnTangentY - zOffset * triangleTangentY.z;
                    tryAddInteriorPoint(x, y, 8 + i);
                }
            }
            capNormal.set(0, localNormal.y < 0 ? 1 : -1, 0);
            triangleCenterToCapCenter.set(-localTriangleCenter.x, capCenterBY - localTriangleCenter.y, -localTriangleCenter.z);
            candidates.computeDepths(capNormal, -capNormal.y / localNormal.y, triangleCenterToCapCenter, triangleTangentX, triangleTangentY);
            candidates.reduce(epsilonScale, depthThreshold);
            for (int i = 0; i < 4; ++i) {
                int c = candidates.reduced[i];
                if (c < 0)
                    continue;
                s0.set(localTriangleCenter).addScaled(triangleTangentX, candidates.x[c]).addScaled(triangleTangentY, candidates.y[c]);
                addContact(s0, candidates.depth[c], candidates.featureId[c] + (i == 0 ? faceCollisionFlag : 0), manifold);
            }
            return;
        }

        // Side: pick the triangle edge most aligned with the normal.
        float abEdgeAlignment = Vector3.dot(edgePlaneAB, localNormal);
        float bcEdgeAlignment = Vector3.dot(edgePlaneBC, localNormal);
        float caEdgeAlignment = Vector3.dot(edgePlaneCA, localNormal);
        float max = Math.max(abEdgeAlignment, Math.max(bcEdgeAlignment, caEdgeAlignment));
        boolean abIsDominant = max == abEdgeAlignment;
        boolean bcIsDominant = max == bcEdgeAlignment;
        Vector3 dominantEdgeStart = bcIsDominant ? triangleB : abIsDominant ? triangleA : triangleC;
        Vector3 dominantEdgeOffset = bcIsDominant ? triangleBC : abIsDominant ? triangleAB : triangleCA;
        final float lowerSinAngleThreshold = 0.01f;
        final float upperSinAngleThreshold = 0.02f;
        float dominantEdgeDotHorizontalNormal = dominantEdgeOffset.z * localNormal.x - dominantEdgeOffset.x * localNormal.z;
        float dominantEdgeDotHorizontalNormalSquared = dominantEdgeDotHorizontalNormal * dominantEdgeDotHorizontalNormal;
        float dominantEdgeLengthSquared = dominantEdgeOffset.lengthSquared();
        float horizontalNormalLengthSquared = localNormal.x * localNormal.x + localNormal.z * localNormal.z;
        float interpolationScale = dominantEdgeLengthSquared * horizontalNormalLengthSquared;
        float interpolationMin = lowerSinAngleThreshold * lowerSinAngleThreshold;
        float inverseInterpolationSpan = 1f / (upperSinAngleThreshold * upperSinAngleThreshold - lowerSinAngleThreshold * lowerSinAngleThreshold);
        float restrictWeight = Math.max(0, Math.min(1, (dominantEdgeDotHorizontalNormalSquared / interpolationScale - interpolationMin) * inverseInterpolationSpan));
        float cylinderTMin, cylinderTMax, depthTMin, depthTMax;
        if (useTriangleEdgeCase) {
            // Clip the dominant edge against the cylinder's side line interval.
            float cylinderEdgeToDominantEdgeStartX = dominantEdgeStart.x - closestOnB.x;
            float cylinderEdgeToDominantEdgeStartZ = dominantEdgeStart.z - closestOnB.z;
            float numerator = cylinderEdgeToDominantEdgeStartX * localNormal.z - cylinderEdgeToDominantEdgeStartZ * localNormal.x;
            float edgeT = numerator / dominantEdgeDotHorizontalNormal;
            float inverseEdgeOffsetLengthSquared = 1f / dominantEdgeLengthSquared;
            float tCenter = -(cylinderEdgeToDominantEdgeStartX * dominantEdgeOffset.x + dominantEdgeStart.y * dominantEdgeOffset.y + cylinderEdgeToDominantEdgeStartZ * dominantEdgeOffset.z) * inverseEdgeOffsetLengthSquared;
            float projectedExtentOffset = b.halfLength * Math.abs(dominantEdgeOffset.y) * inverseEdgeOffsetLengthSquared;
            cylinderTMin = tCenter - projectedExtentOffset;
            cylinderTMax = tCenter + projectedExtentOffset;
            float regularContribution = restrictWeight * (dominantEdgeDotHorizontalNormalSquared < interpolationMin ? tCenter : edgeT);
            float unrestrictWeight = 1 - restrictWeight;
            cylinderTMin = regularContribution + unrestrictWeight * cylinderTMin;
            cylinderTMax = regularContribution + unrestrictWeight * cylinderTMax;
            cylinderTMin = Math.min(Math.max(0, cylinderTMin), 1);
            cylinderTMax = Math.min(Math.max(0, cylinderTMax), 1);
            float inverseDepthDenominator = -1f / horizontalNormalLengthSquared;
            float depthBase = (cylinderEdgeToDominantEdgeStartX * localNormal.x + cylinderEdgeToDominantEdgeStartZ * localNormal.z) * inverseDepthDenominator;
            float tDepthScale = (dominantEdgeOffset.x * localNormal.x + dominantEdgeOffset.z * localNormal.z) * inverseDepthDenominator;
            depthTMin = depthBase + tDepthScale * cylinderTMin;
            depthTMax = depthBase + tDepthScale * cylinderTMax;
            offset0.set(dominantEdgeStart).addScaled(dominantEdgeOffset, cylinderTMin);
            offset1.set(dominantEdgeStart).addScaled(dominantEdgeOffset, cylinderTMax);
        } else {
            // Cast the cylinder's side line onto the triangle plane and clip it against the triangle's edge planes.
            float inverseDenominator = 1f / faceNormalADotNormal;
            float xzContribution = (localTriangleCenter.x - closestOnB.x) * triangleNormal.x + (localTriangleCenter.z - closestOnB.z) * triangleNormal.z;
            float tMinToTriangle = (xzContribution + (localTriangleCenter.y + b.halfLength) * triangleNormal.y) * inverseDenominator;
            float tMaxToTriangle = (xzContribution + (localTriangleCenter.y - b.halfLength) * triangleNormal.y) * inverseDenominator;
            minOnTriangle.set(tMinToTriangle * localNormal.x + closestOnB.x, tMinToTriangle * localNormal.y - b.halfLength, tMinToTriangle * localNormal.z + closestOnB.z);
            minToMax.set(tMaxToTriangle * localNormal.x + closestOnB.x, tMaxToTriangle * localNormal.y + b.halfLength, tMaxToTriangle * localNormal.z + closestOnB.z).sub(minOnTriangle);
            float numeratorAB = Vector3.dot(s0.sub(triangleA, minOnTriangle), edgePlaneAB);
            float numeratorBC = Vector3.dot(s0.sub(triangleB, minOnTriangle), edgePlaneBC);
            float numeratorCA = Vector3.dot(s0.sub(triangleC, minOnTriangle), edgePlaneCA);
            float denominatorAB = Vector3.dot(minToMax, edgePlaneAB);
            float denominatorBC = Vector3.dot(minToMax, edgePlaneBC);
            float denominatorCA = Vector3.dot(minToMax, edgePlaneCA);
            final float threshold = 1e-30f;
            boolean exitingAB = denominatorAB <= 0, exitingBC = denominatorBC <= 0, exitingCA = denominatorCA <= 0;
            if (Math.abs(denominatorAB) < threshold)
                denominatorAB = exitingAB ? -threshold : threshold;
            if (Math.abs(denominatorBC) < threshold)
                denominatorBC = exitingBC ? -threshold : threshold;
            if (Math.abs(denominatorCA) < threshold)
                denominatorCA = exitingCA ? -threshold : threshold;
            float edgeTAB = numeratorAB / denominatorAB;
            float edgeTBC = numeratorBC / denominatorBC;
            float edgeTCA = numeratorCA / denominatorCA;
            final float minValue = -Float.MAX_VALUE, maxValue = Float.MAX_VALUE;
            float entryAB = exitingAB ? minValue : edgeTAB;
            float entryBC = exitingBC ? minValue : edgeTBC;
            float entryCA = exitingCA ? minValue : edgeTCA;
            float exitAB = exitingAB ? edgeTAB : maxValue;
            float exitBC = exitingBC ? edgeTBC : maxValue;
            float exitCA = exitingCA ? edgeTCA : maxValue;
            // The dominant edge's bound is relaxed when the side line is nearly parallel to it.
            boolean caIsDominant = !abIsDominant && !bcIsDominant;
            float unrestrictWeight = 1 - restrictWeight;
            if (abIsDominant) {
                entryAB *= restrictWeight;
                exitAB = exitAB * restrictWeight + unrestrictWeight;
            }
            if (bcIsDominant) {
                entryBC *= restrictWeight;
                exitBC = exitBC * restrictWeight + unrestrictWeight;
            }
            if (caIsDominant) {
                entryCA *= restrictWeight;
                exitCA = exitCA * restrictWeight + unrestrictWeight;
            }
            float sideTriangleCylinderTMin = Math.max(entryAB, Math.max(entryBC, entryCA));
            float sideTriangleCylinderTMax = Math.min(exitAB, Math.min(exitBC, exitCA));
            // An empty interval falls back to the triangle vertex shared by the two bounding edges.
            boolean useVertexFallback = sideTriangleCylinderTMax < sideTriangleCylinderTMin;
            boolean abContributedBound = edgeTAB == sideTriangleCylinderTMin || edgeTAB == sideTriangleCylinderTMax;
            boolean bcContributedBound = edgeTBC == sideTriangleCylinderTMin || edgeTBC == sideTriangleCylinderTMax;
            boolean caContributedBound = edgeTCA == sideTriangleCylinderTMin || edgeTCA == sideTriangleCylinderTMax;
            boolean useA = caContributedBound && abContributedBound;
            boolean useB = abContributedBound && bcContributedBound;
            Vector3 vertexFallback = useB ? triangleB : useA ? triangleA : triangleC;
            cylinderTMin = Math.max(0, Math.min(1, sideTriangleCylinderTMin));
            cylinderTMax = Math.max(0, Math.min(1, sideTriangleCylinderTMax));
            offset0.set(minOnTriangle).addScaled(minToMax, cylinderTMin);
            offset1.set(minOnTriangle).addScaled(minToMax, cylinderTMax);
            if (useVertexFallback)
                offset0.set(vertexFallback);
            float inverseDepthDenominator = 1f / (localNormal.x * localNormal.x + localNormal.z * localNormal.z);
            depthTMin = (localNormal.x * (closestOnB.x - offset0.x) + localNormal.z * (closestOnB.z - offset0.z)) * inverseDepthDenominator;
            depthTMax = (localNormal.x * (closestOnB.x - offset1.x) + localNormal.z * (closestOnB.z - offset1.z)) * inverseDepthDenominator;
        }
        if (depthTMin > depthThreshold)
            addContact(offset0, depthTMin, faceCollisionFlag, manifold);
        if (depthTMax > depthThreshold && cylinderTMax > cylinderTMin)
            addContact(offset1, depthTMax, 1, manifold);
    }

    /** Adds a contact given relative to the cylinder in its local space. */
    private void addContact(Vector3 localOffsetFromB, float depth, int featureId, ConvexContactManifold manifold) {
        s1.set(localOffsetFromB).add(localOffsetB);
        Matrix3x3.transform(s1, worldRB, s1);
        manifold.add(s1, depth, featureId);
    }

    private void projectOntoCapB(float capCenterBY, float inverseLocalNormalY, Vector3 point, int index) {
        float tAOnB = (point.y - capCenterBY) * inverseLocalNormalY;
        px[index] = point.x - localNormal.x * tAOnB;
        py[index] = point.z - localNormal.z * tAOnB;
    }

    private void tangent(Vector3 point, int index) {
        tx[index] = Vector3.dot(point, triangleTangentX);
        ty[index] = Vector3.dot(point, triangleTangentY);
    }
}

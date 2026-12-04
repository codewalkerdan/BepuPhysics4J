package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.ConvexHull;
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
 * Port of TriangleConvexHullTester. Works in the hull's local space. Uses the triangle face normal when it is provably
 * minimal, otherwise the depth refiner. Contacts: hull face vertices inside the triangle (projected onto it) and the
 * triangle's edges clipped against the hull face's edge planes, reduced to four.
 */
public final class TriangleConvexHullTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new TriangleConvexHullTester();
    }

    private final DepthRefiner<ConvexHull, Triangle> refiner = new DepthRefiner<>(SupportFinder.CONVEX_HULL, SupportFinder.PRETRANSFORMED_TRIANGLE);
    private final Matrix3x3 triangleOrientation = new Matrix3x3(), hullOrientation = new Matrix3x3(), hullLocalTriangleOrientation = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Triangle triangle = new Triangle(new Vector3(), new Vector3(), new Vector3());
    private final Vector3 centroid = new Vector3(), localTriangleCenter = new Vector3(), initialNormal = new Vector3();
    private final Vector3 triangleAB = new Vector3(), triangleBC = new Vector3(), triangleCA = new Vector3();
    private final Vector3 triangleA = new Vector3(), triangleB = new Vector3(), triangleC = new Vector3();
    private final Vector3 triangleNormal = new Vector3(), negatedTriangleNormal = new Vector3();
    private final Vector3 edgePlaneAB = new Vector3(), edgePlaneBC = new Vector3(), edgePlaneCA = new Vector3();
    private final Vector3 hullSupport = new Vector3(), localNormal = new Vector3(), closestOnHull = new Vector3();
    private final Vector3 aOnHull = new Vector3(), bOnHull = new Vector3(), cOnHull = new Vector3();
    private final Vector3 abOnHull = new Vector3(), bcOnHull = new Vector3(), caOnHull = new Vector3();
    private final Vector3 abEdgePlaneOnHull = new Vector3(), bcEdgePlaneOnHull = new Vector3(), caEdgePlaneOnHull = new Vector3();
    private final Vector3 triangleTangentX = new Vector3(), triangleTangentY = new Vector3();
    private final Vector3 hullEdgeOffset = new Vector3(), hullEdgePlaneNormal = new Vector3();
    private final Vector3 ap = new Vector3(), bp = new Vector3(), cp = new Vector3(), s0 = new Vector3();
    private final ManifoldCandidates candidates = new ManifoldCandidates(8);

    private void addEdgeCandidate(Vector3 edge, float t, Vector3 base, float baseScale, int featureId) {
        // point = edge * t + base * baseScale, relative to triangle vertex A (the tangent space origin).
        s0.set(edge).scale(t).addScaled(base, baseScale);
        candidates.add(Vector3.dot(s0, triangleTangentX), Vector3.dot(s0, triangleTangentY), featureId);
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Triangle a = (Triangle) shapeA;
        ConvexHull b = (ConvexHull) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, triangleOrientation);
        Matrix3x3.createFromQuaternion(orientationB, hullOrientation);
        Matrix3x3.multiplyByTransposed(triangleOrientation, hullOrientation, hullLocalTriangleOrientation);
        Matrix3x3.transformTranspose(offsetB, hullOrientation, localOffsetB);
        // Triangle in the hull's local orientation, recentered on its centroid.
        Matrix3x3.transform(a.a, hullLocalTriangleOrientation, triangle.a);
        Matrix3x3.transform(a.b, hullLocalTriangleOrientation, triangle.b);
        Matrix3x3.transform(a.c, hullLocalTriangleOrientation, triangle.c);
        centroid.set(triangle.a).add(triangle.b).add(triangle.c).scale(1f / 3f);
        triangle.a.sub(centroid);
        triangle.b.sub(centroid);
        triangle.c.sub(centroid);
        localTriangleCenter.sub(centroid, localOffsetB);
        triangleAB.sub(triangle.b, triangle.a);
        triangleBC.sub(triangle.c, triangle.b);
        triangleCA.sub(triangle.a, triangle.c);
        triangleA.set(triangle.a).add(localTriangleCenter);
        triangleB.set(triangle.b).add(localTriangleCenter);
        triangleC.set(triangle.c).add(localTriangleCenter);
        triangleNormal.cross(triangleAB, triangleCA);
        float triangleNormalLength = triangleNormal.length();
        triangleNormal.scale(1f / triangleNormalLength);

        // A hull center behind the triangle and inside its edge planes cannot generate contacts.
        boolean hullBelowPlane = Vector3.dot(triangleNormal, localTriangleCenter) >= 0;
        edgePlaneAB.cross(triangleAB, triangleNormal);
        edgePlaneBC.cross(triangleBC, triangleNormal);
        edgePlaneCA.cross(triangleCA, triangleNormal);
        boolean hullInsideTriangleEdgePlanes = Vector3.dot(edgePlaneAB, triangleA) <= 0
                && Vector3.dot(edgePlaneBC, triangleB) <= 0
                && Vector3.dot(edgePlaneCA, triangleC) <= 0;
        float abLengthSquared = triangleAB.lengthSquared(), caLengthSquared = triangleCA.lengthSquared();
        float epsilonScale = Math.min(Triangle.computeEpsilonScale(abLengthSquared, caLengthSquared), b.estimateEpsilonScale());
        if (!Triangle.isNondegenerate(abLengthSquared, caLengthSquared, triangleNormalLength) || (hullBelowPlane && hullInsideTriangleEdgePlanes))
            return;

        float centerDistance = localTriangleCenter.length();
        if (centerDistance < 1e-10f)
            initialNormal.set(0, 1, 0);
        else
            initialNormal.set(localTriangleCenter).scale(1f / centerDistance);
        negatedTriangleNormal.set(triangleNormal).negate();
        SupportFinder.CONVEX_HULL.computeLocalSupport(b, negatedTriangleNormal, hullSupport);
        float triangleFaceDepth = Vector3.dot(s0.sub(hullSupport, localTriangleCenter), negatedTriangleNormal);
        boolean triangleNormalIsMinimal = hullInsideTriangleEdgePlanes && !hullBelowPlane
                && Vector3.dot(edgePlaneAB, s0.sub(triangleA, hullSupport)) <= 0
                && Vector3.dot(edgePlaneBC, s0.sub(triangleB, hullSupport)) <= 0
                && Vector3.dot(edgePlaneCA, s0.sub(triangleC, hullSupport)) <= 0;
        float depthThreshold = -speculativeMargin;
        float depth;
        if (triangleNormalIsMinimal) {
            localNormal.set(negatedTriangleNormal);
            closestOnHull.set(hullSupport);
            depth = triangleFaceDepth;
        } else {
            refiner.findMinimumDepth(b, triangle, localTriangleCenter, hullLocalTriangleOrientation, initialNormal, 1e-4f * epsilonScale, depthThreshold, 25);
            closestOnHull.set(refiner.witnessOnA);
            localNormal.set(refiner.normal);
            depth = refiner.depth;
        }
        float triangleNormalDotLocalNormal = Vector3.dot(triangleNormal, localNormal);
        Matrix3x3.transform(localNormal, hullOrientation, manifold.normal);
        if (triangleNormalDotLocalNormal > -Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD || depth < depthThreshold)
            return;

        // Representative hull face; cast the triangle along the normal onto its plane.
        float boundingPlaneEpsilon = 1e-3f * epsilonScale;
        int bestFaceIndex = ConvexHullTestHelper.pickRepresentativeFace(b, localNormal, closestOnHull, boundingPlaneEpsilon);
        Vector3 hullFaceNormal = b.boundingPlaneNormals[bestFaceIndex];
        float inverseDenominatorToHullFace = 1f / Vector3.dot(localNormal, hullFaceNormal);
        float tAToHullFace = Vector3.dot(s0.sub(triangleA, closestOnHull), hullFaceNormal) * inverseDenominatorToHullFace;
        float tBToHullFace = Vector3.dot(s0.sub(triangleB, closestOnHull), hullFaceNormal) * inverseDenominatorToHullFace;
        float tCToHullFace = Vector3.dot(s0.sub(triangleC, closestOnHull), hullFaceNormal) * inverseDenominatorToHullFace;
        aOnHull.set(triangleA).addScaled(localNormal, -tAToHullFace);
        bOnHull.set(triangleB).addScaled(localNormal, -tBToHullFace);
        cOnHull.set(triangleC).addScaled(localNormal, -tCToHullFace);
        abOnHull.sub(bOnHull, aOnHull);
        bcOnHull.sub(cOnHull, bOnHull);
        caOnHull.sub(aOnHull, cOnHull);
        triangleTangentX.set(triangleAB).normalize();
        triangleTangentY.cross(triangleTangentX, triangleNormal);
        abEdgePlaneOnHull.cross(abOnHull, hullFaceNormal);
        bcEdgePlaneOnHull.cross(bcOnHull, hullFaceNormal);
        caEdgePlaneOnHull.cross(caOnHull, hullFaceNormal);
        float inverseTriangleNormalDotLocalNormal = 1f / triangleNormalDotLocalNormal;

        int faceVertexCount = b.faceVertexCount(bestFaceIndex);
        int maximumContactCount = Math.max(6, faceVertexCount);
        candidates.ensureCapacity(maximumContactCount);
        candidates.clear();
        Vector3 previousVertex = b.points[b.faceVertex(bestFaceIndex, faceVertexCount - 1)];
        float latestEntryAB = -Float.MAX_VALUE, earliestExitAB = Float.MAX_VALUE;
        float latestEntryBC = -Float.MAX_VALUE, earliestExitBC = Float.MAX_VALUE;
        float latestEntryCA = -Float.MAX_VALUE, earliestExitCA = Float.MAX_VALUE;
        for (int i = 0; i < faceVertexCount; ++i) {
            Vector3 vertex = b.points[b.faceVertex(bestFaceIndex, i)];
            hullEdgeOffset.sub(vertex, previousVertex);
            previousVertex = vertex;
            ap.sub(vertex, aOnHull);
            bp.sub(vertex, bOnHull);
            // Hull vertices inside the triangle's (cast) edge planes become contacts projected onto the triangle.
            boolean vertexContained = Vector3.dot(ap, abEdgePlaneOnHull) < 0 && Vector3.dot(bp, bcEdgePlaneOnHull) < 0 && Vector3.dot(ap, caEdgePlaneOnHull) < 0;
            if (vertexContained && candidates.count < maximumContactCount) {
                float projectionT = Vector3.dot(s0.sub(vertex, triangleA), triangleNormal) * inverseTriangleNormalDotLocalNormal;
                s0.set(vertex).addScaled(localNormal, -projectionT).sub(triangleA);
                candidates.add(Vector3.dot(s0, triangleTangentX), Vector3.dot(s0, triangleTangentY), 6 + i);
            }
            // Clip the (cast) triangle edges against this hull edge's plane.
            hullEdgePlaneNormal.cross(hullEdgeOffset, localNormal);
            float abNumerator = Vector3.dot(ap, hullEdgePlaneNormal);
            float abDenominator = Vector3.dot(hullEdgePlaneNormal, abOnHull);
            if (abDenominator < 0) {
                if (latestEntryAB * abDenominator > abNumerator)
                    latestEntryAB = abNumerator / abDenominator;
            } else if (abDenominator > 0) {
                if (earliestExitAB * abDenominator > abNumerator)
                    earliestExitAB = abNumerator / abDenominator;
            } else if (abDenominator == 0 && abNumerator < 0) {
                earliestExitAB = -Float.MAX_VALUE;
                latestEntryAB = Float.MAX_VALUE;
            }
            float bcNumerator = Vector3.dot(bp, hullEdgePlaneNormal);
            float bcDenominator = Vector3.dot(hullEdgePlaneNormal, bcOnHull);
            if (bcDenominator < 0) {
                if (latestEntryBC * bcDenominator > bcNumerator)
                    latestEntryBC = bcNumerator / bcDenominator;
            } else if (bcDenominator > 0) {
                if (earliestExitBC * bcDenominator > bcNumerator)
                    earliestExitBC = bcNumerator / bcDenominator;
            } else if (bcDenominator == 0 && bcNumerator < 0) {
                earliestExitBC = -Float.MAX_VALUE;
                latestEntryBC = Float.MAX_VALUE;
            }
            float caNumerator = Vector3.dot(cp.sub(vertex, cOnHull), hullEdgePlaneNormal);
            float caDenominator = Vector3.dot(hullEdgePlaneNormal, caOnHull);
            if (caDenominator < 0) {
                if (latestEntryCA * caDenominator > caNumerator)
                    latestEntryCA = caNumerator / caDenominator;
            } else if (caDenominator > 0) {
                if (earliestExitCA * caDenominator > caNumerator)
                    earliestExitCA = caNumerator / caDenominator;
            } else if (caDenominator == 0 && caNumerator < 0) {
                earliestExitCA = -Float.MAX_VALUE;
                latestEntryCA = Float.MAX_VALUE;
            }
        }
        latestEntryAB = Math.max(latestEntryAB, 0);
        latestEntryBC = Math.max(latestEntryBC, 0);
        latestEntryCA = Math.max(latestEntryCA, 0);
        earliestExitAB = Math.min(earliestExitAB, 1);
        earliestExitBC = Math.min(earliestExitBC, 1);
        earliestExitCA = Math.min(earliestExitCA, 1);
        // Clipped edge endpoints; triangle vertex A is the tangent space origin.
        if (earliestExitAB >= latestEntryAB && candidates.count < maximumContactCount)
            addEdgeCandidate(triangleAB, earliestExitAB, triangleAB, 0, 0);
        if (latestEntryAB < earliestExitAB && latestEntryAB > 0 && candidates.count < maximumContactCount)
            addEdgeCandidate(triangleAB, latestEntryAB, triangleAB, 0, 1);
        if (earliestExitBC >= latestEntryBC && candidates.count < maximumContactCount)
            addEdgeCandidate(triangleBC, earliestExitBC, triangleAB, 1, 2);
        if (latestEntryBC < earliestExitBC && latestEntryBC > 0 && candidates.count < maximumContactCount)
            addEdgeCandidate(triangleBC, latestEntryBC, triangleAB, 1, 3);
        if (earliestExitCA >= latestEntryCA && candidates.count < maximumContactCount)
            addEdgeCandidate(triangleCA, earliestExitCA, triangleCA, -1, 4);
        if (latestEntryCA < earliestExitCA && latestEntryCA > 0 && candidates.count < maximumContactCount)
            addEdgeCandidate(triangleCA, latestEntryCA, triangleCA, -1, 5);

        // previousVertex is now the face's last vertex: any point on the hull face plane works as its center.
        candidates.reduceInto(hullFaceNormal, -1f / Vector3.dot(hullFaceNormal, localNormal), previousVertex, triangleA, triangleTangentX, triangleTangentY,
                epsilonScale, depthThreshold, hullOrientation, offsetB, manifold);
        if (manifold.count > 0 && triangleNormalDotLocalNormal < -MeshReduction.MINIMUM_DOT_FOR_FACE_COLLISION)
            manifold.get(0).featureId += MeshReduction.FACE_COLLISION_FLAG;
    }
}
